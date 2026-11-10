/*
 * SORT (Smart On-site Recycling Tutor) - 보드 B : 구동 / 표시
 * 어드벤처디자인 2팀 · Arduino Mega 2560
 *
 * 역할: 보드 A가 Serial1으로 보내는 명령을 받아 서보 뚜껑 4개, 칸별 LED,
 *       RGB LED, 4자리 7세그, 부저를 구동한다. 명령을 받을 때마다 "K"로 응답한다.
 *
 * 기준 문서: docs/SORT_최종_실행계획서.md 부록 B.3(UART), 부록 C(핀 배치)
 * 이 코드는 Claude(AI)의 도움을 받아 작성했다.
 *
 * ---- UART 프로토콜 (9600bps, ASCII 한 줄 + '\n') ----
 *  A -> B : L1~L4  뚜껑 열기 -> 3초 후 닫힘 (한 번에 하나만 열림)
 *           H1~H4  칸 LED 3초 깜빡임
 *           OK/NG  초록+정답음 / 빨강+경고음
 *           S000~S999  7세그 숫자 표시
 *           RB     RGB 무지개 (인증)
 *           IDLE   출력 끄기, 뚜껑 닫기
 *           B1     (E1 확장) 봉투 배출 1회
 *  B -> A : K      수신 확인
 *           D1~D4  뚜껑 닫힘 완료
 *
 * USB Serial(115200)로 같은 명령을 입력해도 동작한다 (단위 시험용).
 */

#include <Servo.h>

// =====================================================================
// 설정
// =====================================================================
#define ENABLE_E1_BAG        0     // 1로 바꾸면 봉투 배출기(L293D) 사용

#define SEG_COMMON_CATHODE   1     // 실습 키트(Lab 7) 기준 공통 음극. 공통 양극이면 0
#define RGB_COMMON_ANODE     1     // 실습 키트(Lab 4) RGB LED는 공통 양극 (LOW = 켜짐)

const uint8_t  SERVO_CLOSED_DEG = 0;     // 뚜껑 닫힘 각도 (조립 후 조정)
const uint8_t  SERVO_OPEN_DEG   = 90;    // 뚜껑 열림 각도 (조립 후 조정)
const uint16_t LID_OPEN_MS      = 3000;  // 뚜껑 열림 유지 시간
const uint16_t LID_MOVE_MS      = 600;   // 닫힘 동작 완료까지 기다리는 시간
const uint16_t BLINK_TOTAL_MS   = 3000;  // H 명령 깜빡임 총 시간
const uint16_t BLINK_PERIOD_MS  = 250;
const uint16_t RESULT_LED_MS    = 1500;  // OK/NG 표시 시간
const uint16_t RAINBOW_MS       = 3000;
const uint16_t BAG_RUN_MS       = 1500;  // E1 봉투 배출기 1회 구동 시간
const uint8_t  BAG_SPEED        = 200;   // E1 PWM (0~255)

// =====================================================================
// 핀 배치 (부록 C - 보드 B)
// =====================================================================
const uint8_t PIN_SERVO[4]   = {5, 6, 7, 8};        // 외부 5V 3A 전원
const uint8_t PIN_BIN_LED[4] = {22, 23, 24, 25};
const uint8_t PIN_RGB_R = 2, PIN_RGB_G = 3, PIN_RGB_B = 4;
const uint8_t PIN_SEG[8]     = {30, 31, 32, 33, 34, 35, 36, 37};  // a b c d e f g dp
const uint8_t PIN_DIGIT[4]   = {38, 39, 40, 41};    // 왼쪽 자리부터
const uint8_t PIN_BUZZER     = 12;
#if ENABLE_E1_BAG
const uint8_t PIN_BAG_EN = 11, PIN_BAG_IN1 = 26, PIN_BAG_IN2 = 27;
#endif
// 비워 둘 핀: 9, 10 (tone()의 Timer2), 44~46 (Servo의 Timer5)

// =====================================================================
// 전역 상태
// =====================================================================
Servo servos[4];

int8_t   openLid = -1;          // 열려 있는 뚜껑 번호 (0~3), 없으면 -1
uint8_t  lidPhase = 0;          // 0 없음, 1 열림, 2 닫는 중
uint32_t lidT0 = 0;

int8_t   blinkBin = -1;
uint32_t blinkT0 = 0;

enum RgbMode : uint8_t { RGB_OFF, RGB_GREEN, RGB_RED, RGB_RAINBOW };
RgbMode  rgbMode = RGB_OFF;
uint32_t rgbT0 = 0;

int16_t  segValue = -1;         // -1 = 꺼짐
uint8_t  segDigit = 0;
uint32_t segT = 0;

#if ENABLE_E1_BAG
bool     bagRunning = false;
uint32_t bagT0 = 0;
#endif

// 0~9 세그먼트 패턴 (비트0=a ... 비트6=g)
const uint8_t DIGIT_PATTERN[10] = {
  0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

// ---------------------------------------------------------------------
// 부저 멜로디 (논블로킹)
// ---------------------------------------------------------------------
struct Note { uint16_t freq; uint16_t ms; };
const Note MEL_OK[]    = {{1047, 120}, {1319, 120}, {1568, 220}};
const Note MEL_NG[]    = {{392, 250}, {0, 60}, {330, 400}};
const Note MEL_RB[]    = {{1047, 100}, {1319, 100}, {1568, 100}, {2093, 300}};
const Note* melody = nullptr;
uint8_t  melLen = 0, melIdx = 0;
uint32_t melT0 = 0;

void playMelody(const Note* m, uint8_t len) {
  melody = m; melLen = len; melIdx = 0; melT0 = millis();
  if (m[0].freq) tone(PIN_BUZZER, m[0].freq); else noTone(PIN_BUZZER);
}

void updateMelody() {
  if (!melody) return;
  if (millis() - melT0 < melody[melIdx].ms) return;
  melIdx++;
  if (melIdx >= melLen) { noTone(PIN_BUZZER); melody = nullptr; return; }
  melT0 = millis();
  if (melody[melIdx].freq) tone(PIN_BUZZER, melody[melIdx].freq);
  else noTone(PIN_BUZZER);
}

// ---------------------------------------------------------------------
// RGB
// ---------------------------------------------------------------------
void rgbWrite(uint8_t r, uint8_t g, uint8_t b) {
#if RGB_COMMON_ANODE
  analogWrite(PIN_RGB_R, 255 - r);
  analogWrite(PIN_RGB_G, 255 - g);
  analogWrite(PIN_RGB_B, 255 - b);
#else
  analogWrite(PIN_RGB_R, r);
  analogWrite(PIN_RGB_G, g);
  analogWrite(PIN_RGB_B, b);
#endif
}

void wheel(uint8_t pos, uint8_t& r, uint8_t& g, uint8_t& b) {
  if (pos < 85)       { r = 255 - pos * 3; g = pos * 3;       b = 0; }
  else if (pos < 170) { pos -= 85;  r = 0; g = 255 - pos * 3; b = pos * 3; }
  else                { pos -= 170; r = pos * 3; g = 0;       b = 255 - pos * 3; }
}

void updateRgb() {
  uint32_t el = millis() - rgbT0;
  switch (rgbMode) {
    case RGB_OFF: break;
    case RGB_GREEN:
    case RGB_RED:
      if (el >= RESULT_LED_MS) { rgbMode = RGB_OFF; rgbWrite(0, 0, 0); }
      break;
    case RGB_RAINBOW: {
      if (el >= RAINBOW_MS) { rgbMode = RGB_OFF; rgbWrite(0, 0, 0); break; }
      uint8_t r, g, b;
      wheel((uint8_t)(el / 4), r, g, b);
      rgbWrite(r, g, b);
      break;
    }
  }
}

// ---------------------------------------------------------------------
// 7세그 다이나믹 구동 (2ms마다 한 자리씩)
// ---------------------------------------------------------------------
void segAllOff() {
  for (uint8_t i = 0; i < 4; i++)
    digitalWrite(PIN_DIGIT[i], SEG_COMMON_CATHODE ? HIGH : LOW);
}

void updateSeg() {
  if (micros() - segT < 2000) return;
  segT = micros();
  segAllOff();
  if (segValue < 0) return;

  segDigit = (segDigit + 1) & 3;
  // 오른쪽 정렬, 앞자리 0은 끔 (0은 마지막 자리만 표시)
  uint16_t v = (uint16_t)segValue;
  uint8_t place = 3 - segDigit;            // 0 = 일의 자리
  uint16_t div = 1;
  for (uint8_t i = 0; i < place; i++) div *= 10;
  uint8_t pattern = 0;
  if (v >= div || place == 0) pattern = DIGIT_PATTERN[(v / div) % 10];

  for (uint8_t s = 0; s < 8; s++) {
    bool on = (pattern >> s) & 1;
    digitalWrite(PIN_SEG[s], SEG_COMMON_CATHODE ? on : !on);
  }
  digitalWrite(PIN_DIGIT[segDigit], SEG_COMMON_CATHODE ? LOW : HIGH);
}

// ---------------------------------------------------------------------
// 뚜껑
// ---------------------------------------------------------------------
void sendToA(const char* msg) {
  Serial1.print(msg);
  Serial1.print('\n');
}

void closeLidNow() {
  if (openLid < 0) return;
  servos[openLid].write(SERVO_CLOSED_DEG);
  lidPhase = 2;
  lidT0 = millis();
}

void openLidCmd(uint8_t n) {               // n = 0~3
  if (openLid >= 0 && openLid != n) {
    // 다른 뚜껑이 열려 있으면 즉시 닫고 완료 보고 (한 번에 하나만)
    servos[openLid].write(SERVO_CLOSED_DEG);
    char d[3] = {'D', (char)('1' + openLid), 0};
    sendToA(d);
  }
  openLid = n;
  servos[n].write(SERVO_OPEN_DEG);
  lidPhase = 1;
  lidT0 = millis();
}

void updateLid() {
  if (openLid < 0) return;
  uint32_t el = millis() - lidT0;
  if (lidPhase == 1 && el >= LID_OPEN_MS) {
    closeLidNow();
  } else if (lidPhase == 2 && el >= LID_MOVE_MS) {
    char d[3] = {'D', (char)('1' + openLid), 0};
    sendToA(d);
    Serial.print(F("[B] lid closed ")); Serial.println(d);
    openLid = -1;
    lidPhase = 0;
  }
}

// ---------------------------------------------------------------------
// 칸 LED 깜빡임
// ---------------------------------------------------------------------
void updateBlink() {
  if (blinkBin < 0) return;
  uint32_t el = millis() - blinkT0;
  if (el >= BLINK_TOTAL_MS) {
    digitalWrite(PIN_BIN_LED[blinkBin], LOW);
    blinkBin = -1;
    return;
  }
  digitalWrite(PIN_BIN_LED[blinkBin], ((el / BLINK_PERIOD_MS) & 1) ? LOW : HIGH);
}

// ---------------------------------------------------------------------
// E1 봉투 배출기
// ---------------------------------------------------------------------
#if ENABLE_E1_BAG
void updateBag() {
  if (bagRunning && millis() - bagT0 >= BAG_RUN_MS) {
    analogWrite(PIN_BAG_EN, 0);
    digitalWrite(PIN_BAG_IN1, LOW);
    digitalWrite(PIN_BAG_IN2, LOW);
    bagRunning = false;
  }
}
#endif

// ---------------------------------------------------------------------
// 모든 출력 끄기 (IDLE)
// ---------------------------------------------------------------------
void allIdle() {
  if (openLid >= 0) closeLidNow();
  for (uint8_t i = 0; i < 4; i++) digitalWrite(PIN_BIN_LED[i], LOW);
  blinkBin = -1;
  rgbMode = RGB_OFF;
  rgbWrite(0, 0, 0);
  segValue = -1;
  segAllOff();
  melody = nullptr;
  noTone(PIN_BUZZER);
}

// ---------------------------------------------------------------------
// 명령 처리
// ---------------------------------------------------------------------
bool handleCommand(const char* c) {
  size_t n = strlen(c);
  if (n == 0) return false;

  if (n == 2 && c[0] == 'L' && c[1] >= '1' && c[1] <= '4') {
    openLidCmd(c[1] - '1');
  } else if (n == 2 && c[0] == 'H' && c[1] >= '1' && c[1] <= '4') {
    if (blinkBin >= 0) digitalWrite(PIN_BIN_LED[blinkBin], LOW);
    blinkBin = c[1] - '1';
    blinkT0 = millis();
  } else if (strcmp(c, "OK") == 0) {
    rgbMode = RGB_GREEN; rgbT0 = millis(); rgbWrite(0, 255, 0);
    playMelody(MEL_OK, sizeof(MEL_OK) / sizeof(Note));
  } else if (strcmp(c, "NG") == 0) {
    rgbMode = RGB_RED; rgbT0 = millis(); rgbWrite(255, 0, 0);
    playMelody(MEL_NG, sizeof(MEL_NG) / sizeof(Note));
  } else if (n == 4 && c[0] == 'S' && isdigit(c[1]) && isdigit(c[2]) && isdigit(c[3])) {
    segValue = (c[1] - '0') * 100 + (c[2] - '0') * 10 + (c[3] - '0');
  } else if (strcmp(c, "RB") == 0) {
    rgbMode = RGB_RAINBOW; rgbT0 = millis();
    playMelody(MEL_RB, sizeof(MEL_RB) / sizeof(Note));
  } else if (strcmp(c, "IDLE") == 0) {
    allIdle();
  } else if (strcmp(c, "B1") == 0) {
#if ENABLE_E1_BAG
    digitalWrite(PIN_BAG_IN1, HIGH);
    digitalWrite(PIN_BAG_IN2, LOW);
    analogWrite(PIN_BAG_EN, BAG_SPEED);
    bagRunning = true;
    bagT0 = millis();
#endif
  } else {
    return false;                          // 알 수 없는 명령
  }
  return true;
}

// 줄 단위 수신 버퍼
struct LineReader {
  char buf[12];
  uint8_t len = 0;
  // 한 줄이 완성되면 true
  bool feed(char ch) {
    if (ch == '\r') return false;
    if (ch == '\n') { buf[len] = 0; len = 0; return true; }
    if (len < sizeof(buf) - 1) buf[len++] = ch;
    else len = 0;                          // 너무 긴 줄은 버림
    return false;
  }
};
LineReader fromA, fromUsb;

void pollSerial() {
  while (Serial1.available()) {
    if (fromA.feed((char)Serial1.read())) {
      bool ok = handleCommand(fromA.buf);
      if (ok) sendToA("K");                // 알아들은 명령에만 응답 -> A가 재전송
      Serial.print(F("[B] A> ")); Serial.print(fromA.buf);
      Serial.println(ok ? F(" (K)") : F(" (unknown)"));
    }
  }
  while (Serial.available()) {
    if (fromUsb.feed((char)Serial.read())) {
      for (char* p = fromUsb.buf; *p; p++) *p = toupper(*p);
      bool ok = handleCommand(fromUsb.buf);
      Serial.print(F("[B] USB> ")); Serial.print(fromUsb.buf);
      Serial.println(ok ? F(" ok") : F(" unknown"));
    }
  }
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);

  for (uint8_t i = 0; i < 4; i++) {
    pinMode(PIN_BIN_LED[i], OUTPUT);
    pinMode(PIN_DIGIT[i], OUTPUT);
    servos[i].attach(PIN_SERVO[i]);
    servos[i].write(SERVO_CLOSED_DEG);
  }
  for (uint8_t i = 0; i < 8; i++) pinMode(PIN_SEG[i], OUTPUT);
  pinMode(PIN_RGB_R, OUTPUT); pinMode(PIN_RGB_G, OUTPUT); pinMode(PIN_RGB_B, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
#if ENABLE_E1_BAG
  pinMode(PIN_BAG_EN, OUTPUT); pinMode(PIN_BAG_IN1, OUTPUT); pinMode(PIN_BAG_IN2, OUTPUT);
#endif
  allIdle();
  Serial.println(F("[B] SORT Board B ready"));
}

void loop() {
  pollSerial();
  updateLid();
  updateBlink();
  updateRgb();
  updateMelody();
  updateSeg();
#if ENABLE_E1_BAG
  updateBag();
#endif
}
