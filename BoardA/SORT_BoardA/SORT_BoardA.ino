/*
 * SORT (Smart On-site Recycling Tutor) - 보드 A : 판정 / 입력
 * 어드벤처디자인 2팀 · Arduino Mega 2560
 *
 * 역할: 사람 감지(PIR), 언어 선택, RFID(사용자·교구·관리자 카드), 준비 검사
 *       (로드셀·홀센서·확인 버튼), 칸 선택 판정, 퀴즈·포인트, EEPROM 저장,
 *       음성(DFPlayer)을 맡고, 보드 B에 출력 명령을 Serial1으로 보낸다.
 *
 * 기준 문서: docs/SORT_최종_실행계획서.md 부록 A(MVP), B(소프트웨어), C(핀), D(교구)
 * 이 코드는 Claude(AI)의 도움을 받아 작성했다.
 *
 * 필요한 라이브러리 (라이브러리 매니저에서 설치)
 *   - MFRC522            (GithubCommunity / miguelbalboa)
 *   - HX711              (Bogdan Necula / bogde)
 *   - DFRobotDFPlayerMini (DFRobot)
 *   - LiquidCrystal, SPI, EEPROM (기본 포함)
 *
 * 처음 쓰는 순서
 *   1) 업로드 후 시리얼 모니터 115200bps, 줄 끝 "새 줄(LF)"로 연다.
 *   2) 교구 태그 13개 등록: "REG 1" 입력 -> 1번 교구 태그를 대면 저장 ... "REG 13"
 *      (교구 태그를 먼저 등록하지 않으면 사용자 카드로 자동 등록되므로 주의)
 *   3) 관리자 카드 등록: 전원을 켤 때 MENU(30)+OK(31) 버튼을 함께 누르고 있거나 "REG ADMIN"
 *   4) 로드셀 보정: 검사대를 비우고 "TARE" -> 아는 무게(예: 100g)를 올리고 "CAL 100"
 *   5) 빈 무게 실측 후 아래 ITEM_EMPTY_G 값을 고친다.
 *   "HELP"로 전체 명령을 볼 수 있다.
 */

#include <SPI.h>
#include <MFRC522.h>
#include <HX711.h>
#include <LiquidCrystal.h>
#include <EEPROM.h>
#include <DFRobotDFPlayerMini.h>

// =====================================================================
// 설정 (실측 후 고칠 값은 여기에 모았다)
// =====================================================================
#define ENABLE_E1_BAG  0          // 1: 포인트 교환 승인 시 보드 B에 "B1"(봉투 배출) 전송

const uint32_t PREP_LIMIT_MS     = 10000;  // 준비 검사 제한 시간 (F8)
const uint32_t CHOOSE_LIMIT_MS   = 10000;  // 칸 선택 제한 시간 (F8)
const uint32_t REWARD_LIMIT_MS   = 10000;  // 관리자 승인 대기 (F12)
const uint32_t IDLE_LIMIT_MS     = 30000;  // 무입력 자동 복귀 (F15)
const uint32_t JUDGE_SHOW_MS     = 3500;   // 판정 결과 보여 주는 시간
const uint32_t RESULT_SHOW_MS    = 4000;   // 퀴즈 결과 보여 주는 시간
const uint32_t LINK_ACK_MS       = 200;    // 보드 B 응답 대기 (F14)

const uint8_t  QUIZ_COUNT        = 5;
const uint8_t  POINT_PER_CORRECT = 20;
const uint8_t  DAILY_LIMIT       = 60;     // 오늘 적립 한도 (관리자 카드로 초기화)
const uint16_t REWARD_COST       = 100;
const uint8_t  MAX_USERS         = 30;

const float    EMPTY_MARGIN_G    = 15.0;   // 빈 무게 + 15g 초과 = 내용물 있음
const float    PLACE_MIN_G       = 5.0;    // 이보다 가벼우면 "검사대에 올려 주세요"
const float    DEFAULT_CAL       = 420.0;  // HX711 보정값 기본 (CAL 명령으로 바꾸면 EEPROM 저장)
const uint8_t  DF_VOLUME         = 22;     // DFPlayer 음량 0~30

// 품목별 빈 무게(g) - ★부품 도착 후 실측해서 고칠 것 (비우기 검사 품목만 사용)
//                          1   2   3   4  5  6  7  8  9 10 11   12  13
const float ITEM_EMPTY_G[13] = {20, 15, 25, 30, 0, 0, 0, 0, 0, 0, 0, 300, 0};

// =====================================================================
// 핀 배치 (부록 C - 보드 A)
// =====================================================================
const uint8_t PIN_RFID_SS = 53, PIN_RFID_RST = 49;       // SCK 52, MOSI 51, MISO 50, 3.3V 전원
const uint8_t PIN_HX_DT = 3, PIN_HX_SCK = 4;
// DFPlayer: Serial2 (TX2 16 -> 1kΩ -> RX, RX2 17 <- TX)
// 보드 B : Serial1 (TX1 18, RX1 19), GND 공통
const uint8_t PIN_LCD_RS = 22, PIN_LCD_E = 23, PIN_LCD_D4 = 24, PIN_LCD_D5 = 25,
              PIN_LCD_D6 = 26, PIN_LCD_D7 = 27;
// 버튼 10개 (INPUT_PULLUP, 누르면 LOW)
//   0 MENU(언어/메뉴) 30, 1 OK 31, 2~5 칸1~4 32~35, 6~9 비닐·종이·유리·음식물 36~39
const uint8_t PIN_BTN[10] = {30, 31, 32, 33, 34, 35, 36, 37, 38, 39};
const uint8_t PIN_HALL = 40;      // Gravity 디지털 홀센서 SEN0185 (전극성: 자석 극 무관) : 자석(라벨) 있으면 LOW
                                  // 실물이 반대로 나오면(T HALL로 확인) labelPresent()의 LOW를 HIGH로 바꾼다
const uint8_t PIN_PIR  = 41;      // HC-SR501 : 감지 시 HIGH
const uint8_t PIN_SEED = A15;     // 미연결 (난수 시드)
// 확장: 구리 전극 42, 투과 LED 43, CdS A0, 초음파 44·45 (이 버전에서는 사용 안 함)

enum { BTN_MENU = 0, BTN_OK = 1 };   // 2~9 = 칸 1~8

// =====================================================================
// 교구 13종 (부록 D.1)
// =====================================================================
// 정답 칸: 1 투명페트 2 플라스틱 3 캔 4 일반 (뚜껑 있음) / 5 비닐 6 종이 7 유리 8 음식물 (버튼)
enum : uint8_t { P_EMPTY = 1, P_LABEL = 2, P_RINSE = 4, P_TAPE = 8 };

struct ItemInfo { char name[13]; uint8_t bin; uint8_t prep; };
const ItemInfo ITEMS[13] PROGMEM = {
  {"PET bottle",   1, P_EMPTY | P_LABEL},
  {"Drink can",    3, P_EMPTY},
  {"Color bottle", 2, P_EMPTY},
  {"Food tray",    2, P_RINSE},
  {"Clear cup",    2, 0},
  {"Toothbrush",   4, 0},
  {"Straw",        4, 0},
  {"Receipt",      4, 0},
  {"Chicken bone", 4, 0},
  {"Snack bag",    5, 0},
  {"Parcel box",   6, P_TAPE},
  {"Soju bottle",  7, P_EMPTY},
  {"Orange peel",  8, 0},
};
const char BIN_NAMES[9][9] PROGMEM = {
  "", "PET", "Plastic", "Can", "General", "Vinyl", "Paper", "Glass", "Food"
};
const char LANG_NAMES[4][11] PROGMEM = {"KOREAN", "ENGLISH", "CHINESE", "VIETNAMESE"};

// =====================================================================
// 음성 파일 번호 (부록 B.5) : MicroSD /01~/04 폴더 = 한·영·중·베
// =====================================================================
enum : uint8_t {
  V_ITEM_NAME = 1,     // 001~013 품목 이름
  V_REASON    = 21,    // 021~033 품목별 정답 이유
  V_HELLO = 41, V_SELECT_MODE, V_TAP_CARD, V_TAP_ITEM, V_EMPTY_IT, V_REMOVE_LABEL,
  V_RINSE, V_REMOVE_TAPE, V_READY, V_CHOOSE_BIN, V_TIME_OVER, V_BYE,          // 041~052
  V_CORRECT = 61, V_WRONG, V_SCORE, V_APPROVED, V_DAILY_LIMIT, V_REWARD_OK    // 061~066
};

// =====================================================================
// EEPROM 메모리 맵 (부록 B.4, ② 관리자 초기화 기준)
// =====================================================================
const int EE_LANG       = 0;    // 1B
const int EE_WRONG      = 1;    // 13B (1~13)
const int EE_USAGE      = 16;   // 2B
const int EE_ADMIN_UID  = 20;   // 4B
const int EE_USER_COUNT = 24;   // 1B
const int EE_CAL        = 26;   // 4B float  (추가: 로드셀 보정값)
const int EE_MAGIC      = 30;   // 2B 'S',1  (추가: 초기화 여부 표시)
const int EE_USERS      = 32;   // 30명 x 7B = 210B (UID 4 + 누적 2 + 오늘 1)
const int EE_ITEM_UIDS  = 256;  // 13 x 4B = 52B (추가: 교구 태그 UID)
const uint8_t USER_SIZE = 7;

// =====================================================================
// 장치
// =====================================================================
MFRC522 rfid(PIN_RFID_SS, PIN_RFID_RST);
HX711 scale;
LiquidCrystal lcd(PIN_LCD_RS, PIN_LCD_E, PIN_LCD_D4, PIN_LCD_D5, PIN_LCD_D6, PIN_LCD_D7);
DFRobotDFPlayerMini dfp;

bool hasRfid = false, hasScale = false, hasAudio = false;

// =====================================================================
// 상태 머신 (부록 B.1)
// =====================================================================
enum State : uint8_t {
  ST_STANDBY, ST_LANG, ST_USER, ST_MODE, ST_TAG, ST_PREP, ST_CHOOSE,
  ST_RESULT, ST_REWARD, ST_ADMIN
};
const char STATE_NAMES[10][8] PROGMEM = {
  "STANDBY", "LANG", "USER", "MODE", "TAG", "PREP", "CHOOSE", "RESULT", "REWARD", "ADMIN"
};

// 태그 종류 (Arduino IDE 함수 원형 자동 생성 때문에 함수보다 먼저 선언)
enum TagKind : uint8_t { TAG_NONE, TAG_ADMIN, TAG_ITEM, TAG_OTHER };

State    state = ST_STANDBY;
uint32_t stateT0 = 0;          // 상태 진입 시각
uint8_t  phase = 0;            // 상태 안의 세부 단계
uint32_t phaseT0 = 0;
uint32_t lastInputT = 0;

uint8_t  lang = 0;             // 0 한 1 영 2 중 3 베
bool     quizMode = false;
uint8_t  menuSel = 0;
int8_t   curUser = -1;
uint8_t  curItem = 0;          // 1~13
bool     prepPassed = false;
uint8_t  prepNeed = 0xFF;      // 현재 부족한 준비 항목 (안내 변경 감지용)
bool     prepOkPressed = false;
uint8_t  quizItems[QUIZ_COUNT];
uint8_t  quizIdx = 0;
uint8_t  quizScore = 0;
uint8_t  lastEarned = 0;

float    weightG = 0;

// =====================================================================
// 유틸리티
// =====================================================================
void itemName(uint8_t id, char* out) {             // out >= 13B
  memcpy_P(out, ITEMS[id - 1].name, 13);
}
uint8_t itemBin(uint8_t id)  { return pgm_read_byte(&ITEMS[id - 1].bin); }
uint8_t itemPrep(uint8_t id) { return pgm_read_byte(&ITEMS[id - 1].prep); }
void binName(uint8_t b, char* out) { strcpy_P(out, BIN_NAMES[b]); }   // out >= 9B

// ---------------------------------------------------------------------
// LCD (버퍼에 쓰고 바뀐 줄만 갱신)
// ---------------------------------------------------------------------
char lcdBuf[2][17], lcdShown[2][17];
uint32_t linkErrUntil = 0;

void lcdFmt(uint8_t row, const char* fmtP, ...) {
  char tmp[33];
  va_list ap; va_start(ap, fmtP);
  vsnprintf_P(tmp, sizeof(tmp), fmtP, ap);
  va_end(ap);
  uint8_t n = strlen(tmp); if (n > 16) n = 16;
  memset(lcdBuf[row], ' ', 16);
  memcpy(lcdBuf[row], tmp, n);
  lcdBuf[row][16] = 0;
}

void lcdRefresh() {
  static uint32_t t = 0;
  if (millis() - t < 40) return;
  t = millis();
  for (uint8_t r = 0; r < 2; r++) {
    char line[17];
    memcpy(line, lcdBuf[r], 17);
    if (r == 0 && millis() < linkErrUntil) memcpy(line, "LINK ERROR      ", 17);
    if (memcmp(line, lcdShown[r], 16) != 0) {
      lcd.setCursor(0, r);
      lcd.print(line);
      memcpy(lcdShown[r], line, 17);
    }
  }
}

// ---------------------------------------------------------------------
// 보드 B 통신 : 큐 + K 응답 대기 + 1회 재전송 (부록 B.3, F14)
// ---------------------------------------------------------------------
const uint8_t LQ_SIZE = 8;
char     lq[LQ_SIZE][6];
uint8_t  lqHead = 0, lqCount = 0;
bool     lqWaiting = false;
uint8_t  lqTries = 0;
uint32_t lqSentT = 0;
uint32_t linkSent = 0, linkAcked = 0, linkRetried = 0, linkFailed = 0;

void linkSend(const char* cmd) {
  if (lqCount >= LQ_SIZE) {                       // 가득 차면 가장 오래된 것 버림
    lqHead = (lqHead + 1) % LQ_SIZE; lqCount--; lqWaiting = false; linkFailed++;
  }
  uint8_t tail = (lqHead + lqCount) % LQ_SIZE;
  strncpy(lq[tail], cmd, 5); lq[tail][5] = 0;
  lqCount++;
}
void linkSendNum(char prefix, uint16_t v) {         // 예: S020
  char b[6];
  if (prefix == 'S') snprintf_P(b, sizeof(b), PSTR("S%03u"), v > 999 ? 999 : v);
  else snprintf_P(b, sizeof(b), PSTR("%c%u"), prefix, v);
  linkSend(b);
}

void linkTransmitHead() {
  Serial1.print(lq[lqHead]); Serial1.print('\n');
  lqSentT = millis(); lqWaiting = true;
  linkSent++;
}

void linkPop() { lqHead = (lqHead + 1) % LQ_SIZE; lqCount--; lqWaiting = false; lqTries = 0; }

char linkRx[8]; uint8_t linkRxLen = 0;
void linkUpdate() {
  while (Serial1.available()) {
    char c = Serial1.read();
    if (c == '\r') continue;
    if (c != '\n') { if (linkRxLen < 7) linkRx[linkRxLen++] = c; continue; }
    linkRx[linkRxLen] = 0; linkRxLen = 0;
    if (strcmp(linkRx, "K") == 0) {
      if (lqWaiting) { linkAcked++; linkPop(); }
    } else if (linkRx[0] == 'D') {
      Serial.print(F("[A] B> lid closed ")); Serial.println(linkRx);
    }
  }
  if (lqWaiting && millis() - lqSentT >= LINK_ACK_MS) {
    if (lqTries == 0) { lqTries = 1; linkRetried++; linkTransmitHead(); linkSent--; }
    else {
      Serial.print(F("[A] LINK ERROR: ")); Serial.println(lq[lqHead]);
      linkFailed++; linkErrUntil = millis() + 1500; linkPop();
    }
  }
  if (!lqWaiting && lqCount > 0) { lqTries = 0; linkTransmitHead(); }
}

// ---------------------------------------------------------------------
// 음성 : 큐로 순서대로 재생 (예: "정답" -> "이유")
// ---------------------------------------------------------------------
uint8_t  aq[4]; uint8_t aqCount = 0;
bool     aPlaying = false;
uint32_t aStartT = 0;

void say(uint8_t file, bool clearQueue = true) {
  if (clearQueue) { aqCount = 0; aPlaying = false; }
  if (aqCount < 4) aq[aqCount++] = file;
}
void sayMore(uint8_t file) { say(file, false); }

void audioUpdate() {
  if (hasAudio && dfp.available()) {
    if (dfp.readType() == DFPlayerPlayFinished && millis() - aStartT > 300) aPlaying = false;
  }
  if (aPlaying && millis() - aStartT > 8000) aPlaying = false;   // 이벤트 누락 대비
  if (!aPlaying && aqCount > 0) {
    uint8_t f = aq[0];
    for (uint8_t i = 1; i < aqCount; i++) aq[i - 1] = aq[i];
    aqCount--;
    Serial.print(F("[A] voice /0")); Serial.print(lang + 1);
    Serial.print('/'); if (f < 100) Serial.print('0'); if (f < 10) Serial.print('0');
    Serial.println(f);
    if (hasAudio) dfp.playFolder(lang + 1, f);
    aPlaying = true; aStartT = millis();
  }
}

// ---------------------------------------------------------------------
// 버튼 (디바운스, 누르는 순간만 이벤트)
// ---------------------------------------------------------------------
uint8_t  btnStable[10], btnLast[10];
uint32_t btnT[10];
uint16_t btnPressed = 0;          // 이번 loop에서 눌린 버튼 비트

void pollButtons() {
  btnPressed = 0;
  for (uint8_t i = 0; i < 10; i++) {
    uint8_t v = digitalRead(PIN_BTN[i]);
    if (v != btnLast[i]) { btnLast[i] = v; btnT[i] = millis(); }
    if (millis() - btnT[i] > 25 && v != btnStable[i]) {
      btnStable[i] = v;
      if (v == LOW) { btnPressed |= (1 << i); lastInputT = millis(); }
    }
  }
}
bool pressed(uint8_t i) { return btnPressed & (1 << i); }
int8_t pressedBin() {             // 1~8, 없으면 0
  for (uint8_t i = 2; i < 10; i++) if (pressed(i)) return i - 1;
  return 0;
}

// ---------------------------------------------------------------------
// EEPROM
// ---------------------------------------------------------------------
void eeReadUid(int addr, uint8_t* uid) { for (uint8_t i = 0; i < 4; i++) uid[i] = EEPROM.read(addr + i); }
void eeWriteUid(int addr, const uint8_t* uid) { for (uint8_t i = 0; i < 4; i++) EEPROM.update(addr + i, uid[i]); }
bool uidEq(const uint8_t* a, const uint8_t* b) { return memcmp(a, b, 4) == 0; }
bool uidEmpty(const uint8_t* u) { return u[0] == 0xFF && u[1] == 0xFF && u[2] == 0xFF && u[3] == 0xFF; }

int userAddr(uint8_t i) { return EE_USERS + i * USER_SIZE; }
uint16_t userTotal(uint8_t i) { return EEPROM.read(userAddr(i) + 4) | (EEPROM.read(userAddr(i) + 5) << 8); }
uint8_t  userToday(uint8_t i) { return EEPROM.read(userAddr(i) + 6); }
void setUserTotal(uint8_t i, uint16_t v) { EEPROM.update(userAddr(i) + 4, v & 0xFF); EEPROM.update(userAddr(i) + 5, v >> 8); }
void setUserToday(uint8_t i, uint8_t v)  { EEPROM.update(userAddr(i) + 6, v); }
uint8_t userCount() { uint8_t c = EEPROM.read(EE_USER_COUNT); return c > MAX_USERS ? 0 : c; }

uint8_t wrongCount(uint8_t id) { return EEPROM.read(EE_WRONG + id - 1); }
void addWrong(uint8_t id) { uint8_t w = wrongCount(id); if (w < 250) EEPROM.update(EE_WRONG + id - 1, w + 1); }

void eeFormat() {
  EEPROM.update(EE_LANG, 0);
  for (uint8_t i = 0; i < 13; i++) EEPROM.update(EE_WRONG + i, 0);
  EEPROM.update(EE_USAGE, 0); EEPROM.update(EE_USAGE + 1, 0);
  for (uint8_t i = 0; i < 4; i++) EEPROM.update(EE_ADMIN_UID + i, 0xFF);
  EEPROM.update(EE_USER_COUNT, 0);
  EEPROM.put(EE_CAL, DEFAULT_CAL);
  for (int i = 0; i < 13 * 4; i++) EEPROM.update(EE_ITEM_UIDS + i, 0xFF);
  EEPROM.update(EE_MAGIC, 'S'); EEPROM.update(EE_MAGIC + 1, 1);
  Serial.println(F("[A] EEPROM formatted"));
}

// ---------------------------------------------------------------------
// RFID
// ---------------------------------------------------------------------
uint8_t tagUid[4];
uint8_t lastUid[4] = {0, 0, 0, 0};
uint32_t lastUidT = 0;

bool readTag() {                  // 새 카드를 읽으면 true (같은 카드는 1.5초 무시)
  static uint32_t t = 0;
  if (!hasRfid || millis() - t < 60) return false;
  t = millis();
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return false;
  for (uint8_t i = 0; i < 4; i++) tagUid[i] = rfid.uid.uidByte[i];
  rfid.PICC_HaltA();
  if (uidEq(tagUid, lastUid) && millis() - lastUidT < 1500) { lastUidT = millis(); return false; }
  memcpy(lastUid, tagUid, 4); lastUidT = millis();
  lastInputT = millis();
  return true;
}

uint8_t tagItemId = 0;
TagKind classifyTag() {
  uint8_t u[4];
  eeReadUid(EE_ADMIN_UID, u);
  if (!uidEmpty(u) && uidEq(u, tagUid)) return TAG_ADMIN;
  for (uint8_t i = 0; i < 13; i++) {
    eeReadUid(EE_ITEM_UIDS + i * 4, u);
    if (uidEq(u, tagUid)) { tagItemId = i + 1; return TAG_ITEM; }
  }
  return TAG_OTHER;
}

int8_t findUser(const uint8_t* uid) {
  uint8_t n = userCount(), u[4];
  for (uint8_t i = 0; i < n; i++) { eeReadUid(userAddr(i), u); if (uidEq(u, uid)) return i; }
  return -1;
}

void printUid(const uint8_t* u) {
  for (uint8_t i = 0; i < 4; i++) { if (u[i] < 16) Serial.print('0'); Serial.print(u[i], HEX); if (i < 3) Serial.print(':'); }
}

// ---------------------------------------------------------------------
// 로드셀
// ---------------------------------------------------------------------
void scaleUpdate() {
  if (hasScale && scale.is_ready()) {
    float g = scale.get_units(1);
    weightG = weightG * 0.6 + g * 0.4;      // 간단한 평활
  }
}
bool labelPresent() { return digitalRead(PIN_HALL) == LOW; }

// =====================================================================
// 상태 전환
// =====================================================================
void enterState(State s) {
  state = s; stateT0 = millis(); phase = 0; phaseT0 = millis();
  char n[8]; strcpy_P(n, STATE_NAMES[s]);
  Serial.print(F("[A] STATE -> ")); Serial.println(n);
  char buf[13];

  switch (s) {
    case ST_STANDBY:
      linkSend("IDLE");
      curUser = -1;
      lcdFmt(0, PSTR("  SORT  Tutor"));
      lcdFmt(1, PSTR(" Come closer :)"));
      break;

    case ST_LANG: {
      say(V_HELLO);
      char ln[11]; strcpy_P(ln, LANG_NAMES[lang]);
      lcdFmt(0, PSTR("Lang: %s"), ln);
      lcdFmt(1, PSTR("MENU:next OK:set"));
      break;
    }

    case ST_USER:
      say(V_TAP_CARD);
      lcdFmt(0, PSTR("Tap your card"));
      lcdFmt(1, PSTR("(user key tag)"));
      break;

    case ST_MODE:
      say(V_SELECT_MODE);
      menuSel = quizMode ? 1 : 0;
      linkSend("S000");
      break;

    case ST_TAG:
      if (quizMode) {
        uint8_t id = quizItems[quizIdx];
        itemName(id, buf);
        lcdFmt(0, PSTR("Q%u/%u Tap item:"), quizIdx + 1, QUIZ_COUNT);
        lcdFmt(1, PSTR("%s"), buf);
        say(V_TAP_ITEM); sayMore(V_ITEM_NAME + id - 1);
      } else {
        lcdFmt(0, PSTR("Tap an item"));
        lcdFmt(1, PSTR("[Learn mode]"));
        say(V_TAP_ITEM);
      }
      break;

    case ST_PREP:
      prepNeed = 0xFF; prepOkPressed = false; prepPassed = false;
      break;

    case ST_CHOOSE:
      say(V_CHOOSE_BIN, false);
      break;

    case ST_RESULT: {
      uint8_t today = userToday(curUser);
      uint8_t room = today >= DAILY_LIMIT ? 0 : DAILY_LIMIT - today;
      lastEarned = quizScore < room ? quizScore : room;
      setUserToday(curUser, today + lastEarned);
      setUserTotal(curUser, userTotal(curUser) + lastEarned);
      linkSendNum('S', quizScore);
      say(V_SCORE);
      if (lastEarned < quizScore) sayMore(V_DAILY_LIMIT);
      lcdFmt(0, PSTR("Score %u  +%upt"), quizScore, lastEarned);
      lcdFmt(1, lastEarned < quizScore ? PSTR("Total %u LIMIT") : PSTR("Total %u pts"),
             userTotal(curUser));
      Serial.print(F("[A] quiz score=")); Serial.print(quizScore);
      Serial.print(F(" earned=")); Serial.println(lastEarned);
      break;
    }

    case ST_REWARD:
      say(V_REWARD_OK);
      lcdFmt(0, PSTR("%upt -> Bag!"), REWARD_COST);
      break;

    case ST_ADMIN:
      menuSel = 0;
      break;
  }
}

// 퀴즈 출제 : 가중치 1 + 2 x 오답횟수, 중복 없이 5개 (부록 B.2)
void buildQuiz() {
  uint16_t w[13];
  for (uint8_t i = 0; i < 13; i++) w[i] = 1 + 2 * wrongCount(i + 1);
  for (uint8_t q = 0; q < QUIZ_COUNT; q++) {
    uint16_t sum = 0;
    for (uint8_t i = 0; i < 13; i++) sum += w[i];
    long r = random(sum);
    uint8_t pick = 0;
    for (uint8_t i = 0; i < 13; i++) {
      if (r < w[i]) { pick = i; break; }
      r -= w[i];
    }
    quizItems[q] = pick + 1;
    w[pick] = 0;
  }
  quizIdx = 0; quizScore = 0;
  Serial.print(F("[A] quiz:"));
  for (uint8_t q = 0; q < QUIZ_COUNT; q++) { Serial.print(' '); Serial.print(quizItems[q]); }
  Serial.println();
}

// 준비 검사에서 지금 부족한 항목
enum : uint8_t { NEED_NONE, NEED_PLACE, NEED_EMPTY, NEED_LABEL, NEED_RINSE, NEED_TAPE };
uint8_t currentPrepNeed() {
  uint8_t p = itemPrep(curItem);
  if (p & P_EMPTY) {
    if (weightG < PLACE_MIN_G) return NEED_PLACE;
    if (weightG > ITEM_EMPTY_G[curItem - 1] + EMPTY_MARGIN_G) return NEED_EMPTY;
  }
  if ((p & P_LABEL) && labelPresent()) return NEED_LABEL;
  if ((p & P_RINSE) && !prepOkPressed) return NEED_RINSE;
  if ((p & P_TAPE) && !prepOkPressed) return NEED_TAPE;
  return NEED_NONE;
}
const char NEED_TEXT[6][17] PROGMEM = {
  "Ready!", "Put on scale", "Empty it!", "Remove label!", "Rinsed? press OK", "Tape off? OK"
};
uint8_t needVoice(uint8_t n) {
  switch (n) {
    case NEED_EMPTY: return V_EMPTY_IT;
    case NEED_LABEL: return V_REMOVE_LABEL;
    case NEED_RINSE: return V_RINSE;
    case NEED_TAPE:  return V_REMOVE_TAPE;
    default:         return 0;
  }
}
// 시간 초과 때 보여 줄 "해야 했던 일"
void prepAnswerText(char* out) {           // out >= 17
  uint8_t p = itemPrep(curItem);
  out[0] = 0;
  if (p & P_EMPTY) strcat_P(out, PSTR("Empty "));
  if (p & P_LABEL) strcat_P(out, PSTR("Label "));
  if (p & P_RINSE) strcat_P(out, PSTR("Rinse "));
  if (p & P_TAPE)  strcat_P(out, PSTR("Tape "));
}

// 판정 (F9) : result 0 정답, 1 오답, 2 시간 초과
void judge(uint8_t result, uint8_t chosen) {
  uint8_t ans = itemBin(curItem);
  char an[9]; binName(ans, an);
  if (result == 0) {
    if (ans <= 4) linkSendNum('L', ans);
    linkSend("OK");
    say(V_CORRECT, false); sayMore(V_REASON + curItem - 1);
    if (quizMode) {
      if (prepPassed) quizScore += POINT_PER_CORRECT;
      else addWrong(curItem);                 // 준비 검사 시간 초과 + 정답 = 0점, 오답 +1
      linkSendNum('S', quizScore);
    }
    if (!quizMode)       lcdFmt(0, PSTR("Correct!"));
    else if (prepPassed) lcdFmt(0, PSTR("Correct! +%u"), POINT_PER_CORRECT);
    else                 lcdFmt(0, PSTR("Correct! +0 prep"));
    lcdFmt(1, PSTR("-> %s"), an);
  } else {
    if (result == 1) { linkSend("NG"); say(V_WRONG, false); }
    else             { say(V_TIME_OVER, false); }
    if (ans <= 4) linkSendNum('H', ans);
    sayMore(V_REASON + curItem - 1);
    addWrong(curItem);
    if (result == 1) {
      char cn[9]; binName(chosen, cn);
      lcdFmt(0, PSTR("Wrong! not %s"), cn);
    } else lcdFmt(0, PSTR("Time over!"));
    lcdFmt(1, PSTR("Answer: %s"), an);
  }
  Serial.print(F("[A] judge item=")); Serial.print(curItem);
  Serial.print(F(" chosen=")); Serial.print(chosen);
  Serial.print(F(" answer=")); Serial.print(ans);
  Serial.print(F(" result=")); Serial.println(result == 0 ? F("correct") : result == 1 ? F("wrong") : F("timeout"));
}

// =====================================================================
// 상태별 동작
// =====================================================================
void runStateMachine(bool tagged) {
  uint32_t now = millis();
  uint32_t inState = now - stateT0;
  char buf[17];

  // 공통 : 30초 무입력이면 대기로 (F15)
  if (state != ST_STANDBY && now - lastInputT > IDLE_LIMIT_MS) {
    Serial.println(F("[A] idle timeout"));
    say(V_BYE);
    enterState(ST_STANDBY);
    return;
  }

  TagKind kind = tagged ? classifyTag() : TAG_NONE;

  // PIR은 감지가 시작되는 순간만 사용 (계속 서 있어도 반복 시작하지 않음)
  static uint8_t lastPir = LOW;
  uint8_t pir = digitalRead(PIN_PIR);
  bool pirRose = (pir == HIGH && lastPir == LOW);
  lastPir = pir;

  switch (state) {
    // ---------------------------------------------------------------
    case ST_STANDBY:
      if (kind == TAG_ADMIN) { enterState(ST_ADMIN); break; }
      if (pirRose || btnPressed) {
        lastInputT = now;
        enterState(ST_LANG);
      }
      break;

    // ---------------------------------------------------------------
    case ST_LANG:
      if (pressed(BTN_MENU)) {
        lang = (lang + 1) % 4;
        char ln[11]; strcpy_P(ln, LANG_NAMES[lang]);
        lcdFmt(0, PSTR("Lang: %s"), ln);
        say(V_HELLO);
      } else if (pressed(BTN_OK)) {
        EEPROM.update(EE_LANG, lang);
        enterState(ST_USER);
      }
      break;

    // ---------------------------------------------------------------
    case ST_USER:
      if (kind == TAG_OTHER) {
        int8_t u = findUser(tagUid);
        if (u < 0) {
          uint8_t n = userCount();
          if (n >= MAX_USERS) { lcdFmt(1, PSTR("User list full")); break; }
          u = n;
          eeWriteUid(userAddr(u), tagUid);
          setUserTotal(u, 0); setUserToday(u, 0);
          EEPROM.update(EE_USER_COUNT, n + 1);
          Serial.print(F("[A] new user #")); Serial.println(u);
        }
        curUser = u;
        uint16_t use = EEPROM.read(EE_USAGE) | (EEPROM.read(EE_USAGE + 1) << 8);
        use++; EEPROM.update(EE_USAGE, use & 0xFF); EEPROM.update(EE_USAGE + 1, use >> 8);
        Serial.print(F("[A] user #")); Serial.print(u); Serial.print(' '); printUid(tagUid);
        Serial.print(F(" total=")); Serial.println(userTotal(u));
        enterState(ST_MODE);
      } else if (kind == TAG_ITEM || kind == TAG_ADMIN) {
        lcdFmt(1, PSTR("Use USER card!"));
      }
      break;

    // ---------------------------------------------------------------
    case ST_MODE:
      if (pressed(BTN_MENU)) menuSel ^= 1;
      lcdFmt(0, menuSel ? PSTR(" Learn  >Quiz") : PSTR(">Learn   Quiz"));
      lcdFmt(1, PSTR("P:%u T:%u/%u"), userTotal(curUser), userToday(curUser), DAILY_LIMIT);
      if (pressed(BTN_OK)) {
        quizMode = menuSel == 1;
        if (quizMode) buildQuiz();
        enterState(ST_TAG);
      }
      break;

    // ---------------------------------------------------------------
    case ST_TAG:
      if (kind == TAG_ITEM) {
        if (quizMode && tagItemId != quizItems[quizIdx]) {
          lcdFmt(1, PSTR("Not this item!"));
          say(V_ITEM_NAME + quizItems[quizIdx] - 1);
          break;
        }
        curItem = tagItemId;
        itemName(curItem, buf);
        Serial.print(F("[A] item ")); Serial.print(curItem); Serial.print(' '); Serial.println(buf);
        if (!quizMode) say(V_ITEM_NAME + curItem - 1);
        if (itemPrep(curItem) == 0) {        // 준비 검사 없는 품목
          prepPassed = true;
          lcdFmt(0, PSTR("%s"), buf);
          enterState(ST_CHOOSE);
        } else {
          enterState(ST_PREP);
        }
      } else if (kind != TAG_NONE) {
        lcdFmt(1, PSTR("Tap an ITEM tag"));
      }
      break;

    // ---------------------------------------------------------------
    case ST_PREP: {
      if (phase == 0) {
        if (pressed(BTN_OK)) prepOkPressed = true;
        uint8_t need = currentPrepNeed();
        if (need != prepNeed) {
          uint8_t v = needVoice(need);
          if (v) say(v, prepNeed != 0xFF);    // 첫 안내는 품목 이름 뒤에 이어서
          prepNeed = need;
        }
        itemName(curItem, buf);
        uint8_t left = inState >= PREP_LIMIT_MS ? 0 : (PREP_LIMIT_MS - inState + 999) / 1000;
        lcdFmt(0, PSTR("%-12s %2us"), buf, left);
        strcpy_P(buf, NEED_TEXT[need]);
        lcdFmt(1, PSTR("%s"), buf);
        if (need == NEED_NONE) {
          prepPassed = true;
          say(V_READY);
          Serial.println(F("[A] prep passed"));
          enterState(ST_CHOOSE);
        } else if (inState >= PREP_LIMIT_MS) {
          prepPassed = false;
          say(V_TIME_OVER);
          prepAnswerText(buf);
          lcdFmt(0, PSTR("Time over! Need"));
          lcdFmt(1, PSTR("%s"), buf);
          Serial.println(F("[A] prep timeout"));
          phase = 1; phaseT0 = now;
        }
      } else if (now - phaseT0 >= 2000) {
        enterState(ST_CHOOSE);
      }
      break;
    }

    // ---------------------------------------------------------------
    case ST_CHOOSE:
      if (phase == 0) {
        uint8_t left = inState >= CHOOSE_LIMIT_MS ? 0 : (CHOOSE_LIMIT_MS - inState + 999) / 1000;
        itemName(curItem, buf);
        lcdFmt(0, PSTR("Which bin?  %2us"), left);
        lcdFmt(1, PSTR("%s"), buf);
        int8_t b = pressedBin();
        if (b) {
          judge(b == itemBin(curItem) ? 0 : 1, b);
          phase = 1; phaseT0 = now;
        } else if (inState >= CHOOSE_LIMIT_MS) {
          judge(2, 0);
          phase = 1; phaseT0 = now;
        }
      } else if (now - phaseT0 >= JUDGE_SHOW_MS) {
        lastInputT = now;
        if (quizMode) {
          quizIdx++;
          if (quizIdx >= QUIZ_COUNT) enterState(ST_RESULT);
          else enterState(ST_TAG);
        } else enterState(ST_TAG);
      }
      break;

    // ---------------------------------------------------------------
    case ST_RESULT:
      if (inState >= RESULT_SHOW_MS) {
        lastInputT = now;
        if (userTotal(curUser) >= REWARD_COST) enterState(ST_REWARD);
        else enterState(ST_MODE);
      }
      break;

    // ---------------------------------------------------------------
    case ST_REWARD:
      if (phase == 0) {
        uint8_t left = inState >= REWARD_LIMIT_MS ? 0 : (REWARD_LIMIT_MS - inState + 999) / 1000;
        lcdFmt(1, PSTR("Admin card  %2us"), left);
        if (kind == TAG_ADMIN) {
          setUserTotal(curUser, userTotal(curUser) - REWARD_COST);
          linkSend("RB");
#if ENABLE_E1_BAG
          linkSend("B1");
#endif
          say(V_APPROVED);
          lcdFmt(0, PSTR("Approved! -%u"), REWARD_COST);
          lcdFmt(1, PSTR("Left %u pts"), userTotal(curUser));
          Serial.println(F("[A] reward approved"));
          phase = 1; phaseT0 = now;
        } else if (inState >= REWARD_LIMIT_MS) {
          lcdFmt(0, PSTR("Not approved"));
          lcdFmt(1, PSTR("Kept %u pts"), userTotal(curUser));
          phase = 1; phaseT0 = now;
        }
      } else if (now - phaseT0 >= 3000) {
        lastInputT = now;
        enterState(ST_MODE);
      }
      break;

    // ---------------------------------------------------------------
    case ST_ADMIN:
      if (phase == 0) {
        if (pressed(BTN_MENU)) menuSel ^= 1;
        lcdFmt(0, PSTR("ADMIN MENU"));
        lcdFmt(1, menuSel ? PSTR(">Exit") : PSTR(">Daily reset"));
        if (pressed(BTN_OK)) {
          if (menuSel == 0) {
            uint8_t n = userCount();
            for (uint8_t i = 0; i < n; i++) setUserToday(i, 0);
            lcdFmt(0, PSTR("Daily reset OK"));
            lcdFmt(1, PSTR("%u users"), n);
            linkSend("RB");
            Serial.print(F("[A] daily reset users=")); Serial.println(n);
            phase = 1; phaseT0 = now;
          } else enterState(ST_STANDBY);
        }
      } else if (now - phaseT0 >= 2000) {
        enterState(ST_STANDBY);
      }
      break;
  }
}

// =====================================================================
// USB 시리얼 명령 (단위 시험·등록용)
// =====================================================================
enum TestMode : uint8_t { T_NONE, T_RFID, T_LOAD, T_HALL, T_PIR, T_BTN, T_LINK };
TestMode testMode = T_NONE;
int8_t   regTarget = 0;           // 1~13 교구, -1 관리자
uint16_t linkTestLeft = 0;
uint32_t testT = 0;

void printHelp() {
  Serial.println(F(
    "--- SORT Board A commands ---\n"
    "HELP | STATE | DUMP | FORMAT\n"
    "REG <1-13>   : register next tag as item n\n"
    "REG ADMIN    : register next tag as admin card\n"
    "TARE | CAL <g> : load cell zero / calibrate with known weight\n"
    "T RFID | T LOAD | T HALL | T PIR | T BTN : live test (X to stop)\n"
    "T AUDIO <n>  : play file n of current language\n"
    "T LINK <cmd> : send one command to board B (e.g. T LINK L1)\n"
    "T LINK1000   : UART stress test (1000 commands)\n"
    "X            : stop test"));
}

void dumpEeprom() {
  Serial.print(F("lang=")); Serial.print(EEPROM.read(EE_LANG));
  Serial.print(F(" usage=")); Serial.println(EEPROM.read(EE_USAGE) | (EEPROM.read(EE_USAGE + 1) << 8));
  Serial.print(F("wrong:"));
  for (uint8_t i = 1; i <= 13; i++) { Serial.print(' '); Serial.print(wrongCount(i)); }
  Serial.println();
  uint8_t u[4];
  eeReadUid(EE_ADMIN_UID, u); Serial.print(F("admin=")); printUid(u); Serial.println();
  for (uint8_t i = 0; i < 13; i++) {
    eeReadUid(EE_ITEM_UIDS + i * 4, u);
    Serial.print(F("item ")); Serial.print(i + 1); Serial.print('='); printUid(u); Serial.println();
  }
  uint8_t n = userCount();
  Serial.print(F("users=")); Serial.println(n);
  for (uint8_t i = 0; i < n; i++) {
    eeReadUid(userAddr(i), u);
    Serial.print(F("  #")); Serial.print(i); Serial.print(' '); printUid(u);
    Serial.print(F(" total=")); Serial.print(userTotal(i));
    Serial.print(F(" today=")); Serial.println(userToday(i));
  }
  float cal; EEPROM.get(EE_CAL, cal);
  Serial.print(F("cal=")); Serial.println(cal);
}

char usbBuf[24]; uint8_t usbLen = 0;
void handleUsbLine(char* s) {
  for (char* p = s; *p; p++) *p = toupper(*p);
  if (!strcmp(s, "HELP")) printHelp();
  else if (!strcmp(s, "STATE")) {
    char n[8]; strcpy_P(n, STATE_NAMES[state]);
    Serial.print(F("state=")); Serial.print(n);
    Serial.print(F(" weight=")); Serial.print(weightG, 1);
    Serial.print(F(" hall=")); Serial.print(labelPresent());
    Serial.print(F(" pir=")); Serial.println(digitalRead(PIN_PIR));
  }
  else if (!strcmp(s, "DUMP")) dumpEeprom();
  else if (!strcmp(s, "FORMAT")) { eeFormat(); lang = 0; }
  else if (!strcmp(s, "REG ADMIN")) { regTarget = -1; Serial.println(F("Tap the admin card...")); }
  else if (!strncmp(s, "REG ", 4)) {
    int n = atoi(s + 4);
    if (n >= 1 && n <= 13) { regTarget = n; Serial.print(F("Tap tag for item ")); Serial.println(n); }
    else Serial.println(F("item must be 1~13"));
  }
  else if (!strcmp(s, "TARE")) { if (hasScale) { scale.tare(10); weightG = 0; } Serial.println(F("tared")); }
  else if (!strncmp(s, "CAL ", 4)) {
    float g = atof(s + 4);
    if (hasScale && g > 0) {
      scale.set_scale(1.0);
      float raw = scale.get_units(15);
      float cal = raw / g;
      scale.set_scale(cal);
      EEPROM.put(EE_CAL, cal);
      Serial.print(F("cal factor=")); Serial.println(cal);
    }
  }
  else if (!strcmp(s, "T RFID")) testMode = T_RFID;
  else if (!strcmp(s, "T LOAD")) testMode = T_LOAD;
  else if (!strcmp(s, "T HALL")) testMode = T_HALL;
  else if (!strcmp(s, "T PIR"))  testMode = T_PIR;
  else if (!strcmp(s, "T BTN"))  testMode = T_BTN;
  else if (!strncmp(s, "T AUDIO ", 8)) say(atoi(s + 8));
  else if (!strcmp(s, "T LINK1000")) {
    linkSent = linkAcked = linkRetried = linkFailed = 0;
    linkTestLeft = 1000; testMode = T_LINK;
    Serial.println(F("UART test start"));
  }
  else if (!strncmp(s, "T LINK ", 7)) linkSend(s + 7);
  else if (!strcmp(s, "X")) { testMode = T_NONE; regTarget = 0; Serial.println(F("test stopped")); enterState(ST_STANDBY); }
  else { Serial.print(F("unknown: ")); Serial.println(s); }
}

void pollUsb() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { usbBuf[usbLen] = 0; usbLen = 0; if (usbBuf[0]) handleUsbLine(usbBuf); }
    else if (usbLen < sizeof(usbBuf) - 1) usbBuf[usbLen++] = c;
  }
}

// 시험 모드 동작. 상태 머신을 멈추면 true
bool runTests(bool tagged) {
  if (regTarget != 0) {
    lcdFmt(0, PSTR("REGISTER TAG"));
    lcdFmt(1, regTarget < 0 ? PSTR("-> ADMIN") : PSTR("-> item %d"), regTarget);
    if (tagged) {
      if (regTarget < 0) eeWriteUid(EE_ADMIN_UID, tagUid);
      else {
        // 같은 UID가 다른 교구에 있으면 지움
        uint8_t u[4];
        for (uint8_t i = 0; i < 13; i++) {
          eeReadUid(EE_ITEM_UIDS + i * 4, u);
          if (uidEq(u, tagUid)) for (uint8_t k = 0; k < 4; k++) EEPROM.update(EE_ITEM_UIDS + i * 4 + k, 0xFF);
        }
        eeWriteUid(EE_ITEM_UIDS + (regTarget - 1) * 4, tagUid);
      }
      Serial.print(F("registered ")); printUid(tagUid); Serial.println();
      regTarget = 0;
      enterState(ST_STANDBY);
    }
    return true;
  }
  if (testMode == T_NONE) return false;
  bool tick = millis() - testT >= 300;
  if (tick) testT = millis();
  switch (testMode) {
    case T_RFID:
      if (tagged) {
        Serial.print(F("UID ")); printUid(tagUid);
        TagKind k = classifyTag();
        Serial.println(k == TAG_ADMIN ? F(" admin") : k == TAG_ITEM ? F(" item") : F(" other"));
        lastUidT = 0;                     // 같은 태그도 연속 측정
      }
      lcdFmt(0, PSTR("TEST RFID"));
      break;
    case T_LOAD:
      if (tick) { Serial.print(F("weight g=")); Serial.println(weightG, 1); }
      lcdFmt(0, PSTR("TEST LOAD"));
      { char w[10]; dtostrf(weightG, 7, 1, w); lcdFmt(1, PSTR("%s g"), w); }
      break;
    case T_HALL:
      if (tick) { Serial.print(F("hall label=")); Serial.println(labelPresent()); }
      lcdFmt(0, PSTR("TEST HALL"));
      lcdFmt(1, labelPresent() ? PSTR("LABEL (magnet)") : PSTR("no label"));
      break;
    case T_PIR:
      if (tick) { Serial.print(F("pir=")); Serial.println(digitalRead(PIN_PIR)); }
      lcdFmt(0, PSTR("TEST PIR"));
      lcdFmt(1, digitalRead(PIN_PIR) ? PSTR("DETECTED") : PSTR("-"));
      break;
    case T_BTN:
      for (uint8_t i = 0; i < 10; i++) if (pressed(i)) {
        Serial.print(F("button ")); Serial.print(i); Serial.print(F(" pin ")); Serial.println(PIN_BTN[i]);
        lcdFmt(1, PSTR("btn %u pin %u"), i, PIN_BTN[i]);
      }
      lcdFmt(0, PSTR("TEST BUTTON"));
      break;
    case T_LINK:
      if (linkTestLeft > 0 && lqCount == 0) {
        char c[6];
        if (random(2)) snprintf_P(c, sizeof(c), PSTR("S%03u"), (unsigned)random(1000));
        else snprintf_P(c, sizeof(c), PSTR("H%u"), (unsigned)random(1, 5));
        linkSend(c);
        linkTestLeft--;
      }
      lcdFmt(0, PSTR("UART %u left"), linkTestLeft);
      lcdFmt(1, PSTR("ok%lu fail%lu"), linkAcked, linkFailed);
      if (linkTestLeft == 0 && lqCount == 0) {
        Serial.print(F("UART test done: acked=")); Serial.print(linkAcked);
        Serial.print(F(" retried=")); Serial.print(linkRetried);
        Serial.print(F(" failed=")); Serial.println(linkFailed);
        Serial.println(linkFailed == 0 ? F("PASS (0 lost)") : F("FAIL"));
        testMode = T_NONE;
        linkSend("IDLE");
      }
      break;
    default: break;
  }
  return true;
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);                 // 보드 B
  Serial2.begin(9600);                 // DFPlayer

  for (uint8_t i = 0; i < 10; i++) {
    pinMode(PIN_BTN[i], INPUT_PULLUP);
    btnStable[i] = btnLast[i] = HIGH;
  }
  pinMode(PIN_HALL, INPUT_PULLUP);
  pinMode(PIN_PIR, INPUT);

  lcd.begin(16, 2);
  lcd.clear();
  memset(lcdShown, 0, sizeof(lcdShown));
  lcd.print(F("SORT booting..."));

  if (EEPROM.read(EE_MAGIC) != 'S' || EEPROM.read(EE_MAGIC + 1) != 1) eeFormat();
  lang = EEPROM.read(EE_LANG); if (lang > 3) lang = 0;

  // 난수 시드 : 미연결 A15 여러 번 섞기
  uint32_t seed = 0;
  for (uint8_t i = 0; i < 32; i++) seed = (seed << 1) ^ analogRead(PIN_SEED) ^ micros();
  randomSeed(seed);

  // RFID
  SPI.begin();
  rfid.PCD_Init();
  byte v = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  hasRfid = (v != 0x00 && v != 0xFF);
  Serial.print(F("[A] RC522 ")); Serial.println(hasRfid ? F("ok") : F("NOT FOUND (check 3.3V / SPI)"));

  // 로드셀
  scale.begin(PIN_HX_DT, PIN_HX_SCK);
  hasScale = scale.wait_ready_timeout(1000);
  if (hasScale) {
    float cal; EEPROM.get(EE_CAL, cal);
    if (isnan(cal) || cal == 0) cal = DEFAULT_CAL;
    scale.set_scale(cal);
    scale.tare(10);
  }
  Serial.print(F("[A] HX711 ")); Serial.println(hasScale ? F("ok") : F("NOT FOUND"));

  // DFPlayer (실제 구매: 호환 모듈 KE0092)
  // 호환 모듈은 ACK 응답을 보내지 않는 경우가 있어, 실패하면 ACK 없이 한 번 더 시작한다.
  // ACK 없이 시작하면 연결 여부를 확인할 수 없으므로, 소리가 안 나면 배선과 SD 카드를 먼저 확인한다.
  bool dfNoAck = false;
  hasAudio = dfp.begin(Serial2, true, true);
  if (!hasAudio) {
    delay(500);
    hasAudio = dfp.begin(Serial2, false, true);
    dfNoAck = hasAudio;
  }
  if (hasAudio) dfp.volume(DF_VOLUME);
  Serial.print(F("[A] DFPlayer ")); Serial.println(hasAudio ? (dfNoAck ? F("ok (no-ACK mode)") : F("ok")) : F("NOT FOUND (check SD / wiring)"));

  // 관리자 카드 등록 : 전원을 켤 때 MENU + OK 동시에 누름
  if (digitalRead(PIN_BTN[BTN_MENU]) == LOW && digitalRead(PIN_BTN[BTN_OK]) == LOW) {
    regTarget = -1;
    Serial.println(F("[A] admin register mode: tap admin card"));
  }

  printHelp();
  lastInputT = millis();
  enterState(ST_STANDBY);
}

void loop() {
  pollUsb();
  pollButtons();
  scaleUpdate();
  bool tagged = readTag();
  linkUpdate();
  audioUpdate();

  if (!runTests(tagged)) runStateMachine(tagged);
  lcdRefresh();
}
