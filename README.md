# SORT — Smart On-site Recycling Tutor

외국인을 위한 2단계 분리배출 학습 장치 (부산대학교 어드벤처디자인 2팀, Arduino Mega 2560 ×2)

## 폴더 구성

| 폴더 | 내용 |
|---|---|
| `BoardA/SORT_BoardA/` | 보드 A (판정·입력) 아두이노 스케치 |
| `BoardB/SORT_BoardB/` | 보드 B (구동·표시) 아두이노 스케치 |
| `sim/SORT_Simulator.html` | 회로도 + 동작 시뮬레이터 + 코드 + 시험표 (브라우저로 열기) |
| `docs/` | 실행계획서, 점검보고서, 발표자료 등 팀 문서 |
| `plan/` | 구현 계획 |

## 업로드 방법

1. Arduino IDE → 도구 → 보드: **Arduino Mega or Mega 2560**
2. 라이브러리 관리에서 설치: `MFRC522`, `HX711`(Bogdan Necula), `DFRobotDFPlayerMini`
3. 보드 A에 `BoardA/SORT_BoardA/SORT_BoardA.ino`, 보드 B에 `BoardB/SORT_BoardB/SORT_BoardB.ino` 업로드
4. 보드 A 시리얼 모니터(115200bps, LF)에서 `HELP` → 교구 태그 등록(`REG 1`~`REG 13`), 관리자 카드 등록, 로드셀 보정

## 시뮬레이터 수정

`sim/template.html`을 고친 뒤 `python sim/build.py`를 실행하면 최신 `.ino`가 들어간 `SORT_Simulator.html`이 다시 만들어진다.

## 문서

- [최종 실행계획서](docs/SORT_최종_실행계획서.md)
- [초기 구현 계획](plan/SORT_초기_계획.md)

> 코드와 시뮬레이터는 Claude(AI)의 도움을 받아 작성했다.
