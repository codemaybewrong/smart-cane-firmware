# 시각장애인용 스마트 보조 지팡이 — 메인보드 펌웨어

Seeed **XIAO nRF52840 Sense** 펌웨어다. 전방·바닥 ToF 센서로 장애물과 낙차를 감지해 진동과 부저로 알린다.
요구사항은 [`docs/PRD.md`](docs/PRD.md)에 있고, 이 문서는 **Arduino IDE로 빌드·업로드하는 방법**을 설명한다.

---

## 1. 준비물

| 항목 | 내용 |
|---|---|
| Arduino IDE | 2.x 권장 (1.8.x도 가능) |
| 보드 | XIAO nRF52840 **Sense** (IMU 내장 모델) |
| 케이블 | 데이터 전송이 되는 USB-C 케이블 (충전 전용 케이블은 포트가 안 잡힘) |
| 배선 | PRD §3.1 구성도 참고: Grove Shield + PaHub + U172(전방) + U010(바닥) + 진동 모터 + 부저 + 택트 스위치 |

---

## 2. 보드 패키지 설치

1. **파일 → 기본 설정(Preferences)** 을 연다.
2. **추가 보드 관리자 URL** 에 아래 주소를 넣는다.
   ```
   https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
   ```
3. **도구 → 보드 → 보드 매니저** 에서 `seeed nrf52` 를 검색한다.
4. **`Seeed nRF52 Boards`** 를 설치한다. 개발에 사용한 버전은 1.1.x이다.

> ⚠️ **`Seeed nRF52 mbed-enabled Boards` 가 아니다.** 이 펌웨어는 mbed가 아닌 Adafruit 기반 코어의 기능을 쓴다.
> 해당 기능은 `InternalFileSystem`(설정 저장), `systemOff()`(딥슬립), `analogSampleTime()` 이다. mbed 코어에서는 컴파일되지 않는다.

5. **도구 → 보드** 에서 **`Seeed nRF52 Boards → Seeed XIAO nRF52840 Sense`** 를 선택한다.

---

## 3. 라이브러리 설치

**도구 → 라이브러리 관리** 에서 아래 세 개를 검색해 설치한다.

| 라이브러리 (검색어) | 제작자 | 사용 버전 | 용도 |
|---|---|---|---|
| `VL53L1X` | **Pololu** | 1.3.1 | 전방 센서 U172 (VL53L1X) |
| `VL53L0X` | **Pololu** | 1.3.1 | 바닥 센서 U010 (VL53L0X) |
| `Seeed Arduino LSM6DS3` | **Seeed Studio** | 2.0.8 | 내장 IMU (LSM6DS3TR-C) |

> 이름이 비슷한 라이브러리가 많다. 예를 들어 VL53L1X는 SparkFun, STM32duino, Adafruit 버전도 있다.
> **반드시 제작자를 확인해** 위 표의 것을 설치한다. 다른 라이브러리는 API가 달라 컴파일 오류가 난다.

`Wire`, `Adafruit_LittleFS`, `InternalFileSystem` 은 보드 패키지에 포함되어 있으므로 따로 설치하지 않는다.

---

## 4. 스케치 열기

Arduino IDE는 **폴더 이름과 같은 `.ino` 파일**이 있어야 스케치로 연다. 이 프로젝트에서는 `src` 폴더가 스케치 폴더이다.

1. **파일 → 열기** 에서 `src/src.ino` 를 연다.
2. 탭에 `src.ino`, `main.cpp`, `config.h` 등 모든 소스가 함께 열리는지 확인한다.

```
src/
├── src.ino            ← Arduino IDE 진입 파일 (주석만 있음, 수정 불필요)
├── main.cpp           ← setup()/loop(), 상태 머신
├── config.h           ← ★ 핀 번호·임계값 설정 (아래 6장)
├── settings.h/.cpp    ← 설정값 플래시 저장
├── range_sensors.*    ← PaHub + ToF 센서 2개
├── detection.*        ← 전방·바닥 감지 알고리즘
├── imu_monitor.*      ← 보행 자세·움직임 판정
├── feedback.*         ← 진동·부저 패턴
├── button.*           ← 버튼 조작 판정
├── battery.*          ← 배터리 잔량·충전
└── serial_cli.*       ← USB 시리얼 설정 콘솔
```

> ⚠️ **경로에 한글이 있으면 빌드가 실패할 수 있다.**
> 컴파일 중 `No such file or directory` 같은 이상한 오류가 나면 `src` 폴더를 통째로 영문 경로에 복사해서 연다(예: `C:\cane\src\src.ino`).

---

## 5. 컴파일과 업로드

1. 보드를 USB-C로 PC에 연결한다.
2. **도구 → 포트** 에서 XIAO의 COM 포트를 선택한다.
3. **확인(✓)** 으로 컴파일한 뒤 **업로드(→)** 를 누른다.
   - IDE가 자동으로 보드를 부트로더 모드로 바꾸고 업로드한다.

### 업로드가 안 될 때

| 증상 | 해결 |
|---|---|
| 포트가 안 보임 | ① 데이터 케이블인지 확인한다. ② 펌웨어가 **딥슬립(전원 꺼짐) 상태**이면 USB 포트가 생기지 않는다. 버튼을 2초 눌러 켜거나 아래 더블탭 방법을 쓴다. |
| 업로드 중 실패·멈춤 | 보드의 **RESET 버튼을 빠르게 두 번** 누른다. LED가 천천히 깜빡이면 부트로더 모드이고, `XIAO-SENSE` 같은 USB 드라이브가 나타난다. 이 상태에서 포트를 다시 선택해 업로드한다. |
| 업로드 직후 계속 리셋됨 | 펌웨어의 워치독(2초)과 부트로더가 충돌하는 경우다. RESET 더블탭으로 부트로더에 들어가 업로드한다. |

> 💡 전원이 꺼진 상태에서 USB를 꽂으면 펌웨어는 **충전 시작음만 내고 다시 잠든다**(PRD FR-5.1). 개발 중에는 이 점에 주의한다.

### 동작 확인 (시리얼 모니터)

**도구 → 시리얼 모니터** 를 열고 속도를 **115200 baud**, 줄 끝을 **새 줄(LF)** 로 맞춘다.

부팅하면 아래와 같은 자가진단 결과가 출력된다(1 = 검출됨).
```
[boot] front=1 floor=1 imu=1 pahub=1 bat=4.05V/88%
```

| 명령 | 설명 |
|---|---|
| `help` | 명령 목록 |
| `show` | 현재 설정값 + 센서 상태 |
| `log on` / `log off` | 50ms마다 센서값·상태 출력 (튜닝용) |
| `set <키> <값>` | 설정 변경. 예: `set front_danger 700`, `set mode 2` |
| `save` | 변경한 설정을 플래시에 저장 (안 하면 재부팅 시 원래대로) |
| `defaults` | 기본값으로 되돌림 |
| `practice` | 연습 모드 다시 시작 |

> 처음 켜면 **연습 모드**로 시작한다. 버튼을 1회 누를 때마다 인지 → 주의 → 위험 → 낙차 패턴을 하나씩 들려준다.
> 더블 클릭하거나 60초 동안 입력이 없으면 끝나고 감지를 시작한다.

---

## 6. 핀 번호 지정하기

모든 핀 설정은 **`src/config.h` 한 파일**에 모여 있다. 배선을 바꾸면 이 파일만 고친다.

```cpp
// ───────────── 핀 할당 (PRD §4.2) ─────────────
constexpr uint8_t PIN_VIBE   = D0;  // Grove 진동 모터 (PWM)
constexpr uint8_t PIN_BUZZER = D1;  // Grove 부저 (tone)
constexpr uint8_t PIN_BUTTON = D2;  // 택트 스위치: 내부 풀업, 반대쪽 GND (눌림 = LOW)
```

### 6.1 Grove 포트와 핀 번호 대응 찾기

Grove 케이블의 4가닥 중 **노란선(SIG)** 이 실제로 쓰는 신호선이다.

1. Grove Shield 기판의 **실크 인쇄**(포트 옆 글자, 예: `A0/D0`)를 확인한다. 그 포트의 노란선이 어느 `Dx` 핀에 연결되는지 읽는다.
2. 실크 인쇄를 읽을 수 없으면 Shield 회로도를 보거나, 멀티미터 통전 모드로 Grove 노란선 핀과 XIAO 핀(D0~D10)을 대 본다.
3. 확인한 번호를 `config.h`의 `D0`, `D1`, `D2` 자리에 적는다.

예: 진동 모터를 `A3/D3` 포트에 꽂았다면 아래처럼 고친다.
```cpp
constexpr uint8_t PIN_VIBE = D3;
```

### 6.2 쓰면 안 되는 핀

| 핀 | 이유 |
|---|---|
| **D4, D5** | I2C (SDA, SCL). PaHub와 ToF 센서가 사용 |
| D6, D7 | UART (TX, RX). 비워 두기를 권장 |
| 내부 핀 (D11 이상) | LED, IMU, 배터리 측정, 충전 제어용. **절대 변경 금지** |

진동·부저·버튼에는 **D0~D3, D8~D10** 중 비어 있는 핀을 쓴다.
nRF52840은 모든 디지털 핀에서 PWM이 되므로 진동 모터(`analogWrite`)와 부저(`tone`)는 어느 핀에 연결해도 된다.

### 6.3 택트 스위치 배선

4핀 택트 스위치는 **대각선에 있는 핀 2개**만 쓴다. 대각선 두 핀은 눌렀을 때만 연결된다.

```
 Grove↔점퍼 변환 케이블
   노란선(SIG) ──── 스위치 핀 ①
   검은선(GND) ──── 스위치 핀 ③ (①의 대각선)
   빨간선·흰선 ──── 연결 안 함
```
풀업 저항은 필요 없다. 펌웨어가 내부 풀업(`INPUT_PULLUP`)을 켜므로 누르면 LOW가 된다.

> 버튼 핀은 **딥슬립에서 깨우는 핀**으로도 쓰인다(`systemOff(PIN_BUTTON, LOW)`). 따라서 반드시 GND로 눌리게 배선한다.

### 6.4 I2C / PaHub 채널

```cpp
constexpr uint8_t PAHUB_ADDR      = 0x70;  // PaHub v2.1 기본 주소
constexpr uint8_t PAHUB_CH_FRONT  = 0;     // U172 전방 센서를 꽂은 PaHub 채널
constexpr uint8_t PAHUB_CH_FLOOR  = 1;     // U010 바닥 센서를 꽂은 PaHub 채널
```
PaHub는 Shield의 **I2C 포트**에 연결한다. 센서를 다른 PaHub 채널에 꽂았다면 채널 번호(0~5)만 바꾼다.
두 ToF 센서는 둘 다 주소가 0x29이므로 **반드시 서로 다른 채널**에 꽂아야 한다(PRD §4.1).

### 6.5 조립 후 맞춰야 하는 값

| 설정 | 설명 |
|---|---|
| `IMU_SHAFT_AXIS`, `IMU_SHAFT_SIGN` | 박스 안에서 IMU의 어느 축이 지팡이 손잡이(위) 방향을 향하는지 (0=X, 1=Y, 2=Z / +1 또는 -1). 시리얼 `log on` 상태에서 지팡이를 세웠을 때 `ang=` 값이 약 +90이 되도록 맞춘다. |
| `WALK_ANGLE_MIN_DEG`, `WALK_ANGLE_MAX_DEG` | 보행 자세로 볼 각도 범위 (기본 25~78°) |
| `FLOOR_SENSOR_FROM_TIP_MM`, `FLOOR_BEAM_ANGLE_DEG` | 바닥 센서 위치와 빔 각도. 기준선 초기값 계산에 쓴다. |
| `FLOOR_SENSOR_IN_BOX` | 바닥 센서를 박스에 넣는 방식(PRD §4.3 B안)이면 주석을 해제한다. |

거리 임계값(전방 2.0/1.2/0.6m, 낙차 15cm, 단차 10cm), 알림 모드, 진동 세기는 코드를 고치지 않고 **시리얼 콘솔 `set` + `save`** 로 바꿀 수 있다.

---

## 7. 버튼 조작 요약 (PRD FR-4)

| 조작 | 기능 |
|---|---|
| 2초 누름 (꺼진 상태) | 전원 켜기: 상승음 + 긴 진동 |
| 2~5초 누르고 뗌 | 전원 끄기: 하강음 + 짧은 진동 2회. 2초 지점에서 짧은 진동으로 알려 줌 |
| 5초 이상 누르고 뗌 | 바닥 기준선 재보정: 긴 진동 2회. 5초 지점에서 짧은 진동으로 알려 줌 |
| 짧게 1회 | 알림 모드 전환. 진동+부저 → 진동만 → 부저만 순서이며, 모드 번호만큼 진동 |
| 더블 클릭 | 배터리 잔량 안내. 25% 단위로 진동 1~4회 |

---

## 8. (선택) PlatformIO 사용

VS Code + PlatformIO를 쓰면 보드 패키지와 라이브러리가 `platformio.ini` 설정대로 자동 설치된다.

```bash
pio run -e xiao_ble_sense              # 빌드
pio run -e xiao_ble_sense -t upload    # 업로드
pio device monitor -b 115200           # 시리얼 모니터
pio test -e native_test                # PC에서 감지 로직 단위 테스트
```
