// 하드웨어 핀, 타이밍, 기본 임계값 (docs/PRD.md §4.2, §5, §7)
// 실제 포트 번호는 Grove Shield 실크 인쇄 기준으로 확정한 뒤 여기만 고친다.
#pragma once

#include <Arduino.h>

// ───────────── 핀 할당 (PRD §4.2) ─────────────
constexpr uint8_t PIN_VIBE   = D0;  // Grove 진동 모터 (PWM)
constexpr uint8_t PIN_BUZZER = D1;  // Grove 부저 (tone)
constexpr uint8_t PIN_BUTTON = D2;  // 택트 스위치: 내부 풀업, 반대쪽 GND (눌림 = LOW)

// XIAO nRF52840 배터리/충전 관련 내부 핀 (Seeed variant.h 기준, 없으면 nRF 핀 번호로 대체)
#ifdef VBAT_ENABLE
constexpr uint8_t PIN_VBAT_EN = VBAT_ENABLE;    // LOW일 때 VBAT 분압 회로 연결
#else
constexpr uint8_t PIN_VBAT_EN = 14;             // P0.14
#endif
#ifdef PIN_VBAT
constexpr uint8_t PIN_VBAT_ADC = PIN_VBAT;      // P0.31 (AIN7)
#else
constexpr uint8_t PIN_VBAT_ADC = 32;
#endif
#ifdef PIN_CHARGING_CURRENT
constexpr uint8_t PIN_CHG_CURRENT = PIN_CHARGING_CURRENT;  // P0.13: LOW=100mA, HIGH=50mA
#else
constexpr uint8_t PIN_CHG_CURRENT = 22;
#endif
#ifdef PIN_CHG
constexpr uint8_t PIN_CHG_STATUS = PIN_CHG;     // P0.17: 충전 중 LOW (BQ25101 CHG)
#else
constexpr uint8_t PIN_CHG_STATUS = 23;
#endif

// VBAT 분압비: 1MΩ / 510kΩ → Vpin = Vbat × 510/1510
constexpr float VBAT_DIVIDER = 1510.0f / 510.0f;

// ───────────── I2C / PaHub (PRD §4.1) ─────────────
constexpr uint8_t PAHUB_ADDR      = 0x70;
constexpr uint8_t PAHUB_CH_FRONT  = 0;   // U172 VL53L1X
constexpr uint8_t PAHUB_CH_FLOOR  = 1;   // U010 VL53L0X
constexpr uint32_t I2C_CLOCK_HZ   = 400000;

// ───────────── IMU (XIAO Sense 내장 LSM6DS3TR-C) ─────────────
constexpr uint8_t IMU_ADDR = 0x6A;
// 박스 안에서 IMU가 샤프트(지팡이 축) 방향으로 놓인 축. 조립 후 실측해 바꾼다.
// 0=X, 1=Y, 2=Z / 부호 +1: 그 축의 + 방향이 손잡이(위)를 향함
constexpr uint8_t IMU_SHAFT_AXIS = 0;
constexpr int8_t  IMU_SHAFT_SIGN = +1;

// 보행 자세 판정 (FR-1.4): 샤프트가 지면과 이루는 각도
constexpr float WALK_ANGLE_MIN_DEG = 25.0f;   // 이보다 낮으면 수평으로 든 상태
constexpr float WALK_ANGLE_MAX_DEG = 78.0f;   // 이보다 높으면 세워 둔 상태
constexpr uint32_t POSTURE_CONFIRM_MS = 400;  // 자세가 이 시간 동안 유지돼야 판정 변경

// 움직임 판정 (FR-5.4)
constexpr float MOTION_GYRO_DPS     = 15.0f;  // 자이로 크기가 이 이상이면 움직임
constexpr float MOTION_ACCEL_DELTA_G = 0.08f; // |a|-1g 변화가 이 이상이면 움직임

// ───────────── 메인 루프 / 타이밍 (PRD §7.3) ─────────────
constexpr uint32_t LOOP_PERIOD_MS        = 50;   // 20Hz
constexpr uint32_t TOF_PERIOD_MS         = 50;   // 센서 연속 측정 주기
constexpr uint32_t VL53L1X_BUDGET_US     = 33000;
constexpr uint32_t VL53L0X_BUDGET_US     = 33000;
// 새 측정값이 이 시간 동안 없으면 센서가 멈춘 것으로 본다 (커넥터 순간 단선 후 리셋 등)
constexpr uint32_t SENSOR_STALL_MS       = 4 * 50;
constexpr uint32_t BUTTON_DEBOUNCE_MS    = 30;
constexpr uint32_t DOUBLE_CLICK_GAP_MS   = 400;
constexpr uint32_t HOLD_POWER_MS         = 2000;
constexpr uint32_t HOLD_RECAL_MS         = 5000;
constexpr uint32_t NO_MOTION_SLEEP_MS    = 10UL * 60UL * 1000UL;   // 10분
constexpr uint32_t LOW_POWER_POLL_MS     = 200;
constexpr uint8_t  SENSOR_FAIL_LIMIT     = 10;   // 연속 실패 시 센서 오프라인 처리 (0.5초)

// ───────────── 바닥 센서 기하 (기준선 초기값 계산용) ─────────────
// A안(기본): 샤프트 하단 클램프. 팁에서 센서까지 샤프트 길이(mm)
constexpr float FLOOR_SENSOR_FROM_TIP_MM = 250.0f;
constexpr float CANE_HOLD_ANGLE_DEG      = 55.0f;   // 일반적인 파지 각도 (지면 기준)
constexpr float FLOOR_BEAM_ANGLE_DEG     = 45.0f;   // 바닥 센서 빔이 지면과 이루는 각도
// B안(박스 일체형)을 쓰면 아래 정의를 켠다. 센서 높이 = 지팡이 길이 - 손잡이~박스 거리
// #define FLOOR_SENSOR_IN_BOX
constexpr float BOX_FROM_GRIP_MM = 120.0f;

// 바닥 기준선 학습 (FR-2.2)
constexpr float    BASELINE_ALPHA       = 0.05f;   // 이동 평균 가중치 (20Hz에서 약 1초)
constexpr float    BASELINE_SLOW_ALPHA  = 0.005f;  // 경사로 등 지속 편차를 천천히 흡수
constexpr uint16_t BASELINE_WARMUP_N    = 20;      // 학습 전 감지 보류 샘플 수 (1초)
constexpr uint32_t DROP_REFRACTORY_MS   = 1500;    // 낙차 알림 후 재알림 금지 시간
constexpr uint32_t STEP_REFRACTORY_MS   = 1500;

// ───────────── 배터리 (FR-5) ─────────────
constexpr uint8_t  BATT_WARN_PCT        = 20;
constexpr uint8_t  BATT_CRIT_PCT        = 10;
constexpr uint8_t  BATT_SHUTDOWN_PCT    = 5;
constexpr uint32_t BATT_CRIT_REPEAT_MS  = 5UL * 60UL * 1000UL;
constexpr uint32_t BATT_SAMPLE_MS       = 1000;

// ───────────── 기타 ─────────────
constexpr uint32_t SENSOR_RETRY_MS    = 5000;   // 끊긴 센서 재연결 시도 주기 (FR-6.2)
constexpr uint32_t PRACTICE_DEMO_MS   = 2500;   // 연습 모드에서 연속 패턴을 들려주는 시간
constexpr uint32_t PRACTICE_TIMEOUT_MS = 60000; // 연습 모드에서 입력이 없으면 자동 종료
constexpr uint32_t WDT_TIMEOUT_MS     = 2000;   // 워치독: 루프가 이 시간 동안 멈추면 리셋
