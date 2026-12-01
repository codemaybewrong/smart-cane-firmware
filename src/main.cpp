// 시각장애인용 스마트 보조 지팡이 — 메인 펌웨어
// 보드: Seeed XIAO nRF52840 Sense / 코어: Seeed nRF52 Boards (Adafruit 기반)
// 요구사항: docs/PRD.md §7 (상태 머신 §7.2, 50ms 메인 루프 §7.3, 설정 저장 §7.4)
//
//  [OFF/딥슬립] ─ 2초 누름 ─► [부팅·자가진단] ─ 센서 미검출 ─► 축소 동작(전방만)
//                                   │ 정상
//                                   ▼
//                 ┌────────────► [대기] ◄──── 보행 자세 아님 ────┐
//                 │                 │ 보행 자세(IMU)              │
//                 │                 ▼                             │
//                 │            [감지 중] ── 장애물/낙차 ──► [알림] ┘
//                 │                 │ 10분 동안 움직임 없음
//                 │                 ▼
//                 └─ 움직임 ── [저전력]

#include <Arduino.h>

#include "battery.h"
#include "button.h"
#include "config.h"
#include "detection.h"
#include "feedback.h"
#include "imu_monitor.h"
#include "range_sensors.h"
#include "serial_cli.h"
#include "settings.h"

namespace {

enum class State : uint8_t { Boot, Idle, Sensing, Alert, LowPower, Practice };

const char* stateName(State s) {
  switch (s) {
    case State::Boot:     return "BOOT";
    case State::Idle:     return "IDLE";
    case State::Sensing:  return "SENSING";
    case State::Alert:    return "ALERT";
    case State::LowPower: return "LOW_POWER";
    case State::Practice: return "PRACTICE";
  }
  return "?";
}

Settings cfg;
State state = State::Boot;
FrontDetector frontDet;
FloorDetector floorDet;

uint32_t lastTickMs = 0;
uint32_t lastFloorRetryMs = 0;
bool floorWasOnline = false;
bool frontWasOnline = false;
uint32_t lastFrontRetryMs = 0;
bool shutdownPending = false;

// 최근 측정값 (로그·상태 출력용)
RangeReading lastFront, lastFloor;

// 연습 모드
uint8_t practiceIdx = 0;
uint32_t practiceDemoUntil = 0;
uint32_t practiceLastInputMs = 0;

// ───────────── 시스템 알림 대기열 ─────────────
// 부팅 직후 알림이 겹치거나, 더 높은 알림 때문에 시스템 알림(우선순위 6)이 막혔을 때 나중에 재생한다
struct Notice { const Step* steps; uint8_t count; };
Notice notices[4];
uint8_t noticeCount = 0;

template <size_t N>
void queueNotice(const Step (&steps)[N]) {
  if (noticeCount < sizeof(notices) / sizeof(notices[0])) {
    notices[noticeCount++] = {steps, static_cast<uint8_t>(N)};
  }
}

void serviceNotices() {
  if (noticeCount == 0 || feedback::busy()) return;
  if (feedback::play(notices[0].steps, notices[0].count, AlertKind::System, PF_FORCE_VIBE)) {
    for (uint8_t i = 1; i < noticeCount; ++i) notices[i - 1] = notices[i];
    --noticeCount;
  }
}

// ───────────── 워치독 ─────────────
// I2C 버스가 붙잡히는 등으로 루프가 멈추면 리셋한다 (알림이 멈추거나 진동 모터가 계속 도는 상황 방지).
// 워치독 리셋은 콜드 부팅 경로를 타서 바로 다시 켜진다. Adafruit 부트로더는 WDT가 켜져 있으면 갱신해 준다.
void watchdogStart() {
  NRF_WDT->CONFIG = (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos) | (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos);
  NRF_WDT->CRV = (WDT_TIMEOUT_MS * 32768UL) / 1000UL;
  NRF_WDT->RREN = WDT_RREN_RR0_Msk;
  NRF_WDT->TASKS_START = 1;
}

void watchdogFeed() {
  if (NRF_WDT->RUNSTATUS) NRF_WDT->RR[0] = WDT_RR_RR_Reload;
}

// ───────────── 전원 ─────────────
// 피드백 패턴이 끝날 때까지 기다린다 (전원 끄기처럼 바로 다음이 없는 경우에만 사용)
void drainFeedback(uint32_t maxMs) {
  const uint32_t start = millis();
  while (feedback::busy() && millis() - start < maxMs) {
    feedback::update(millis());
    watchdogFeed();
    delay(5);
  }
  feedback::stopAll();
}

[[noreturn]] void enterSystemOff() {
  ranging::stop();
  pahub::disableAll();
  imu::powerOff();
  feedback::stopAll();
  Serial.flush();
  delay(20);
  // 버튼(LOW)으로만 깨어난다. 깨어나면 리셋되어 setup()부터 다시 시작한다
  systemOff(PIN_BUTTON, LOW);
  while (true) {}
}

void powerOff() {
  Serial.println("[power] off");
  feedback::play(feedback::patterns::POWER_OFF, AlertKind::System, PF_FORCE_VIBE | PF_USER_ACK);
  drainFeedback(1000);
  // 버튼이 아직 눌려 있으면 떼고 나서 잠든다 (바로 다시 깨어나는 것 방지)
  while (digitalRead(PIN_BUTTON) == LOW) {
    watchdogFeed();
    delay(10);
  }
  enterSystemOff();
}

// 딥슬립에서 버튼으로 깨어났을 때: 2초 동안 계속 누르고 있어야 켠다 (FR-4)
void confirmPowerOnHold() {
  const uint32_t reason = readResetReason();
  if (reason & POWER_RESETREAS_VBUS_Msk) {
    // 꺼진 상태에서 USB를 꽂아 깨어남: 충전 시작음만 내고 다시 잠든다 (FR-5.1)
    feedback::play(feedback::patterns::CHARGE_START, AlertKind::System, PF_USER_ACK);
    drainFeedback(500);
    enterSystemOff();
  }
  if ((reason & POWER_RESETREAS_OFF_Msk) == 0) return;   // 콜드 부팅·리셋·워치독은 바로 켬
  const uint32_t start = millis();
  while (millis() - start < HOLD_POWER_MS) {
    if (digitalRead(PIN_BUTTON) == HIGH) {
      delay(BUTTON_DEBOUNCE_MS);
      if (digitalRead(PIN_BUTTON) == HIGH) enterSystemOff();   // 짧게 눌림 → 다시 잠듦
    }
    delay(10);
  }
}

// ───────────── 상태 전환 ─────────────
void setState(State s) {
  if (s == state) return;
  if (cli::logEnabled()) Serial.printf("[state] %s -> %s\n", stateName(state), stateName(s));
  state = s;
}

void resetDetectors() {
  frontDet.reset();
  floorDet.reset(settings::floorBaselineInitMm(cfg));
}

void enterLowPower() {
  feedback::setContinuous(AlertKind::None);
  ranging::stop();
  imu::setLowPower(true);
  setState(State::LowPower);
}

void exitLowPower() {
  imu::setLowPower(false);
  ranging::start();
  frontDet.reset();
  setState(State::Idle);
}

void startPractice() {
  feedback::setContinuous(AlertKind::None);
  practiceIdx = 0;
  practiceDemoUntil = 0;
  practiceLastInputMs = millis();
  setState(State::Practice);
  Serial.println("[practice] 버튼 1회: 다음 패턴 / 더블 클릭: 연습 종료");
}

void finishPractice() {
  feedback::setContinuous(AlertKind::None);
  cfg.practiceDone = true;
  settings::save(cfg);
  feedback::play(feedback::patterns::POWER_ON, AlertKind::System, PF_FORCE_VIBE | PF_USER_ACK);
  ranging::start();   // 연습 중에는 읽지 않았으므로 정지 판정 시각을 새로 시작
  frontDet.reset();
  setState(State::Idle);
}

// 연습 모드: 누를 때마다 인지 → 주의 → 위험 → 낙차 순으로 하나씩 들려준다 (PRD §8)
void practiceNext(uint32_t now) {
  static const AlertKind DEMO[] = {AlertKind::FrontAware, AlertKind::FrontCaution,
                                   AlertKind::FrontDanger, AlertKind::Drop};
  const AlertKind k = DEMO[practiceIdx];
  practiceIdx = (practiceIdx + 1) % 4;
  feedback::setContinuous(AlertKind::None);
  if (k == AlertKind::Drop) {
    feedback::play(feedback::patterns::DROP, AlertKind::Drop, PF_FORCE_VIBE);
  } else {
    feedback::setContinuous(k);
    practiceDemoUntil = now + PRACTICE_DEMO_MS;
  }
}

// ───────────── 버튼 (FR-4) ─────────────
void handleButton(ButtonEvent ev, uint32_t now) {
  if (ev == ButtonEvent::None) return;
  practiceLastInputMs = now;
  if (state == State::LowPower) {
    exitLowPower();
    // 깨우려고 누른 클릭은 모드 변경·배터리 안내로 쓰지 않는다
    if (ev == ButtonEvent::Click || ev == ButtonEvent::DoubleClick) {
      feedback::play(feedback::patterns::HOLD_TICK, AlertKind::System, PF_FORCE_VIBE | PF_USER_ACK);
      return;
    }
  }

  constexpr uint8_t ACK = PF_FORCE_VIBE | PF_USER_ACK;
  switch (ev) {
    case ButtonEvent::TickPower:
    case ButtonEvent::TickRecal:
      feedback::play(feedback::patterns::HOLD_TICK, AlertKind::System, ACK);
      break;

    case ButtonEvent::HoldPower:
      powerOff();
      break;

    case ButtonEvent::Click:
      if (state == State::Practice) { practiceNext(now); break; }
      cfg.alertMode = static_cast<AlertMode>((static_cast<uint8_t>(cfg.alertMode) + 1) % ALERT_MODE_COUNT);
      feedback::applySettings(cfg);
      settings::save(cfg);
      feedback::playPulses(static_cast<uint8_t>(cfg.alertMode) + 1, 150, 150, AlertKind::System, ACK);
      Serial.printf("[mode] %u\n", static_cast<unsigned>(cfg.alertMode) + 1);
      break;

    case ButtonEvent::DoubleClick:
      if (state == State::Practice) { finishPractice(); break; }
      feedback::playPulses(battery::quarterLevel(), 250, 250, AlertKind::System, ACK);
      Serial.printf("[battery] %.2fV %u%%\n", battery::voltage(), battery::percent());
      break;

    case ButtonEvent::HoldRecal:
      floorDet.reset(settings::floorBaselineInitMm(cfg));
      feedback::play(feedback::patterns::RECALIBRATE, AlertKind::System, ACK);
      Serial.println("[floor] 기준선 재보정");
      break;

    default:
      break;
  }
}

// ───────────── 배터리 (FR-5) ─────────────
void handleBattery(uint32_t now) {
  switch (battery::update(now)) {
    case BatteryEvent::ChargeStarted:
      feedback::play(feedback::patterns::CHARGE_START, AlertKind::System, PF_USER_ACK);
      break;
    case BatteryEvent::Low20:
    case BatteryEvent::Low10:
      queueNotice(feedback::patterns::LOW_BATTERY);
      break;
    case BatteryEvent::Shutdown:
      if (!shutdownPending) {
        shutdownPending = true;
        Serial.println("[battery] 5% 미만: 자동 종료");
        feedback::play(feedback::patterns::LOW_BATTERY, AlertKind::Drop, PF_FORCE_VIBE | PF_USER_ACK);
        drainFeedback(1500);
        enterSystemOff();
      }
      break;
    default:
      break;
  }
}

// ───────────── 메인 루프 1회 (50ms, PRD §7.3) ─────────────
void sensingTick(uint32_t now) {
  // 1. PaHub CH0 → 전방 거리
  lastFront = ranging::readFront();
  // 2. PaHub CH1 → 바닥 거리
  lastFloor = ranging::readFloor();
  // 3. IMU → 보행 자세
  imu::update(now);
  const bool walking = imu::walkingPosture();

  // 4. 필터 → 이벤트 판정 → 우선순위
  const FrontZone zone = frontDet.update(lastFront, cfg);
  const FloorEvent fe = floorDet.update(lastFloor, cfg, walking, now);

  if (!walking) {
    // FR-1.4: 세워 둠·수평으로 듦·접음 → 감지·알림 중지
    feedback::setContinuous(AlertKind::None);
    setState(State::Idle);
  } else {
    // 5. 출력 결정 (실제 출력은 feedback::update가 논블로킹으로 처리)
    if (fe == FloorEvent::Drop) {
      // 낙차: 모든 알림보다 우선, 무음 모드에서도 진동 (FR-2.5)
      feedback::play(feedback::patterns::DROP, AlertKind::Drop, PF_FORCE_VIBE);
    } else if (fe == FloorEvent::Step) {
      feedback::play(feedback::patterns::STEP_UP, AlertKind::Step);
    }
    feedback::setContinuous(frontZoneToAlert(zone));

    const bool alerting = feedback::continuous() != AlertKind::None || fe != FloorEvent::None;
    setState(alerting ? State::Alert : State::Sensing);
    if (fe != FloorEvent::None && cli::logEnabled()) {
      Serial.printf("[floor] %s baseline=%.0f\n", fe == FloorEvent::Drop ? "DROP" : "STEP",
                    floorDet.baselineMm());
    }
  }

  // 전방 센서가 운행 중 끊겼는지 → 굳은 구간을 지우고 알린 뒤 주기적으로 재연결 시도
  const bool frontNow = ranging::frontOnline();
  if (frontWasOnline && !frontNow) {
    frontDet.reset();
    feedback::setContinuous(AlertKind::None);
    queueNotice(feedback::patterns::SENSOR_ERROR);
    Serial.println("[front] 센서 끊김");
    lastFrontRetryMs = now;
  } else if (!frontWasOnline && frontNow) {
    frontDet.reset();
    Serial.println("[front] 센서 재연결");
  }
  frontWasOnline = frontNow;
  if (!frontNow && now - lastFrontRetryMs >= SENSOR_RETRY_MS) {
    lastFrontRetryMs = now;
    ranging::retryFront();
  }

  // 바닥 센서가 운행 중 빠졌는지 (FR-6.2) → 전방만 동작 + 알림, 주기적으로 재연결 시도
  const bool floorNow = ranging::floorOnline();
  if (floorWasOnline && !floorNow) {
    queueNotice(feedback::patterns::FRONT_ONLY);
    Serial.println("[floor] 센서 끊김: 전방만 동작");
    lastFloorRetryMs = now;
  } else if (!floorWasOnline && floorNow) {
    floorDet.reset(settings::floorBaselineInitMm(cfg));
    Serial.println("[floor] 센서 재연결");
  }
  floorWasOnline = floorNow;
  if (!floorNow && now - lastFloorRetryMs >= SENSOR_RETRY_MS) {
    lastFloorRetryMs = now;
    ranging::retryFloor();
  }

  // 10분 동안 움직임 없음 → 저전력 (FR-5.4)
  if (imu::online() && now - imu::lastMotionMs() >= NO_MOTION_SLEEP_MS) enterLowPower();
}

void lowPowerTick(uint32_t now) {
  imu::update(now);
  if (now - imu::lastMotionMs() < LOW_POWER_POLL_MS * 2) exitLowPower();
}

void practiceTick(uint32_t now) {
  // 입력 없이 오래 두면 연습을 끝내고 감지를 시작한다 (설정 손상·저장 실패로 감지가 막히는 것 방지)
  if (now - practiceLastInputMs >= PRACTICE_TIMEOUT_MS) {
    Serial.println("[practice] 시간 초과: 감지 시작");
    finishPractice();
    return;
  }
  if (practiceDemoUntil && static_cast<int32_t>(now - practiceDemoUntil) >= 0) {
    feedback::setContinuous(AlertKind::None);
    practiceDemoUntil = 0;
  }
}

void printStatus() {
  Serial.printf("state=%s front=%u(%d) zone=%d floor=%u(%d) base=%.0f%s walk=%d ang=%.0f "
                "bat=%.2fV/%u%%%s mode=%u\n",
                stateName(state), lastFront.mm, static_cast<int>(lastFront.status),
                static_cast<int>(frontDet.zone()), lastFloor.mm, static_cast<int>(lastFloor.status),
                floorDet.baselineMm(), floorDet.learning() ? "(학습중)" : "", imu::walkingPosture(),
                imu::shaftAngleDeg(), battery::voltage(), battery::percent(),
                battery::charging() ? "(충전중)" : "", static_cast<unsigned>(cfg.alertMode) + 1);
}

void onSettingsChanged() { feedback::applySettings(cfg); }

const CliHooks CLI_HOOKS = {onSettingsChanged, startPractice, printStatus};

// ───────────── 부팅·자가진단 ─────────────
void bootSelfTest() {
  battery::begin();
  const bool imuOk = imu::begin();
  ranging::begin();
  const bool frontOk = ranging::frontOnline();
  const bool floorOk = ranging::floorOnline();
  floorWasOnline = floorOk;
  frontWasOnline = frontOk;

  Serial.printf("[boot] front=%d floor=%d imu=%d pahub=%d bat=%.2fV/%u%%\n", frontOk, floorOk, imuOk,
                pahub::present(), battery::voltage(), battery::percent());

  feedback::play(feedback::patterns::POWER_ON, AlertKind::System, PF_FORCE_VIBE | PF_USER_ACK);

  if (!frontOk && !floorOk) {
    queueNotice(feedback::patterns::SENSOR_ERROR);
  } else if (!floorOk) {
    queueNotice(feedback::patterns::FRONT_ONLY);   // FR-6.3: 축소 동작 모드(전방만)
  } else if (!frontOk) {
    queueNotice(feedback::patterns::SENSOR_ERROR);
  }

  resetDetectors();
  ranging::start();
  lastFloorRetryMs = lastFrontRetryMs = millis();
}

}  // namespace

void setup() {
  button::begin();
  feedback::begin();
  confirmPowerOnHold();          // 딥슬립에서 깬 경우 2초 누름 확인
  button::ignoreCurrentPress();  // 전원을 켠 그 누름이 "전원 끄기"로 처리되지 않게

  cli::begin();
  if (!settings::load(cfg)) settings::save(cfg);   // 처음이거나 손상 → 기본값 저장
  feedback::applySettings(cfg);

  bootSelfTest();
  if (cfg.practiceDone) setState(State::Idle);
  else startPractice();          // 처음 켤 때 연습 모드 (PRD §8)

  lastTickMs = millis();
  watchdogStart();
}

void loop() {
  const uint32_t now = millis();

  // 6. 버튼 (디바운스 30ms) — 반응성을 위해 매 루프 확인
  handleButton(button::poll(now), now);

  // 50ms 주기 작업 (1~5단계)
  const uint32_t period = (state == State::LowPower) ? LOW_POWER_POLL_MS : LOOP_PERIOD_MS;
  if (now - lastTickMs >= period) {
    // 고정 주기 유지 (20Hz). 크게 밀렸으면 따라잡지 말고 현재 시각으로 맞춘다
    lastTickMs = (now - lastTickMs >= 2 * period) ? now : lastTickMs + period;
    switch (state) {
      case State::Idle:
      case State::Sensing:
      case State::Alert:    sensingTick(now); break;
      case State::LowPower: lowPowerTick(now); break;
      case State::Practice: practiceTick(now); break;
      default: break;
    }
    handleBattery(now);
    serviceNotices();
    if (cli::logEnabled() && state != State::LowPower) printStatus();
  }

  feedback::update(now);
  cli::poll(cfg, CLI_HOOKS);
  watchdogFeed();

  // FreeRTOS tickless idle: 남는 시간 동안 CPU를 재운다
  delay(state == State::LowPower ? 20 : 2);
}
