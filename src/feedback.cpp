#include "feedback.h"

#include "config.h"

namespace feedback {

namespace patterns {
// {지속 ms, 진동, 부저 Hz}
const Step DROP[5] = {
    {200, Vibe::Strong, 2800}, {120, Vibe::Off, 0},
    {200, Vibe::Strong, 0},    {120, Vibe::Off, 0},
    {200, Vibe::Strong, 2800},
};
const Step STEP_UP[3] = {
    {70, Vibe::Normal, 1500}, {90, Vibe::Off, 0}, {70, Vibe::Normal, 1500},
};
const Step POWER_ON[3] = {
    {200, Vibe::Normal, 1000}, {200, Vibe::Normal, 1500}, {200, Vibe::Normal, 2000},
};
const Step POWER_OFF[3] = {
    {150, Vibe::Normal, 2000}, {120, Vibe::Off, 1500}, {150, Vibe::Normal, 1000},
};
const Step RECALIBRATE[3] = {
    {500, Vibe::Normal, 0}, {250, Vibe::Off, 0}, {500, Vibe::Normal, 0},
};
const Step HOLD_TICK[1] = {
    {40, Vibe::Normal, 0},
};
const Step FRONT_ONLY[5] = {
    {400, Vibe::Normal, 0}, {150, Vibe::Off, 0}, {120, Vibe::Normal, 0},
    {150, Vibe::Off, 0},    {400, Vibe::Normal, 0},
};
const Step SENSOR_ERROR[6] = {
    {80, Vibe::Strong, 400}, {80, Vibe::Off, 0}, {80, Vibe::Strong, 400},
    {80, Vibe::Off, 0},      {80, Vibe::Strong, 400}, {80, Vibe::Off, 0},
};
const Step LOW_BATTERY[3] = {
    {200, Vibe::Normal, 800}, {200, Vibe::Off, 0}, {200, Vibe::Normal, 600},
};
const Step CHARGE_START[1] = {
    {150, Vibe::Off, 2000},
};
}  // namespace patterns

namespace {

constexpr uint8_t MAX_STEPS = 16;
constexpr uint16_t SUBSTITUTE_TONE_HZ = 2000;   // 부저만 모드에서 진동 대신 낼 소리
constexpr uint16_t ALERT_TONE_HZ      = 2400;
constexpr uint16_t PULSE_MS           = 100;    // "짧은 펄스"
constexpr uint16_t AWARE_PERIOD_MS    = 1000;
constexpr uint16_t CAUTION_PERIOD_MS  = 400;
constexpr uint16_t DANGER_BEEP_MS     = 120;
constexpr uint16_t DANGER_BEEP_PERIOD = 250;    // 부저만 모드의 위험 반복음

AlertMode mode = AlertMode::VibeAndBuzzer;
uint8_t normalDuty = 180;

// 단발 패턴 층
Step shot[MAX_STEPS];
uint8_t shotCount = 0;
uint8_t shotIdx = 0;
uint32_t shotStepStart = 0;
bool shotActive = false;
bool shotStarted = false;
AlertKind shotPriority = AlertKind::None;
uint8_t shotFlags = 0;

// 연속 알림 층
AlertKind cont = AlertKind::None;
uint32_t contStart = 0;
bool contStarted = false;

// 현재 출력 (변할 때만 하드웨어를 건드린다)
uint8_t outDuty = 0;
uint16_t outTone = 0;

uint8_t dutyFor(Vibe v) {
  switch (v) {
    case Vibe::Normal: return normalDuty;
    case Vibe::Strong: return 255;
    default:           return 0;
  }
}

void writeOutputs(uint8_t duty, uint16_t hz) {
  if (duty != outDuty) {
    analogWrite(PIN_VIBE, duty);
    outDuty = duty;
  }
  if (hz != outTone) {
    if (hz) tone(PIN_BUZZER, hz);
    else noTone(PIN_BUZZER);
    outTone = hz;
  }
}

// 알림 모드에 맞춰 진동/소리를 거른다
void gate(Vibe v, uint16_t hz, bool forceVibe, uint8_t& duty, uint16_t& outHz) {
  duty = dutyFor(v);
  outHz = hz;
  switch (mode) {
    case AlertMode::VibeOnly:
      outHz = 0;
      break;
    case AlertMode::BuzzerOnly:
      if (!forceVibe) {
        if (duty && !outHz) outHz = SUBSTITUTE_TONE_HZ;
        duty = 0;
      }
      break;
    default:
      break;
  }
}

void continuousOutput(uint32_t now, uint8_t& duty, uint16_t& hz) {
  duty = 0;
  hz = 0;
  if (cont == AlertKind::None) return;
  if (!contStarted) {
    contStart = now;
    contStarted = true;
  }
  const uint32_t t = now - contStart;

  switch (cont) {
    case AlertKind::FrontAware:
    case AlertKind::FrontCaution: {
      const uint16_t period = (cont == AlertKind::FrontAware) ? AWARE_PERIOD_MS : CAUTION_PERIOD_MS;
      if (t % period < PULSE_MS) gate(Vibe::Normal, 0, false, duty, hz);
      break;
    }
    case AlertKind::FrontDanger:
      if (mode == AlertMode::BuzzerOnly) {
        if (t % DANGER_BEEP_PERIOD < DANGER_BEEP_MS) hz = ALERT_TONE_HZ;
      } else {
        // 연속 진동 + 진입 시 짧은 경고음 1회 (진동+부저 모드)
        gate(Vibe::Strong, t < DANGER_BEEP_MS ? ALERT_TONE_HZ : 0, false, duty, hz);
      }
      break;
    default:
      break;
  }
}

}  // namespace

void begin() {
  pinMode(PIN_VIBE, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  // analogWrite가 먼저 PWM 모듈을 잡게 한다 (tone()은 PWM2를 따로 쓴다)
  analogWrite(PIN_VIBE, 0);
  noTone(PIN_BUZZER);
  outDuty = 0;
  outTone = 0;
}

void applySettings(const Settings& s) {
  mode = s.alertMode;
  static const uint8_t LEVEL_DUTY[3] = {110, 180, 255};
  normalDuty = LEVEL_DUTY[constrain(s.vibeLevel, 1, 3) - 1];
}

bool play(const Step* steps, uint8_t count, AlertKind priority, uint8_t flags) {
  if (count == 0) return false;
  const bool userAck = flags & PF_USER_ACK;
  // 연속 알림보다 우선순위가 낮으면 재생하지 않는다 (사용자 조작 응답은 예외)
  if (!userAck && cont != AlertKind::None && higherPriority(cont, priority)) return false;
  // 재생 중인 단발 패턴보다 낮으면 끊지 않는다 (같은 순위는 새 것으로 교체)
  if (shotActive && higherPriority(shotPriority, priority)) return false;

  shotCount = count > MAX_STEPS ? MAX_STEPS : count;
  for (uint8_t i = 0; i < shotCount; ++i) shot[i] = steps[i];
  shotIdx = 0;
  shotActive = true;
  shotStarted = false;
  shotPriority = priority;
  shotFlags = flags;
  return true;
}

bool playPulses(uint8_t n, uint16_t onMs, uint16_t offMs, AlertKind priority, uint8_t flags) {
  Step buf[MAX_STEPS];
  uint8_t k = 0;
  for (uint8_t i = 0; i < n && k + 1 < MAX_STEPS; ++i) {
    buf[k++] = {onMs, Vibe::Normal, 0};
    if (i + 1 < n) buf[k++] = {offMs, Vibe::Off, 0};
  }
  return play(buf, k, priority, flags);
}

void setContinuous(AlertKind kind) {
  if (kind == cont) return;
  // 더 높은 연속 알림(위험)이 시작되면 재생 중인 단차 패턴을 끊는다 (응답 150ms).
  // 시스템 알림은 대기열에서 이미 빠졌으므로 끊지 않는다 (끊으면 1회성 경고가 사라짐)
  if (shotActive && shotPriority == AlertKind::Step && higherPriority(kind, shotPriority)) shotActive = false;
  cont = kind;
  contStarted = false;   // 새 패턴은 첫 펄스부터 바로 시작 (응답 지연 최소화)
}

AlertKind continuous() { return cont; }
bool busy() { return shotActive; }

void stopAll() {
  shotActive = false;
  cont = AlertKind::None;
  writeOutputs(0, 0);
}

void update(uint32_t now) {
  uint8_t duty = 0;
  uint16_t hz = 0;

  if (shotActive) {
    if (!shotStarted) {
      shotStepStart = now;
      shotStarted = true;
    }
    while (shotActive && now - shotStepStart >= shot[shotIdx].ms) {
      shotStepStart += shot[shotIdx].ms;
      if (++shotIdx >= shotCount) shotActive = false;
    }
  }

  if (shotActive) {
    const Step& st = shot[shotIdx];
    gate(st.vibe, st.toneHz, shotFlags & PF_FORCE_VIBE, duty, hz);
  } else {
    continuousOutput(now, duty, hz);
  }
  writeOutputs(duty, hz);
}

}  // namespace feedback
