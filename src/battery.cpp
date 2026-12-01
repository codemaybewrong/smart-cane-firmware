#include "battery.h"

#include "config.h"

namespace {

float vbat = 4.0f;
uint8_t pct = 100;
bool isCharging = false;
bool primed = false;

uint32_t lastSampleMs = 0;
bool warned20 = false;
uint32_t lastWarn10Ms = 0;
bool warned10 = false;
uint8_t lowStreak = 0;   // 5% 미만 연속 측정 횟수 (순간 전압 강하로 꺼지지 않게)
constexpr uint8_t SHUTDOWN_CONFIRM_SAMPLES = 5;   // 1초 간격 × 5 = 5초

// 부하 상태의 LiPo 방전 곡선 근사 (전압 → %)
struct Point { float v; uint8_t p; };
constexpr Point CURVE[] = {
    {4.15f, 100}, {4.05f, 90}, {3.97f, 80}, {3.90f, 70}, {3.84f, 60}, {3.79f, 50},
    {3.75f, 40},  {3.72f, 30}, {3.68f, 20}, {3.62f, 10}, {3.55f, 5},  {3.30f, 0},
};

uint8_t voltageToPercent(float v) {
  if (v >= CURVE[0].v) return 100;
  for (size_t i = 1; i < sizeof(CURVE) / sizeof(CURVE[0]); ++i) {
    if (v >= CURVE[i].v) {
      const Point& hi = CURVE[i - 1];
      const Point& lo = CURVE[i];
      return static_cast<uint8_t>(lo.p + (v - lo.v) * (hi.p - lo.p) / (hi.v - lo.v));
    }
  }
  return 0;
}

bool usbPowered() {
  return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
}

float readVoltage() {
  // 0.6V × 6 = 3.6V 기준, 12bit. 분압 후 최대 약 1.4V라 여유 있음
  uint32_t sum = 0;
  for (int i = 0; i < 8; ++i) sum += analogRead(PIN_VBAT_ADC);
  const float vpin = (sum / 8.0f) * 3.6f / 4095.0f;
  return vpin * VBAT_DIVIDER;
}

}  // namespace

namespace battery {

void begin() {
  // P0.14를 LOW로 고정: 분압 회로를 연결한 채로 둔다.
  // HIGH로 두면 P0.31에 배터리 전압이 그대로 걸려 핀 최대 전압을 넘을 수 있다.
  pinMode(PIN_VBAT_EN, OUTPUT);
  digitalWrite(PIN_VBAT_EN, LOW);
  // 충전 전류 100mA (LOW). 기본 50mA로는 2000mAh 완충이 너무 오래 걸린다 (R4)
  pinMode(PIN_CHG_CURRENT, OUTPUT);
  digitalWrite(PIN_CHG_CURRENT, LOW);
  pinMode(PIN_CHG_STATUS, INPUT_PULLUP);

  analogReference(AR_INTERNAL);
  analogReadResolution(12);
  // 분압 저항(1M/510k)의 소스 임피던스가 커서 기본 3µs로는 샘플링 커패시터가 덜 충전된다
  analogSampleTime(40);
  delay(2);
  // 첫 값이 튀면 평활 때문에 오래 남으므로 3회 중앙값으로 시작
  float a = readVoltage(), b = readVoltage(), c = readVoltage();
  vbat = fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
  pct = voltageToPercent(vbat);
  // 충전 중 상태로 켜져도 첫 측정에서 "충전 시작"이 한 번 나가도록 false로 시작 (FR-5.1)
  isCharging = false;
  lowStreak = 0;
  warned20 = false;
  warned10 = false;
  primed = true;
  lastSampleMs = millis();
}

BatteryEvent update(uint32_t now) {
  if (!primed || now - lastSampleMs < BATT_SAMPLE_MS) return BatteryEvent::None;
  lastSampleMs = now;

  vbat += 0.1f * (readVoltage() - vbat);   // 진동 모터 부하로 흔들리는 값을 평활
  pct = voltageToPercent(vbat);

  const bool chgNow = digitalRead(PIN_CHG_STATUS) == LOW;
  const bool chargeStarted = chgNow && !isCharging;
  isCharging = chgNow;
  if (chargeStarted) {
    warned20 = warned10 = false;
    return BatteryEvent::ChargeStarted;
  }
  // 충전 중이거나 USB 전원이 연결돼 있으면 부족 경고·자동 종료 안 함
  // (배터리 없이 USB로만 켠 경우 VBAT 값이 의미 없음)
  if (isCharging || usbPowered()) return BatteryEvent::None;

  if (pct < BATT_SHUTDOWN_PCT) {
    if (++lowStreak >= SHUTDOWN_CONFIRM_SAMPLES) return BatteryEvent::Shutdown;
    return BatteryEvent::None;
  }
  lowStreak = 0;
  if (pct <= BATT_CRIT_PCT) {
    if (!warned10 || now - lastWarn10Ms >= BATT_CRIT_REPEAT_MS) {
      warned10 = true;
      warned20 = true;
      lastWarn10Ms = now;
      return BatteryEvent::Low10;
    }
    return BatteryEvent::None;
  }
  if (pct <= BATT_WARN_PCT && !warned20) {
    warned20 = true;
    return BatteryEvent::Low20;
  }
  // 충전 등으로 다시 올라가면 경고 재무장 (히스테리시스 5%)
  if (pct > BATT_WARN_PCT + 5) warned20 = warned10 = false;
  return BatteryEvent::None;
}

float voltage() { return vbat; }
uint8_t percent() { return pct; }
bool charging() { return isCharging; }

uint8_t quarterLevel() {
  const uint8_t q = static_cast<uint8_t>((pct + 24) / 25);   // 1~25%→1, ... 76~100%→4
  return q < 1 ? 1 : (q > 4 ? 4 : q);
}

}  // namespace battery
