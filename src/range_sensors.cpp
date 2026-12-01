#include "range_sensors.h"

#include <VL53L0X.h>
#include <VL53L1X.h>
#include <Wire.h>

#include "config.h"

namespace {

VL53L1X front;
VL53L0X floorTof;

bool frontOk = false;
bool floorOk = false;
bool running = false;
bool wireStarted = false;   // Wire.begin() 전에 I2C를 건드리지 않도록
uint8_t frontFails = 0;
uint8_t floorFails = 0;
uint32_t frontLastDataMs = 0;
uint32_t floorLastDataMs = 0;
int8_t currentChannel = -1;

// VL53L0X: Pololu 라이브러리에 비차단 확인 API가 없어 레지스터를 직접 읽는다
// (readRangeContinuousMillimeters()와 같은 순서: 인터럽트 상태 → 거리 → 인터럽트 해제)
constexpr uint16_t L0X_OUT_OF_RANGE_MM        = 8000;   // 범위 밖이면 8190/8191 반환
constexpr uint16_t L0X_MAX_VALID_MM           = 2000;

bool selectChannel(uint8_t ch) {
  if (currentChannel == ch) return true;
  if (!pahub::select(ch)) return false;
  currentChannel = ch;
  return true;
}

bool initFront() {
  if (!selectChannel(PAHUB_CH_FRONT)) return false;
  front.setBus(&Wire);
  front.setTimeout(100);
  if (!front.init()) return false;
  front.setDistanceMode(VL53L1X::Long);           // 최대 약 4m, 햇빛에 비교적 강함
  front.setMeasurementTimingBudget(VL53L1X_BUDGET_US);
  return true;
}

bool initFloor() {
  if (!selectChannel(PAHUB_CH_FLOOR)) return false;
  floorTof.setBus(&Wire);
  floorTof.setTimeout(100);
  if (!floorTof.init()) return false;
  floorTof.setMeasurementTimingBudget(VL53L0X_BUDGET_US);  // 33ms → 20Hz 가능
  return true;
}

// 실패 횟수 누적 → 한도를 넘으면 오프라인
RangeReading fail(uint8_t& fails, bool& online) {
  if (++fails >= SENSOR_FAIL_LIMIT) online = false;
  return {RangeStatus::Error, 0};
}

// I2C는 성공하는데 새 데이터가 끊긴 경우: 센서가 리셋되어 측정이 멈춘 상태 → 오프라인
RangeReading noData(uint32_t lastDataMs, bool& online) {
  if (millis() - lastDataMs > SENSOR_STALL_MS) {
    online = false;
    return {RangeStatus::Error, 0};
  }
  return {};
}

}  // namespace

// ───────────── PaHub ─────────────
namespace pahub {

bool present() {
  Wire.beginTransmission(PAHUB_ADDR);
  return Wire.endTransmission() == 0;
}

bool select(uint8_t channel) {
  if (channel > 7) return false;
  Wire.beginTransmission(PAHUB_ADDR);
  Wire.write(static_cast<uint8_t>(1u << channel));
  return Wire.endTransmission() == 0;
}

void disableAll() {
  if (!wireStarted) return;
  Wire.beginTransmission(PAHUB_ADDR);
  Wire.write(static_cast<uint8_t>(0));
  Wire.endTransmission();
  currentChannel = -1;
}

}  // namespace pahub

// ───────────── 센서 ─────────────
namespace ranging {

void begin() {
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);
  wireStarted = true;
  currentChannel = -1;
  frontFails = floorFails = 0;

  if (!pahub::present()) {
    frontOk = floorOk = false;
    return;
  }
  frontOk = initFront();
  floorOk = initFloor();
}

bool frontOnline() { return frontOk; }
bool floorOnline() { return floorOk; }

void start() {
  if (frontOk && selectChannel(PAHUB_CH_FRONT)) front.startContinuous(TOF_PERIOD_MS);
  if (floorOk && selectChannel(PAHUB_CH_FLOOR)) floorTof.startContinuous(TOF_PERIOD_MS);
  frontLastDataMs = floorLastDataMs = millis();
  running = true;
}

void stop() {
  if (!running) return;
  if (frontOk && selectChannel(PAHUB_CH_FRONT)) front.stopContinuous();
  if (floorOk && selectChannel(PAHUB_CH_FLOOR)) floorTof.stopContinuous();
  running = false;
}

RangeReading readFront() {
  if (!frontOk || !running) return {};
  if (!selectChannel(PAHUB_CH_FRONT)) return fail(frontFails, frontOk);

  if (!front.dataReady()) {
    if (front.last_status != 0) return fail(frontFails, frontOk);
    return noData(frontLastDataMs, frontOk);
  }
  const uint16_t mm = front.read(false);
  if (front.last_status != 0) return fail(frontFails, frontOk);
  frontFails = 0;
  frontLastDataMs = millis();

  switch (front.ranging_data.range_status) {
    case VL53L1X::RangeValid:
    case VL53L1X::RangeValidMinRangeClipped:   // 아주 가까움 → 위험으로 처리해야 하므로 유효값
    case VL53L1X::RangeValidNoWrapCheckFail:
      return {RangeStatus::Valid, mm};
    default:
      // 신호 부족·범위 밖 → "장애물 없음"
      return {RangeStatus::OutOfRange, 0};
  }
}

RangeReading readFloor() {
  if (!floorOk || !running) return {};
  if (!selectChannel(PAHUB_CH_FLOOR)) return fail(floorFails, floorOk);

  const uint8_t irq = floorTof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
  if (floorTof.last_status != 0) return fail(floorFails, floorOk);
  if ((irq & 0x07) == 0) return noData(floorLastDataMs, floorOk);

  const uint16_t mm = floorTof.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  floorTof.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  if (floorTof.last_status != 0) return fail(floorFails, floorOk);
  floorFails = 0;
  floorLastDataMs = millis();

  if (mm >= L0X_OUT_OF_RANGE_MM || mm > L0X_MAX_VALID_MM) return {RangeStatus::OutOfRange, 0};
  return {RangeStatus::Valid, mm};
}

bool retryFront() {
  if (frontOk) return true;
  currentChannel = -1;
  frontFails = 0;
  frontOk = initFront();
  if (frontOk && running) {
    front.startContinuous(TOF_PERIOD_MS);
    frontLastDataMs = millis();
  }
  return frontOk;
}

bool retryFloor() {
  if (floorOk) return true;
  currentChannel = -1;
  floorFails = 0;
  floorOk = initFloor();
  if (floorOk && running) {
    floorTof.startContinuous(TOF_PERIOD_MS);
    floorLastDataMs = millis();
  }
  return floorOk;
}

}  // namespace ranging
