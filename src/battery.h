// 배터리 잔량·충전 상태 (FR-5)
#pragma once

#include <Arduino.h>

enum class BatteryEvent : uint8_t {
  None,
  ChargeStarted,   // FR-5.1: 충전 시작음
  Low20,           // FR-5.2: 20% 1회
  Low10,           // FR-5.2: 10% 이하 5분마다
  Shutdown,        // FR-5.3: 5% 미만 → 안내 후 자동 종료
};

namespace battery {

void begin();
// BATT_SAMPLE_MS마다 측정. 알릴 일이 있으면 이벤트를 돌려준다
BatteryEvent update(uint32_t nowMs);
float voltage();
uint8_t percent();
bool charging();
// 더블 클릭 안내용: 25% 단위 1~4
uint8_t quarterLevel();

}  // namespace battery
