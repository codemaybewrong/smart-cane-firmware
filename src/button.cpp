#include "button.h"

#include "config.h"

namespace {

bool rawLast = false;
uint32_t rawChangedMs = 0;
bool stable = false;

uint32_t pressStartMs = 0;
bool tickPowerSent = false;
bool tickRecalSent = false;
bool ignorePress = false;

uint8_t clicks = 0;
uint32_t lastReleaseMs = 0;
bool secondPress = false;   // 첫 클릭을 뗀 뒤 간격 안에 다시 눌렀는지

bool readRaw() { return digitalRead(PIN_BUTTON) == LOW; }

}  // namespace

namespace button {

void begin() {
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  rawLast = stable = readRaw();
  rawChangedMs = millis();
  clicks = 0;
}

void ignoreCurrentPress() {
  stable = rawLast = readRaw();
  ignorePress = stable;
  clicks = 0;
}

ButtonEvent poll(uint32_t now) {
  // ── 디바운스 (30ms) ──
  const bool raw = readRaw();
  if (raw != rawLast) {
    rawLast = raw;
    rawChangedMs = now;
  }
  if (raw != stable && now - rawChangedMs >= BUTTON_DEBOUNCE_MS) {
    stable = raw;
    if (stable) {                          // 눌림 시작
      pressStartMs = now;
      tickPowerSent = tickRecalSent = false;
      // 더블 클릭 간격은 "첫 뗌 → 두 번째 누름"으로 잰다 (두 번째 누름 길이와 무관)
      secondPress = clicks == 1 && now - lastReleaseMs <= DOUBLE_CLICK_GAP_MS;
    } else {                               // 뗌
      if (ignorePress) {
        ignorePress = false;
        return ButtonEvent::None;
      }
      const uint32_t held = now - pressStartMs;
      if (held >= HOLD_RECAL_MS) { clicks = 0; return ButtonEvent::HoldRecal; }
      if (held >= HOLD_POWER_MS) { clicks = 0; return ButtonEvent::HoldPower; }
      if (secondPress) {
        clicks = 0;
        return ButtonEvent::DoubleClick;
      }
      clicks = 1;
      lastReleaseMs = now;
      return ButtonEvent::None;
    }
  }

  // ── 누르고 있는 동안: 2초·5초 지점 표시 ──
  if (stable && !ignorePress) {
    const uint32_t held = now - pressStartMs;
    if (!tickPowerSent && held >= HOLD_POWER_MS) { tickPowerSent = true; return ButtonEvent::TickPower; }
    if (!tickRecalSent && held >= HOLD_RECAL_MS) { tickRecalSent = true; return ButtonEvent::TickRecal; }
  }

  // ── 더블 클릭 대기 시간이 지나면 단일 클릭 확정 ──
  if (!stable && clicks == 1 && now - lastReleaseMs > DOUBLE_CLICK_GAP_MS) {
    // (간격 안에 다시 누르고 있으면 stable=true라 여기 오지 않는다)
    clicks = 0;
    return ButtonEvent::Click;
  }
  return ButtonEvent::None;
}

}  // namespace button
