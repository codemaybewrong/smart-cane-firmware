// 버튼 1개 조작 판정 (FR-4)
//   짧게 1회   → Click        (더블 클릭 대기 400ms 후 확정)
//   빠르게 2회 → DoubleClick
//   2~5초 누름 → HoldPower    (손을 뗄 때 확정, 2초 지점에서 TickPower로 촉각 표시)
//   5초 이상   → HoldRecal    (손을 뗄 때 확정, 5초 지점에서 TickRecal로 촉각 표시)
#pragma once

#include <Arduino.h>

enum class ButtonEvent : uint8_t {
  None,
  Click,
  DoubleClick,
  TickPower,
  TickRecal,
  HoldPower,
  HoldRecal,
};

namespace button {

void begin();
// 루프마다 호출. 이벤트는 한 번에 하나씩 돌려준다
ButtonEvent poll(uint32_t nowMs);
// 이미 눌린 상태로 시작할 때(전원 켜기 직후) 그 누름을 무시하도록 한다
void ignoreCurrentPress();

}  // namespace button
