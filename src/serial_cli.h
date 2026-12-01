// USB 시리얼 설정 콘솔 (115200bps)
// 앱(BLE)은 MVP 범위 밖이라, 보행 지도사·개발자가 PC에서 설정값(PRD §7.4)을 바꿀 때 쓴다.
//   help | show | set <키> <값> | save | defaults | practice | log on|off
#pragma once

#include "settings.h"

struct CliHooks {
  void (*onSettingsChanged)();   // 값이 바뀌면 피드백·감지에 즉시 반영
  void (*onPractice)();          // 연습 모드 진입
  void (*printStatus)();         // 현재 상태 한 줄 출력
};

namespace cli {

void begin();
void poll(Settings& cfg, const CliHooks& hooks);
bool logEnabled();

}  // namespace cli
