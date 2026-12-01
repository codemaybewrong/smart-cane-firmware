// 진동·부저 패턴 출력 엔진 (FR-1.2, FR-2.5, FR-3, FR-4, PRD §8)
// 모든 출력은 millis() 기반 논블로킹 — update()를 루프마다 호출한다.
//
// 출력은 두 층으로 나뉜다.
//   1) 연속 알림 층: 전방 인지/주의/위험처럼 상태가 유지되는 동안 반복되는 패턴
//   2) 단발 패턴 층: 낙차, 단차, 버튼 확인 응답, 시스템 알림
// 단발 패턴이 재생 중이면 그쪽이 우선 출력되고, 끝나면 연속 알림으로 돌아간다.
#pragma once

#include <Arduino.h>

#include "detection.h"
#include "settings.h"

enum class Vibe : uint8_t { Off = 0, Normal, Strong };

struct Step {
  uint16_t ms;
  Vibe vibe;
  uint16_t toneHz;   // 0 = 무음
};

enum PatternFlags : uint8_t {
  PF_NONE       = 0,
  PF_FORCE_VIBE = 1 << 0,   // 알림 모드와 관계없이 진동 (낙차, 버튼 확인 응답)
  PF_USER_ACK   = 1 << 1,   // 사용자가 직접 누른 조작에 대한 응답: 연속 알림보다 우선
};

namespace feedback {

void begin();
void applySettings(const Settings& s);

// 단발 패턴 재생. 반환 false = 더 높은 우선순위 출력 중이라 재생하지 않음
bool play(const Step* steps, uint8_t count, AlertKind priority, uint8_t flags = PF_NONE);
template <size_t N>
bool play(const Step (&steps)[N], AlertKind priority, uint8_t flags = PF_NONE) {
  return play(steps, static_cast<uint8_t>(N), priority, flags);
}
// 같은 펄스 n회 (모드 번호, 배터리 잔량 안내 등)
bool playPulses(uint8_t n, uint16_t onMs, uint16_t offMs, AlertKind priority, uint8_t flags);

// 연속 알림 설정: FrontAware / FrontCaution / FrontDanger / None
void setContinuous(AlertKind kind);
AlertKind continuous();

bool busy();     // 단발 패턴 재생 중
void stopAll();
void update(uint32_t nowMs);

// ───── 미리 정의한 패턴 ─────
namespace patterns {
extern const Step DROP[5];        // 강-강-강 + 경고음 2회 (FR-2.5)
extern const Step STEP_UP[3];     // 짧-짧 (FR-2.4)
extern const Step POWER_ON[3];    // 상승음 + 긴 진동 1회
extern const Step POWER_OFF[3];   // 하강음 + 짧은 진동 2회
extern const Step RECALIBRATE[3]; // 긴 진동 2회
extern const Step HOLD_TICK[1];   // 길게 누르는 중 2초·5초 지점 표시
extern const Step FRONT_ONLY[5];  // 바닥 센서 없음: 길-짧-길 (FR-6.3)
extern const Step SENSOR_ERROR[6];// 센서 모두 없음: 빠른 진동 + 저음
extern const Step LOW_BATTERY[3]; // 배터리 부족
extern const Step CHARGE_START[1];// 충전 시작음 (FR-5.1)
}  // namespace patterns

}  // namespace feedback
