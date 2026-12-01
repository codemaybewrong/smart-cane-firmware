// 감지 알고리즘 (FR-1 전방, FR-2 바닥, FR-3 우선순위)
// 하드웨어에 의존하지 않는 순수 로직이라 단위 시험이 쉽다.
#pragma once

#include <stdint.h>

#include "range_sensors.h"
#include "settings.h"

// ───────────── 전방 (FR-1) ─────────────
enum class FrontZone : uint8_t { Clear = 0, Aware, Caution, Danger };

class FrontDetector {
 public:
  void reset();
  // 새 측정값 1개를 넣고, 확정된 구간을 돌려준다.
  // 최근 3회 중앙값 → 구간 계산 → 같은 새 구간이 2회 연속일 때만 확정 (FR-1.3)
  FrontZone update(const RangeReading& r, const Settings& s);
  FrontZone zone() const { return zone_; }

 private:
  static FrontZone classify(uint16_t mm, const Settings& s);
  uint16_t hist_[3] = {0, 0, 0};
  uint8_t count_ = 0;
  uint8_t idx_ = 0;
  FrontZone zone_ = FrontZone::Clear;
  FrontZone candidate_ = FrontZone::Clear;
  uint8_t candidateHits_ = 0;
};

// ───────────── 바닥 (FR-2) ─────────────
enum class FloorEvent : uint8_t { None = 0, Drop, Step };

class FloorDetector {
 public:
  // 기준선을 초기값으로 되돌리고 다시 학습한다 (재보정, FR-4 5초 누름)
  void reset(float initialBaselineMm);
  // walking=false이면 판정·학습 없이 무시한다
  FloorEvent update(const RangeReading& r, const Settings& s, bool walking, uint32_t nowMs);
  bool learning() const;
  float baselineMm() const { return baseline_; }

 private:
  float baseline_ = 300.0f;
  uint16_t samples_ = 0;
  uint16_t hist_[3] = {0, 0, 0};
  uint8_t histCount_ = 0;
  uint8_t histIdx_ = 0;
  bool dropFired_ = false;   // 한 번이라도 알렸는지 (재알림 금지 시간 계산용)
  bool stepFired_ = false;
  uint32_t lastDropMs_ = 0;
  uint32_t lastStepMs_ = 0;
};

// ───────────── 우선순위 (FR-3) ─────────────
// 숫자가 작을수록 높다. None은 알림 없음.
enum class AlertKind : uint8_t {
  Drop = 0,       // 1. 낙차
  FrontDanger,    // 2. 전방 위험
  Step,           // 3. 단차·오르막
  FrontCaution,   // 4. 전방 주의
  FrontAware,     // 5. 전방 인지
  System,         // 6. 시스템 알림
  None,
};

inline bool higherPriority(AlertKind a, AlertKind b) {
  return static_cast<uint8_t>(a) < static_cast<uint8_t>(b);
}

AlertKind frontZoneToAlert(FrontZone z);
