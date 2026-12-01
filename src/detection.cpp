#include "detection.h"

#include "config.h"

namespace {

constexpr uint16_t FAR_MM = 0xFFFF;   // 범위 밖 = 아주 먼 거리로 취급

uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { uint16_t t = b; b = c; c = t; }
  if (a > b) { uint16_t t = a; a = b; b = t; }
  return b;
}

// 링 버퍼에 넣고 중앙값을 돌려준다 (3개가 모이기 전에는 최신값)
uint16_t pushMedian(uint16_t (&hist)[3], uint8_t& count, uint8_t& idx, uint16_t v) {
  hist[idx] = v;
  idx = (idx + 1) % 3;
  if (count < 3) ++count;
  return count < 3 ? v : median3(hist[0], hist[1], hist[2]);
}

bool elapsed(uint32_t now, uint32_t since, uint32_t ms) { return now - since >= ms; }

}  // namespace

// ───────────── FrontDetector ─────────────
void FrontDetector::reset() {
  count_ = idx_ = 0;
  zone_ = candidate_ = FrontZone::Clear;
  candidateHits_ = 0;
}

FrontZone FrontDetector::classify(uint16_t mm, const Settings& s) {
  if (mm < s.frontDangerMm) return FrontZone::Danger;
  if (mm < s.frontCautionMm) return FrontZone::Caution;
  if (mm <= s.frontAwareMm) return FrontZone::Aware;
  return FrontZone::Clear;
}

FrontZone FrontDetector::update(const RangeReading& r, const Settings& s) {
  uint16_t v;
  switch (r.status) {
    case RangeStatus::Valid:      v = r.mm; break;
    case RangeStatus::OutOfRange: v = FAR_MM; break;
    default:                      return zone_;   // 새 데이터 없음·오류: 구간 유지
  }

  const FrontZone z = classify(pushMedian(hist_, count_, idx_, v), s);

  if (z == zone_) {
    candidateHits_ = 0;
    return zone_;
  }
  if (z == candidate_) {
    ++candidateHits_;
  } else {
    candidate_ = z;
    candidateHits_ = 1;
  }
  if (candidateHits_ >= 2) {
    zone_ = z;
    candidateHits_ = 0;
  }
  return zone_;
}

// ───────────── FloorDetector ─────────────
void FloorDetector::reset(float initialBaselineMm) {
  baseline_ = initialBaselineMm;
  samples_ = 0;
  histCount_ = histIdx_ = 0;
  dropFired_ = stepFired_ = false;
}

bool FloorDetector::learning() const { return samples_ < BASELINE_WARMUP_N; }

FloorEvent FloorDetector::update(const RangeReading& r, const Settings& s, bool walking,
                                 uint32_t nowMs) {
  // 보행 자세가 아니면 학습·판정을 멈추고, 이어지는 중앙값이 오래된 값에 끌리지 않게 비운다
  if (!walking) {
    histCount_ = histIdx_ = 0;
    return FloorEvent::None;
  }

  uint16_t v;
  switch (r.status) {
    case RangeStatus::Valid:      v = r.mm; break;
    case RangeStatus::OutOfRange: v = FAR_MM; break;   // FR-2.3: 범위 밖도 낙차 후보
    default:                      return FloorEvent::None;
  }

  // 중앙값 3개 = 같은 방향 편차가 2회 이상 나와야 반영 → 단발 노이즈 제거
  const uint16_t m = pushMedian(hist_, histCount_, histIdx_, v);

  // 학습 구간: 빠른 이동 평균으로 실제 바닥 거리에 맞춘다
  if (learning()) {
    if (m != FAR_MM) {
      baseline_ += 0.2f * (static_cast<float>(m) - baseline_);
      ++samples_;
    }
    return FloorEvent::None;
  }

  const float dev = (m == FAR_MM) ? 1e6f : static_cast<float>(m) - baseline_;

  if (dev >= s.dropMm) {
    if (m != FAR_MM) baseline_ += BASELINE_SLOW_ALPHA * dev;   // 긴 내리막은 천천히 흡수
    if (!dropFired_ || elapsed(nowMs, lastDropMs_, DROP_REFRACTORY_MS)) {
      dropFired_ = true;
      lastDropMs_ = nowMs;
      return FloorEvent::Drop;
    }
    return FloorEvent::None;
  }

  if (dev <= -static_cast<float>(s.stepMm)) {
    baseline_ += BASELINE_SLOW_ALPHA * dev;                    // 오르막 경사로 흡수
    if (!stepFired_ || elapsed(nowMs, lastStepMs_, STEP_REFRACTORY_MS)) {
      stepFired_ = true;
      lastStepMs_ = nowMs;
      return FloorEvent::Step;
    }
    return FloorEvent::None;
  }

  // 정상 범위: 스윕 동작까지 포함해 기준선 학습 (FR-2.2)
  baseline_ += BASELINE_ALPHA * dev;
  return FloorEvent::None;
}

// ───────────── 우선순위 ─────────────
AlertKind frontZoneToAlert(FrontZone z) {
  switch (z) {
    case FrontZone::Danger:  return AlertKind::FrontDanger;
    case FrontZone::Caution: return AlertKind::FrontCaution;
    case FrontZone::Aware:   return AlertKind::FrontAware;
    default:                 return AlertKind::None;
  }
}

