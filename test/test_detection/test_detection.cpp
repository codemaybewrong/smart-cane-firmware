// 감지 로직 단위 테스트 (FR-1.3 전방 필터, FR-2 바닥 낙차·단차, FR-3 우선순위)
// 실행: pio test -e native_test
#include <unity.h>

#include "detection.h"

namespace {

Settings cfg;

RangeReading valid(uint16_t mm) { return RangeReading(RangeStatus::Valid, mm); }
RangeReading oor() { return RangeReading(RangeStatus::OutOfRange, 0); }

// 전방: 3000mm(구간 밖)로 필터를 채운 상태에서 시작
FrontDetector clearFront() {
  FrontDetector d;
  d.reset();
  for (int i = 0; i < 3; ++i) d.update(valid(3000), cfg);
  return d;
}

// 바닥: 300mm 평지에서 학습을 마친 상태 (t는 50ms 단위로 진행)
uint32_t t = 0;
FloorDetector learnedFloor(uint16_t base = 300) {
  FloorDetector d;
  d.reset(290.0f);
  t = 0;
  for (int i = 0; i < 40; ++i) d.update(valid(base), cfg, true, t += 50);
  return d;
}

}  // namespace

void setUp() { cfg = Settings{}; }
void tearDown() {}

// ───── 전방 (FR-1) ─────
void test_front_zone_changes_only_after_two_consecutive_filtered_samples() {
  FrontDetector d = clearFront();
  TEST_ASSERT_EQUAL(FrontZone::Clear, d.update(valid(1500), cfg));  // 중앙값 아직 3000
  TEST_ASSERT_EQUAL(FrontZone::Clear, d.update(valid(1500), cfg));  // 중앙값 1500, 후보 1회
  TEST_ASSERT_EQUAL(FrontZone::Aware, d.update(valid(1500), cfg));  // 2회 연속 → 확정
}

void test_front_single_spike_is_ignored() {
  FrontDetector d = clearFront();
  d.update(valid(400), cfg);
  for (int i = 0; i < 5; ++i) TEST_ASSERT_EQUAL(FrontZone::Clear, d.update(valid(3000), cfg));
}

void test_front_default_thresholds_map_to_three_levels() {
  struct { uint16_t mm; FrontZone z; } cases[] = {
      {2100, FrontZone::Clear}, {2000, FrontZone::Aware},   {1300, FrontZone::Aware},
      {1100, FrontZone::Caution}, {600, FrontZone::Caution},
      {590, FrontZone::Danger},   {100, FrontZone::Danger},
  };
  for (auto& c : cases) {
    FrontDetector d = clearFront();
    for (int i = 0; i < 4; ++i) d.update(valid(c.mm), cfg);
    TEST_ASSERT_EQUAL_MESSAGE(c.z, d.zone(), "zone mismatch");
  }
}

void test_front_out_of_range_means_clear_and_nodata_keeps_zone() {
  FrontDetector d = clearFront();
  for (int i = 0; i < 4; ++i) d.update(valid(500), cfg);
  TEST_ASSERT_EQUAL(FrontZone::Danger, d.zone());
  for (int i = 0; i < 3; ++i) TEST_ASSERT_EQUAL(FrontZone::Danger, d.update(RangeReading(), cfg));
  for (int i = 0; i < 4; ++i) d.update(oor(), cfg);
  TEST_ASSERT_EQUAL(FrontZone::Clear, d.zone());
}

void test_front_thresholds_are_configurable() {
  cfg.frontAwareMm = 3000;
  cfg.frontCautionMm = 2000;
  cfg.frontDangerMm = 1000;
  FrontDetector d;
  d.reset();
  for (int i = 0; i < 4; ++i) d.update(valid(1500), cfg);
  TEST_ASSERT_EQUAL(FrontZone::Caution, d.zone());
}

// ───── 바닥 (FR-2) ─────
void test_floor_no_events_while_learning() {
  FloorDetector d;
  d.reset(300.0f);
  t = 0;
  TEST_ASSERT_TRUE(d.learning());
  // 범위 밖 값은 학습 샘플로 세지 않는다
  for (int i = 0; i < 19; ++i) TEST_ASSERT_EQUAL(FloorEvent::None, d.update(oor(), cfg, true, t += 50));
  TEST_ASSERT_TRUE(d.learning());
  // 유효값 20개가 모이면 학습 종료. 직전 범위 밖 값 때문에 중앙값 전환에 1샘플이 더 든다
  int n = 0;
  while (d.learning() && n < 40) {
    TEST_ASSERT_EQUAL(FloorEvent::None, d.update(valid(320), cfg, true, t += 50));
    ++n;
  }
  TEST_ASSERT_EQUAL(21, n);
  TEST_ASSERT_FLOAT_WITHIN(5.0f, 320.0f, d.baselineMm());
}

void test_floor_drop_detected_after_two_far_samples() {
  FloorDetector d = learnedFloor();
  TEST_ASSERT_EQUAL(FloorEvent::None, d.update(valid(470), cfg, true, t += 50));
  TEST_ASSERT_EQUAL(FloorEvent::Drop, d.update(valid(470), cfg, true, t += 50));
}

void test_floor_out_of_range_counts_as_drop() {
  FloorDetector d = learnedFloor();
  d.update(oor(), cfg, true, t += 50);
  TEST_ASSERT_EQUAL(FloorEvent::Drop, d.update(oor(), cfg, true, t += 50));
}

void test_floor_single_spike_is_not_a_drop() {
  FloorDetector d = learnedFloor();
  TEST_ASSERT_EQUAL(FloorEvent::None, d.update(oor(), cfg, true, t += 50));
  for (int i = 0; i < 5; ++i) TEST_ASSERT_EQUAL(FloorEvent::None, d.update(valid(300), cfg, true, t += 50));
}

void test_floor_drop_below_threshold_is_ignored() {
  FloorDetector d = learnedFloor();
  for (int i = 0; i < 5; ++i) TEST_ASSERT_EQUAL(FloorEvent::None, d.update(valid(440), cfg, true, t += 50));
}

void test_floor_step_detected_when_floor_gets_closer() {
  FloorDetector d = learnedFloor();
  d.update(valid(190), cfg, true, t += 50);
  TEST_ASSERT_EQUAL(FloorEvent::Step, d.update(valid(190), cfg, true, t += 50));
}

void test_floor_drop_refractory_then_repeat() {
  FloorDetector d = learnedFloor();
  d.update(oor(), cfg, true, t += 50);
  TEST_ASSERT_EQUAL(FloorEvent::Drop, d.update(oor(), cfg, true, t += 50));
  int events = 0;
  for (int i = 0; i < 29; ++i) events += d.update(oor(), cfg, true, t += 50) == FloorEvent::Drop;  // 1.45초
  TEST_ASSERT_EQUAL(0, events);
  TEST_ASSERT_EQUAL(FloorEvent::Drop, d.update(oor(), cfg, true, t += 50));                      // 1.5초
}

void test_floor_ignored_and_not_learned_when_not_walking() {
  FloorDetector d = learnedFloor();
  const float before = d.baselineMm();
  for (int i = 0; i < 20; ++i) TEST_ASSERT_EQUAL(FloorEvent::None, d.update(oor(), cfg, false, t += 50));
  for (int i = 0; i < 20; ++i) d.update(valid(900), cfg, false, t += 50);
  TEST_ASSERT_EQUAL_FLOAT(before, d.baselineMm());
}

void test_floor_baseline_tracks_gradual_change_without_false_alarm() {
  FloorDetector d = learnedFloor();
  int events = 0;
  for (int mm = 300; mm <= 380; ++mm) {         // 4초 동안 80mm 완만한 변화 (경사·스윕)
    events += d.update(valid(mm), cfg, true, t += 50) != FloorEvent::None;
  }
  TEST_ASSERT_EQUAL(0, events);
  TEST_ASSERT_FLOAT_WITHIN(30.0f, 380.0f, d.baselineMm());
}

void test_floor_recalibrate_restarts_learning() {
  FloorDetector d = learnedFloor();
  d.reset(250.0f);
  TEST_ASSERT_TRUE(d.learning());
  TEST_ASSERT_EQUAL_FLOAT(250.0f, d.baselineMm());
}

// ───── 우선순위 (FR-3) ─────
void test_priority_order() {
  const AlertKind order[] = {AlertKind::Drop, AlertKind::FrontDanger, AlertKind::Step,
                             AlertKind::FrontCaution, AlertKind::FrontAware, AlertKind::System,
                             AlertKind::None};
  for (size_t i = 0; i + 1 < sizeof(order) / sizeof(order[0]); ++i) {
    TEST_ASSERT_TRUE(higherPriority(order[i], order[i + 1]));
    TEST_ASSERT_FALSE(higherPriority(order[i + 1], order[i]));
  }
  TEST_ASSERT_EQUAL(AlertKind::FrontDanger, frontZoneToAlert(FrontZone::Danger));
  TEST_ASSERT_EQUAL(AlertKind::FrontCaution, frontZoneToAlert(FrontZone::Caution));
  TEST_ASSERT_EQUAL(AlertKind::FrontAware, frontZoneToAlert(FrontZone::Aware));
  TEST_ASSERT_EQUAL(AlertKind::None, frontZoneToAlert(FrontZone::Clear));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_front_zone_changes_only_after_two_consecutive_filtered_samples);
  RUN_TEST(test_front_single_spike_is_ignored);
  RUN_TEST(test_front_default_thresholds_map_to_three_levels);
  RUN_TEST(test_front_out_of_range_means_clear_and_nodata_keeps_zone);
  RUN_TEST(test_front_thresholds_are_configurable);
  RUN_TEST(test_floor_no_events_while_learning);
  RUN_TEST(test_floor_drop_detected_after_two_far_samples);
  RUN_TEST(test_floor_out_of_range_counts_as_drop);
  RUN_TEST(test_floor_single_spike_is_not_a_drop);
  RUN_TEST(test_floor_drop_below_threshold_is_ignored);
  RUN_TEST(test_floor_step_detected_when_floor_gets_closer);
  RUN_TEST(test_floor_drop_refractory_then_repeat);
  RUN_TEST(test_floor_ignored_and_not_learned_when_not_walking);
  RUN_TEST(test_floor_baseline_tracks_gradual_change_without_false_alarm);
  RUN_TEST(test_floor_recalibrate_restarts_learning);
  RUN_TEST(test_priority_order);
  return UNITY_END();
}
