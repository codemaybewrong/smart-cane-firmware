// 사용자 설정값 (PRD §7.4) — 내부 플래시(InternalFS, LittleFS)에 저장
#pragma once

#include <Arduino.h>

enum class AlertMode : uint8_t {
  VibeAndBuzzer = 0,  // 모드 1
  VibeOnly      = 1,  // 모드 2 (무음)
  BuzzerOnly    = 2,  // 모드 3
};
constexpr uint8_t ALERT_MODE_COUNT = 3;

struct Settings {
  // 전방 경고 거리 3단계 (mm) — FR-1.2
  uint16_t frontAwareMm   = 2000;
  uint16_t frontCautionMm = 1200;
  uint16_t frontDangerMm  = 600;
  // 바닥 임계값 (mm) — FR-2.3, FR-2.4
  uint16_t dropMm = 150;
  uint16_t stepMm = 100;
  // 알림
  AlertMode alertMode    = AlertMode::VibeAndBuzzer;
  uint8_t   vibeLevel    = 2;     // 1~3
  // 지팡이 길이 프리셋 (cm) — 바닥 기준선 초기값 계산용
  uint8_t   caneLengthCm = 120;
  // 첫 사용 연습 모드 완료 여부 (PRD §8)
  bool      practiceDone = false;
};

namespace settings {

// 플래시에서 읽는다. 파일이 없거나 버전·CRC가 맞지 않으면 기본값을 쓴다.
// 반환: 플래시 값을 정상적으로 읽었으면 true
bool load(Settings& out);
bool save(const Settings& s);
// 값 범위를 강제한다 (잘못된 값이 저장돼도 안전하게)
void sanitize(Settings& s);
// 지팡이 길이·센서 기하로 계산한 바닥 기준선 초기값 (mm)
float floorBaselineInitMm(const Settings& s);

}  // namespace settings
