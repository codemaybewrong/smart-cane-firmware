// 내장 IMU(LSM6DS3TR-C)로 보행 자세(FR-1.4)와 움직임(FR-5.4)을 판정한다
#pragma once

#include <Arduino.h>

namespace imu {

bool begin();
bool online();

// 50ms마다 호출. 가속도·자이로를 읽어 자세와 움직임 상태를 갱신한다
void update(uint32_t nowMs);

// 지팡이를 보행 각도(지면 기준 WALK_ANGLE_MIN~MAX)로 들고 있는지 (디바운스 적용)
bool walkingPosture();
// 마지막으로 움직임이 감지된 시각 (millis)
uint32_t lastMotionMs();
// 샤프트가 지면과 이루는 각도 (deg, 디버그용)
float shaftAngleDeg();

// 저전력 모드: 자이로 끄고 가속도 26Hz. 움직임 판정은 가속도 변화로만 한다
void setLowPower(bool on);
// 전원 끄기 전: IMU 전원 차단
void powerOff();

}  // namespace imu
