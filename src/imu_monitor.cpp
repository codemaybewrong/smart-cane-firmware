#include "imu_monitor.h"

#include <LSM6DS3.h>
#include <math.h>

#include "config.h"

#ifndef TARGET_SEEED_XIAO_NRF52840_SENSE
// Seeed 보드 variant.h가 정의한다. 없으면 LSM6DS3 라이브러리가 내장 IMU 버스(Wire1) 대신 외부 버스를 쓴다
#error "보드를 Seeed XIAO nRF52840 Sense 로 선택하세요 (TARGET_SEEED_XIAO_NRF52840_SENSE 미정의)"
#endif

namespace {

LSM6DS3 sensor(I2C_MODE, IMU_ADDR);
bool ok = false;
bool lowPower = false;

float lpAxis[3] = {0, 0, 1};   // 저역 통과한 가속도 (g)
float prevMag = 1.0f;
float angleDeg = 0.0f;

bool walking = false;
uint32_t postureSinceMs = 0;   // 현재 판정과 다른 자세가 시작된 시각
bool pendingPosture = false;
uint32_t lastMotion = 0;

uint8_t savedCtrl1 = 0;
uint8_t savedCtrl2 = 0;

constexpr float LP_ALPHA = 0.2f;
constexpr float RAD2DEG = 180.0f / static_cast<float>(M_PI);

}  // namespace

namespace imu {

bool begin() {
  // 전력 절약: 104Hz면 20Hz 루프에 충분하다
  sensor.settings.accelSampleRate = 104;
  sensor.settings.accelRange = 4;
  sensor.settings.gyroSampleRate = 104;
  sensor.settings.gyroRange = 500;
  ok = sensor.begin() == IMU_SUCCESS;
  lastMotion = millis();
  return ok;
}

bool online() { return ok; }

void update(uint32_t nowMs) {
  if (!ok) {
    // IMU가 없으면 자세 판정을 할 수 없으므로 항상 보행 중으로 간주 (감지를 끄는 것보다 안전)
    walking = true;
    lastMotion = nowMs;
    return;
  }

  const float a[3] = {sensor.readFloatAccelX(), sensor.readFloatAccelY(), sensor.readFloatAccelZ()};
  for (int i = 0; i < 3; ++i) lpAxis[i] += LP_ALPHA * (a[i] - lpAxis[i]);

  // ── 움직임 ──
  const float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  bool moving = fabsf(mag - prevMag) > MOTION_ACCEL_DELTA_G;
  prevMag = mag;
  if (!lowPower) {
    const float gx = sensor.readFloatGyroX(), gy = sensor.readFloatGyroY(), gz = sensor.readFloatGyroZ();
    moving = moving || sqrtf(gx * gx + gy * gy + gz * gz) > MOTION_GYRO_DPS;
  }
  if (moving) lastMotion = nowMs;

  // ── 자세: 샤프트 축과 중력의 관계로 지면 대비 각도 계산 ──
  const float lpMag = sqrtf(lpAxis[0] * lpAxis[0] + lpAxis[1] * lpAxis[1] + lpAxis[2] * lpAxis[2]);
  if (lpMag > 0.3f) {
    float s = IMU_SHAFT_SIGN * lpAxis[IMU_SHAFT_AXIS] / lpMag;
    s = constrain(s, -1.0f, 1.0f);
    angleDeg = asinf(s) * RAD2DEG;   // +90 = 손잡이가 위로 수직, 0 = 수평
  }
  const bool inRange = angleDeg >= WALK_ANGLE_MIN_DEG && angleDeg <= WALK_ANGLE_MAX_DEG;

  if (inRange == walking) {
    pendingPosture = false;
  } else if (!pendingPosture) {
    pendingPosture = true;
    postureSinceMs = nowMs;
  } else if (nowMs - postureSinceMs >= POSTURE_CONFIRM_MS) {
    walking = inRange;
    pendingPosture = false;
  }
}

bool walkingPosture() { return walking; }
uint32_t lastMotionMs() { return lastMotion; }
float shaftAngleDeg() { return angleDeg; }

void setLowPower(bool on) {
  if (!ok || on == lowPower) return;
  if (on) {
    sensor.readRegister(&savedCtrl1, LSM6DS3_ACC_GYRO_CTRL1_XL);
    sensor.readRegister(&savedCtrl2, LSM6DS3_ACC_GYRO_CTRL2_G);
    // ODR_XL = 26Hz(0b0010), 측정 범위 비트는 유지 / 자이로 power-down
    sensor.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, static_cast<uint8_t>((savedCtrl1 & 0x0F) | 0x20));
    sensor.writeRegister(LSM6DS3_ACC_GYRO_CTRL2_G, 0x00);
  } else {
    sensor.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, savedCtrl1);
    sensor.writeRegister(LSM6DS3_ACC_GYRO_CTRL2_G, savedCtrl2);
  }
  lowPower = on;
}

void powerOff() {
#ifdef PIN_LSM6DS3TR_C_POWER
  digitalWrite(PIN_LSM6DS3TR_C_POWER, LOW);
#endif
  ok = false;
}

}  // namespace imu
