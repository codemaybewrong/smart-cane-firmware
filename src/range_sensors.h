// ToF 거리 센서 계층 (PRD §4.1, FR-1.1, FR-2.1, FR-6.3)
// U172(VL53L1X)와 U010(VL53L0X)은 둘 다 0x29라서 PaHub(PCA9548) 채널로 분리해 읽는다.
#pragma once

#include <Arduino.h>

enum class RangeStatus : uint8_t {
  NoData,       // 아직 새 측정값 없음 (정상)
  Valid,        // 유효 거리
  OutOfRange,   // 측정 범위 밖 (전방: 장애물 없음 / 바닥: 낙차 후보)
  Error,        // I2C 통신 실패
};

struct RangeReading {
  RangeStatus status;
  uint16_t mm;
  RangeReading(RangeStatus s = RangeStatus::NoData, uint16_t m = 0) : status(s), mm(m) {}
};

namespace pahub {
bool present();
bool select(uint8_t channel);
void disableAll();
}  // namespace pahub

namespace ranging {

// I2C 시작 + 두 센서 초기화. 각 센서 검출 여부를 반환값 대신 frontOnline()/floorOnline()으로 확인
void begin();
bool frontOnline();
bool floorOnline();

// 연속 측정 시작 / 정지 (저전력·전원 끄기 전 정지)
void start();
void stop();

// 비차단 읽기: 새 데이터가 없으면 NoData. 연속 실패가 SENSOR_FAIL_LIMIT를 넘거나
// 새 데이터가 SENSOR_STALL_MS 동안 없으면 오프라인 처리
RangeReading readFront();
RangeReading readFloor();

// 오프라인이 된 센서를 다시 초기화해 본다 (케이블 재연결 대응). 성공하면 true
bool retryFront();
bool retryFloor();

}  // namespace ranging
