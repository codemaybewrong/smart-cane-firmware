#include "settings.h"

#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include <math.h>

#include "config.h"

using namespace Adafruit_LittleFS_Namespace;

namespace {

constexpr const char* SETTINGS_PATH = "/cane_cfg.bin";
constexpr uint16_t SETTINGS_MAGIC   = 0xCA9E;
constexpr uint8_t  SETTINGS_VERSION = 1;

struct __attribute__((packed)) Header {
  uint16_t magic;
  uint8_t  version;
  uint8_t  size;
  uint32_t crc;
};

uint32_t crc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

bool fsReady() {
  static bool ok = false;
  if (!ok) ok = InternalFS.begin();
  return ok;
}

template <typename T>
T clampVal(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace

namespace settings {

void sanitize(Settings& s) {
  s.frontDangerMm  = clampVal<uint16_t>(s.frontDangerMm, 200, 3000);
  s.frontCautionMm = clampVal<uint16_t>(s.frontCautionMm, s.frontDangerMm + 100, 3500);
  s.frontAwareMm   = clampVal<uint16_t>(s.frontAwareMm, s.frontCautionMm + 100, 4000);
  s.dropMm         = clampVal<uint16_t>(s.dropMm, 50, 500);
  s.stepMm         = clampVal<uint16_t>(s.stepMm, 50, 500);
  if (static_cast<uint8_t>(s.alertMode) >= ALERT_MODE_COUNT) s.alertMode = AlertMode::VibeAndBuzzer;
  s.vibeLevel      = clampVal<uint8_t>(s.vibeLevel, 1, 3);
  s.caneLengthCm   = clampVal<uint8_t>(s.caneLengthCm, 90, 150);
}

bool load(Settings& out) {
  out = Settings{};
  if (!fsReady()) return false;

  File f(InternalFS);
  if (!f.open(SETTINGS_PATH, FILE_O_READ)) return false;

  Header h{};
  Settings tmp{};
  const bool readOk = f.read(&h, sizeof(h)) == sizeof(h) &&
                      f.read(&tmp, sizeof(tmp)) == sizeof(tmp);
  f.close();

  if (!readOk || h.magic != SETTINGS_MAGIC || h.version != SETTINGS_VERSION ||
      h.size != sizeof(Settings) ||
      h.crc != crc32(reinterpret_cast<const uint8_t*>(&tmp), sizeof(tmp))) {
    return false;
  }
  sanitize(tmp);
  out = tmp;
  return true;
}

bool save(const Settings& s) {
  if (!fsReady()) return false;

  Header h{SETTINGS_MAGIC, SETTINGS_VERSION, static_cast<uint8_t>(sizeof(Settings)),
           crc32(reinterpret_cast<const uint8_t*>(&s), sizeof(s))};

  InternalFS.remove(SETTINGS_PATH);
  File f(InternalFS);
  if (!f.open(SETTINGS_PATH, FILE_O_WRITE)) return false;
  const bool ok = f.write(reinterpret_cast<const uint8_t*>(&h), sizeof(h)) == sizeof(h) &&
                  f.write(reinterpret_cast<const uint8_t*>(&s), sizeof(s)) == sizeof(s);
  f.close();
  return ok;
}

float floorBaselineInitMm(const Settings& s) {
  constexpr float DEG = static_cast<float>(M_PI) / 180.0f;
#ifdef FLOOR_SENSOR_IN_BOX
  const float alongShaft = s.caneLengthCm * 10.0f - BOX_FROM_GRIP_MM;
#else
  (void)s;
  const float alongShaft = FLOOR_SENSOR_FROM_TIP_MM;
#endif
  // 센서 높이 = 샤프트 길이 × sin(파지 각도), 빔 거리 = 높이 / sin(빔 하향 각도)
  const float height = alongShaft * sinf(CANE_HOLD_ANGLE_DEG * DEG);
  return height / sinf(FLOOR_BEAM_ANGLE_DEG * DEG);
}

}  // namespace settings
