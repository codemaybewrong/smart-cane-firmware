#include "serial_cli.h"

#include <Arduino.h>

namespace {

char line[64];
uint8_t len = 0;
bool logOn = false;

struct Field {
  const char* key;
  const char* help;
  uint16_t Settings::*u16;
  uint8_t Settings::*u8;
};

const Field FIELDS[] = {
    {"front_aware",   "전방 인지 거리 mm",   &Settings::frontAwareMm,   nullptr},
    {"front_caution", "전방 주의 거리 mm",   &Settings::frontCautionMm, nullptr},
    {"front_danger",  "전방 위험 거리 mm",   &Settings::frontDangerMm,  nullptr},
    {"drop",          "낙차 임계값 mm",      &Settings::dropMm,         nullptr},
    {"step",          "단차 임계값 mm",      &Settings::stepMm,         nullptr},
    {"vibe",          "진동 세기 1~3",       nullptr,                   &Settings::vibeLevel},
    {"cane_cm",       "지팡이 길이 cm",      nullptr,                   &Settings::caneLengthCm},
};

void printSettings(const Settings& c) {
  for (const Field& f : FIELDS) {
    Serial.printf("  %-14s %5u  (%s)\n", f.key,
                  f.u16 ? static_cast<unsigned>(c.*(f.u16)) : static_cast<unsigned>(c.*(f.u8)), f.help);
  }
  Serial.printf("  %-14s %5u  (1=진동+부저 2=진동만 3=부저만)\n", "mode",
                static_cast<unsigned>(c.alertMode) + 1);
}

void handle(char* cmd, Settings& cfg, const CliHooks& hooks) {
  char* tok = strtok(cmd, " ");
  if (!tok) return;

  if (!strcmp(tok, "help")) {
    Serial.println("help | show | set <key> <value> | save | defaults | practice | log on|off");
  } else if (!strcmp(tok, "show")) {
    printSettings(cfg);
    hooks.printStatus();
  } else if (!strcmp(tok, "set")) {
    const char* key = strtok(nullptr, " ");
    const char* val = strtok(nullptr, " ");
    if (!key || !val) { Serial.println("사용법: set <key> <value>"); return; }
    const long v = strtol(val, nullptr, 10);
    bool found = false;
    if (!strcmp(key, "mode")) {
      cfg.alertMode = static_cast<AlertMode>(constrain(v, 1, ALERT_MODE_COUNT) - 1);
      found = true;
    }
    for (const Field& f : FIELDS) {
      if (strcmp(key, f.key)) continue;
      if (f.u16) cfg.*(f.u16) = static_cast<uint16_t>(constrain(v, 0, 65535));
      else cfg.*(f.u8) = static_cast<uint8_t>(constrain(v, 0, 255));
      found = true;
    }
    if (!found) { Serial.println("알 수 없는 키"); return; }
    settings::sanitize(cfg);
    hooks.onSettingsChanged();
    printSettings(cfg);
    Serial.println("(save 로 플래시에 저장)");
  } else if (!strcmp(tok, "save")) {
    Serial.println(settings::save(cfg) ? "저장됨" : "저장 실패");
  } else if (!strcmp(tok, "defaults")) {
    const bool practiceDone = cfg.practiceDone;
    cfg = Settings{};
    cfg.practiceDone = practiceDone;
    hooks.onSettingsChanged();
    printSettings(cfg);
  } else if (!strcmp(tok, "practice")) {
    hooks.onPractice();
  } else if (!strcmp(tok, "log")) {
    const char* arg = strtok(nullptr, " ");
    logOn = arg && !strcmp(arg, "on");
  } else {
    Serial.println("알 수 없는 명령 (help)");
  }
}

}  // namespace

namespace cli {

void begin() { Serial.begin(115200); }   // USB CDC: 연결을 기다리지 않는다

bool logEnabled() { return logOn; }

void poll(Settings& cfg, const CliHooks& hooks) {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      line[len] = '\0';
      handle(line, cfg, hooks);
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
    }
  }
}

}  // namespace cli
