#include "store.h"
#include <EEPROM.h>

static const uint8_t MAGIC = 0x52;
static Settings s = {0, 1};
static LogItem items[LOG_SIZE];
static uint8_t head = 0;   // 다음에 쓸 칸
static uint8_t count = 0;

void store_init() {
  if (EEPROM.read(0) != MAGIC) {
    EEPROM.update(1, 0);
    EEPROM.update(2, 0);
    EEPROM.update(0, MAGIC);
  }
  s.ring_ofs = EEPROM.read(1) % 16;
  s.ring_dir = (EEPROM.read(2) == 1) ? -1 : 1;
}

const Settings& store_settings() {
  return s;
}

void store_set_ring(uint8_t ofs, int8_t dir) {
  s.ring_ofs = ofs % 16;
  s.ring_dir = (dir < 0) ? -1 : 1;
  EEPROM.update(1, s.ring_ofs);              // 값이 같으면 쓰지 않음 (수명 보호)
  EEPROM.update(2, s.ring_dir < 0 ? 1 : 0);
}

void log_add(uint8_t level, int angle, int d10) {
  items[head].sec = millis() / 1000;
  items[head].level = level;
  items[head].angle = angle;
  items[head].d10 = d10;
  head = (head + 1) % LOG_SIZE;
  if (count < LOG_SIZE) count++;
}

uint8_t log_count() {
  return count;
}

const LogItem& log_get(uint8_t i) {
  uint8_t first = (head + LOG_SIZE - count) % LOG_SIZE;
  return items[(first + i) % LOG_SIZE];
}

void log_clear() {
  head = 0;
  count = 0;
}
