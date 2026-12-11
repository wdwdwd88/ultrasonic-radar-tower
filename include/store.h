/*
  store.h - EEPROM 설정 + 침입 기록 (RAM)

  EEPROM (전원을 꺼도 남음)
    0 : 확인 값 0x52 ('R')      -> 처음 켜면 기본값을 써 넣음
    1 : 링 0번 LED 오프셋 (0~15)
    2 : 링 방향 (0 = 시계, 1 = 반시계)
  침입 기록 : 최근 16건, RAM 순환 버퍼 (전원을 끄면 지워짐)
*/
#pragma once
#include <Arduino.h>

struct Settings {
  uint8_t ring_ofs;
  int8_t ring_dir;   // +1 / -1
};

struct LogItem {
  unsigned long sec;   // 켜진 뒤 몇 초
  uint8_t level;
  int angle;
  int d10;
};

const uint8_t LOG_SIZE = 16;

void store_init();
const Settings& store_settings();
void store_set_ring(uint8_t ofs, int8_t dir);

void log_add(uint8_t level, int angle, int d10);
uint8_t log_count();
const LogItem& log_get(uint8_t i);   // 0 = 가장 오래된 것
void log_clear();
