/*
  display.h - NeoPixel 링 (데크에 수평) 과 LED 3개

  링 16칸
    앞쪽 반원 9칸 : 서보 0, 22.5, ..., 180 도 방향. 물체가 있으면 빨강(가까울수록 밝게),
                    반경 밖 물체는 흐린 주황, 지금 레이더가 보는 방향은 초록
    뒤쪽 반원 7칸 : 가장 가까운 물체 거리 게이지 (가까울수록 많이 켜짐)
  링의 0번 LED 위치와 방향은 조립에 따라 다르므로 ring_ofs, ring_dir 로 맞춘다 (EEPROM 저장)

  LED : D10 경계 켜짐, D11 주의, D12 경보(깜빡임)
*/
#pragma once
#include <Arduino.h>
#include "threat.h"

struct View {
  bool armed;
  bool night;
  Level level;
  int range_cm;        // 지금 적용 중인 감시 반경
  int beam_angle;      // 레이더가 보는 각도
  int near_d10;        // 가장 가까운 물체 (없으면 -1)
};

void display_init(uint8_t ring_ofs, int8_t ring_dir);
void display_set_ring(uint8_t ring_ofs, int8_t ring_dir);
void display_update(const View& v, int (*index_to_angle)(int), int points);
void display_leds(bool armed, Level level);
void display_boot_animation();
