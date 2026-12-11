/*
  env.h - 기상 관측 : DHT22 온습도 + 조도센서(주야)

  온도로 음속을 보정한다 : c = 331.5 + 0.6 x T  [m/s]
    0℃ 331.5 m/s, 30℃ 349.5 m/s -> 2m 거리에서 약 10cm 차이
  DHT22 읽기에 실패하면 마지막 값(처음엔 20℃)을 계속 쓴다.
  조도는 히스테리시스 (DARK_TH 아래로 내려가면 밤, LIGHT_TH 위로 올라가면 낮)
*/
#pragma once
#include <Arduino.h>

struct Env {
  int t10;        // 온도 x 10
  int h10;        // 습도 x 10
  bool ok;        // 마지막 DHT 읽기 성공 여부
  int cds;        // 조도 ADC 0 ~ 1023
  bool night;
};

void env_init();
bool env_update();            // 온습도를 새로 읽었으면 true
bool env_night_changed();     // 주야가 바뀌었으면 true (한 번만)
const Env& env_get();
float env_sound_speed(bool compensate);  // m/s (보정 끄면 20℃ 고정값)
