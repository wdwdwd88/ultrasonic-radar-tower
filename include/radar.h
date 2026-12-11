/*
  radar.h - 서보 + 초음파 스캔 (상태 기계)

  SCAN : 각도 a0 ~ a1 을 step 씩 왕복하며 한 지점마다
         [서보 이동] -> [SETTLE_MS 기다림] -> [초음파 측정] 을 되풀이한다.
  AIM  : 한 각도에 멈춰 AIM_MS 마다 측정
  STOP : 서보는 그 자리, 측정 안 함

  거리 계산 (9차시) : 거리 = 음속 x 왕복 시간 / 2
    음속은 DHT22 온도로 보정 : c = 331.5 + 0.6 x 온도(℃)   [m/s]
    d(cm x 10) = t(µs) x c(m/s) / 2000
*/
#pragma once
#include <Arduino.h>

enum RadarMode : byte { MODE_SCAN, MODE_AIM, MODE_STOP };

struct RadarPoint {
  int angle;  // 서보 각도 0 ~ 180
  int d10;    // 거리 (cm x 10), 측정 범위 밖이면 -1
};

void radar_init();
bool radar_update(RadarPoint* out);      // 새 측정값이 나오면 true

bool radar_set_sector(int a0, int a1, int step); // 범위가 틀리면 false
void radar_aim(int angle);
void radar_run();                        // 스캔 재개
void radar_stop();
void radar_set_sound_speed(float c);     // m/s

RadarMode radar_mode();
int radar_angle();                       // 지금 서보 각도
int radar_a0();
int radar_a1();
int radar_step();
int radar_index(int angle);              // 각도 -> 기억 칸 번호 (0 ~ MAX_POINTS-1), 범위 밖 -1
int radar_points();                      // 지금 범위의 지점 수
