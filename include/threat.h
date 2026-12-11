/*
  threat.h - 거리 지도와 경계 단계 판단

  각도마다 마지막 거리를 기억해 두고(거리 지도), 감시 반경 안에 들어온 지점을 센다.
    반경 안 지점이 CONFIRM_HITS 개 미만  -> 0 안전 (잡음 한 번은 무시)
    반경 안에 있음                       -> 1 주의
    반경의 절반보다 가까움               -> 2 경보
*/
#pragma once
#include <Arduino.h>

enum Level : uint8_t { LV_CLEAR = 0, LV_CAUTION = 1, LV_ALERT = 2 };

struct Threat {
  Level level;
  uint8_t hits;      // 반경 안 지점 수
  int angle;         // 가장 가까운 물체 각도 (없으면 -1)
  int d10;           // 가장 가까운 물체 거리 cm x 10 (없으면 -1)
};

void threat_reset();                          // 스캔 범위가 바뀌면 지도를 지움
void threat_store(int index, int d10);        // index 칸에 측정값 기록
int threat_get(int index);                    // 기록된 값 (-1 = 없음)
Threat threat_eval(int range_cm, int (*index_to_angle)(int), int points);
