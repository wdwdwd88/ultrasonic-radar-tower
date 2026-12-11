#include "threat.h"
#include "config.h"

static int map_d10[MAX_POINTS];   // 각도 칸마다 마지막 거리 (cm x 10), -1 = 없음

void threat_reset() {
  for (int i = 0; i < MAX_POINTS; i++) {
    map_d10[i] = -1;
  }
}

void threat_store(int index, int d10) {
  if (index >= 0 && index < MAX_POINTS) {
    map_d10[index] = d10;
  }
}

int threat_get(int index) {
  if (index < 0 || index >= MAX_POINTS) return -1;
  return map_d10[index];
}

Threat threat_eval(int range_cm, int (*index_to_angle)(int), int points) {
  Threat t = {LV_CLEAR, 0, -1, -1};
  long limit = (long)range_cm * 10;
  int best = -1;
  for (int i = 0; i < points && i < MAX_POINTS; i++) {
    int d = map_d10[i];
    if (d > 0 && d <= limit) {
      t.hits++;
      if (best < 0 || d < map_d10[best]) {
        best = i;
      }
    }
  }
  if (t.hits >= CONFIRM_HITS && best >= 0) {
    t.d10 = map_d10[best];
    t.angle = index_to_angle(best);
    t.level = (t.d10 <= limit / 2) ? LV_ALERT : LV_CAUTION;
  }
  return t;
}
