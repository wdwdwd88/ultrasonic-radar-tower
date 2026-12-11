#include "env.h"
#include "config.h"
#include <DHT.h>

static DHT dht(DHT_PIN, DHT22);
static Env e = {200, 0, false, 0, false};
static unsigned long t_dht = 0;
static unsigned long t_cds = 0;
static bool night_flag = false;

void env_init() {
  dht.begin();
  e.cds = analogRead(CDS_PIN);
  e.night = (e.cds < DARK_TH);
  t_dht = millis();
}

bool env_update() {
  // 조도 : 100ms 마다, 4번 평균
  if (millis() - t_cds >= 100) {
    t_cds = millis();
    int sum = 0;
    for (uint8_t i = 0; i < 4; i++) sum += analogRead(CDS_PIN);
    e.cds = sum / 4;
    bool was = e.night;
    if (!e.night && e.cds < DARK_TH) e.night = true;
    if (e.night && e.cds > LIGHT_TH) e.night = false;
    if (was != e.night) night_flag = true;
  }
  // 온습도 : 2초 마다
  if (millis() - t_dht < DHT_MS) {
    return false;
  }
  t_dht = millis();
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (isnan(t) || isnan(h)) {
    e.ok = false;               // 지난 값 유지
  } else {
    e.ok = true;
    e.t10 = (int)(t * 10 + (t >= 0 ? 0.5 : -0.5));
    e.h10 = (int)(h * 10 + 0.5);
  }
  return true;
}

bool env_night_changed() {
  bool f = night_flag;
  night_flag = false;
  return f;
}

const Env& env_get() {
  return e;
}

float env_sound_speed(bool compensate) {
  float t = compensate ? e.t10 / 10.0 : 20.0;
  return 331.5 + 0.6 * t;
}
