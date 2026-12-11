#include "display.h"
#include "config.h"
#include <Adafruit_NeoPixel.h>

static Adafruit_NeoPixel ring(RING_COUNT, NEO_PIN, NEO_GRBW + NEO_KHZ800);
static uint8_t ofs = 0;
static int8_t dir = 1;
static uint32_t shown[RING_COUNT];      // 마지막으로 보낸 색 (바뀐 게 없으면 show() 생략)
static bool shown_valid = false;

// 바뀐 칸이 있을 때만 show() : show() 는 약 0.6ms 인터럽트를 막아 서보 펄스를 흔든다
static void show_if_changed() {
  bool changed = !shown_valid;
  for (int i = 0; i < RING_COUNT; i++) {
    uint32_t c = ring.getPixelColor(i);
    if (c != shown[i]) {
      shown[i] = c;
      changed = true;
    }
  }
  if (changed) {
    ring.show();
    shown_valid = true;
  }
}

// 앞쪽 k 번째 칸 (0~8) 또는 게이지 g 번째 칸 (0~6) 의 실제 LED 번호
static int pix(int k) {
  int p = (ofs + dir * k) % RING_COUNT;
  return (p < 0) ? p + RING_COUNT : p;
}

static int bin_of(int angle) {          // 각도 -> 앞쪽 칸 (22.5도 간격, 반올림)
  return constrain((angle * 2 + 22) / 45, 0, RING_FRONT - 1);
}

void display_init(uint8_t ring_ofs, int8_t ring_dir) {
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(LED_PINS[i], OUTPUT);
    digitalWrite(LED_PINS[i], LED_OFF);
  }
  ring.begin();
  ring.setBrightness(RING_BRIGHT);
  ring.clear();
  ring.show();
  display_set_ring(ring_ofs, ring_dir);
}

void display_set_ring(uint8_t ring_ofs, int8_t ring_dir) {
  ofs = ring_ofs % RING_COUNT;
  dir = (ring_dir < 0) ? -1 : 1;
}

void display_leds(bool armed, Level level) {
  bool blink = (millis() / 125) % 2;      // 4Hz
  digitalWrite(LED_PINS[0], armed ? LED_ON : LED_OFF);
  digitalWrite(LED_PINS[1], (armed && level >= LV_CAUTION) ? LED_ON : LED_OFF);
  digitalWrite(LED_PINS[2], (armed && level == LV_ALERT && blink) ? LED_ON : LED_OFF);
}

void display_update(const View& v, int (*index_to_angle)(int), int points) {
  // 바탕색 : 경계 중 파랑, 감시만(해제) 흰색, 밤이면 보라
  uint32_t bg = v.armed ? ring.Color(0, 0, 10, 0) : ring.Color(0, 0, 0, 6);
  if (v.night) bg = ring.Color(6, 0, 10, 0);
  for (int i = 0; i < RING_COUNT; i++) ring.setPixelColor(i, bg);

  // 앞쪽 9칸 : 칸마다 가장 가까운 물체
  int near_bin[RING_FRONT];
  for (int k = 0; k < RING_FRONT; k++) near_bin[k] = -1;
  for (int i = 0; i < points; i++) {
    int d = threat_get(i);
    if (d <= 0) continue;
    int k = bin_of(index_to_angle(i));
    if (near_bin[k] < 0 || d < near_bin[k]) near_bin[k] = d;
  }
  long limit = (long)v.range_cm * 10;
  for (int k = 0; k < RING_FRONT; k++) {
    int d = near_bin[k];
    if (d > 0 && d <= limit) {
      uint8_t r = 60 + (uint8_t)(195L * (limit - d) / limit);   // 가까울수록 밝게
      ring.setPixelColor(pix(k), ring.Color(r, 0, 0, 0));
    } else if (d > 0) {
      ring.setPixelColor(pix(k), ring.Color(18, 7, 0, 0));      // 반경 밖 물체
    }
  }
  // 레이더가 지금 보는 방향 (물체 표시를 덮지 않게 빈 칸일 때만 초록)
  int kb = bin_of(v.beam_angle);
  if (near_bin[kb] <= 0 || near_bin[kb] > limit) {
    ring.setPixelColor(pix(kb), ring.Color(0, 90, 0, 0));
  }

  // 뒤쪽 7칸 게이지
  if (v.near_d10 > 0 && v.near_d10 <= limit) {
    int lit = (int)((RING_GAUGE * (limit - v.near_d10) + limit - 1) / limit);
    if (lit < 1) lit = 1;
    uint32_t c = (v.level == LV_ALERT) ? ring.Color(255, 0, 0, 0) : ring.Color(200, 90, 0, 0);
    for (int g = 0; g < lit && g < RING_GAUGE; g++) {
      ring.setPixelColor(pix(RING_FRONT + g), c);
    }
  }
  show_if_changed();   // 보낼 때 약 0.6ms 동안 인터럽트가 막힘 (16칸 x 32비트 x 1.25µs)
}

void display_boot_animation() {
  for (int i = 0; i < RING_COUNT; i++) {
    ring.clear();
    ring.setPixelColor(pix(i), ring.Color(0, 120, 0, 0));
    ring.show();
    delay(25);
  }
  ring.clear();
  ring.show();
}
