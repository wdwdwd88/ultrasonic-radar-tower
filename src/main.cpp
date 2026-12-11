/*
  초음파 레이더 관제탑 - 메인

  동작
    서보가 초음파 센서를 0~180도 왕복시키며 각도마다 거리를 잰다 (레이더 스캔).
    거리는 DHT22 온도로 음속을 보정해 계산하고, 측정할 때마다 PC 로 보낸다.
    감시 반경(가변저항 또는 PC) 안에 물체가 들어오면 경계 단계를 올린다.
      0 안전 / 1 주의 (반경 안) / 2 경보 (반경 절반 안)
    경계 중(SW1)일 때만 경보 출력 : 부저(가까울수록 빠르게), 경광등 모터(PWM), LED, 장애등 릴레이
    밤(조도센서)에는 감시 반경을 1.5배로 넓히고 항공 장애등을 켠다.
    링(데크에 수평)은 물체가 있는 방향을 실제 방향 그대로 보여 준다.

  기법
    인터럽트 : INT0/INT1 (스위치, 레지스터 직접 설정), Timer2 비교 일치 (부저)
    타이머   : Timer2 CTC (부저 주파수), Timer1 (Servo 라이브러리), millis() 일정 관리
    PWM      : D5 경광등 모터 속도 (TB6612FNG)
    ADC      : A0 감시 반경, A1 조도
    UART     : PC 와 양방향 (link.cpp, docs/protocol.md)

  loop 는 막히지 않는다 (delay 없음). 각 모듈이 millis() 로 자기 차례를 판단한다.
  오래 막히는 곳 : 초음파 측정 최대 20ms, DHT22 읽기 약 5ms (2초에 한 번)
*/
#include <Arduino.h>
#include "config.h"
#include "buzzer.h"
#include "link.h"
#include "radar.h"
#include "threat.h"
#include "display.h"
#include "env.h"
#include "store.h"

/* =====================================================================
 * 스위치 : 외부 인터럽트 INT0 (D2), INT1 (D3)  - 3차시
 * ISR 은 깃발만 세우고, 실제 동작은 loop 에서 한다.
 * ===================================================================*/
volatile uint8_t sw_flags = 0; // bit0 = SW1, bit1 = SW2
volatile unsigned long sw_last[2] = {0, 0};

ISR(INT0_vect) {
  unsigned long now = millis();
  if (now - sw_last[0] >= DEBOUNCE_MS) { // 채터링 무시
    sw_last[0] = now;
    sw_flags |= 0x01;
  }
}

ISR(INT1_vect) {
  unsigned long now = millis();
  if (now - sw_last[1] >= DEBOUNCE_MS) {
    sw_last[1] = now;
    sw_flags |= 0x02;
  }
}

/* =====================================================================
 * 상태
 * ===================================================================*/
bool armed = false; // 경계 중
bool muted = false; // 경보음 끔 (안전으로 돌아오면 다시 켜짐)
bool comp = true;   // 온도 보정
Threat cur = {LV_CLEAR, 0, -1, -1};
int range_pot = 100;  // 가변저항 반경 (cm)
int range_pc = 0;     // PC 가 정한 반경 (0 = 가변저항 사용)
uint8_t aim_slot = 0; // AIM 모드에서 최근 두 값을 번갈아 기록
bool relay_state = false;
unsigned long relay_t = 0;
unsigned long next_beep = 0;
unsigned long t_status = 0, t_disp = 0, t_pot = 0;

int effective_range() {
  long r = (range_pc > 0) ? range_pc : range_pot;
  if (env_get().night)
    r = r * NIGHT_BOOST_PCT / 100;
  return (int)min(r, (long)DIST_MAX_CM);
}

// 지도 칸 -> 각도
int scan_angle(int i) {
  return radar_a0() + i * radar_step();
}
int aim_angle(int) {
  return radar_angle();
}

int map_points() {
  return (radar_mode() == MODE_AIM) ? 2 : radar_points();
}
int (*map_fn())(int) {
  return (radar_mode() == MODE_AIM) ? aim_angle : scan_angle;
}

/* =====================================================================
 * 출력 장치
 * ===================================================================*/
void beacon_write(uint8_t pwm) { // TB6612 : 정회전 + PWM, 0 이면 정지
  digitalWrite(AIN1_PIN, pwm ? HIGH : LOW);
  digitalWrite(AIN2_PIN, LOW);
  analogWrite(PWMA_PIN, pwm);
}

void relay_write(bool on) {
  if (on == relay_state)
    return;
  if (millis() - relay_t < RELAY_MIN_MS)
    return; // 너무 자주 바꾸지 않음
  relay_state = on;
  relay_t = millis();
  digitalWrite(RELAY_PIN, on ? RELAY_ON : RELAY_OFF);
}

void update_outputs() {
  bool alarm = armed && cur.level != LV_CLEAR;

  // 경광등 모터 : 단계에 따라 속도 (PWM)
  uint8_t pwm = 0;
  if (alarm)
    pwm = (cur.level == LV_ALERT) ? BEACON_PWM_ALERT : BEACON_PWM_CAUTION;
  beacon_write(pwm);

  // 장애등 릴레이 : 밤이거나 경보 단계
  relay_write(env_get().night || (armed && cur.level == LV_ALERT));

  // 부저 : 가까울수록 빠르게 (주차 경보기처럼)
  if (alarm && !muted && millis() >= next_beep) {
    long limit = (long)effective_range() * 10;
    long d = constrain((long)cur.d10, 0L, limit);
    unsigned long gap = 120 + (unsigned long)(780L * d / limit);
    if (cur.level == LV_ALERT) {
      buzzer_tone(2600, 60);
    } else {
      buzzer_tone(1800, 40);
    }
    next_beep = millis() + gap;
  }
  display_leds(armed, cur.level);
}

/* =====================================================================
 * 보고
 * ===================================================================*/
void send_status() {
  link_sendf("ST,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d", armed, cur.level, effective_range(),
             range_pc > 0 ? 1 : 0, env_get().night, comp, (int)radar_mode(), radar_angle(),
             radar_a0(), radar_a1(), radar_step(), muted);
}

void send_env() {
  const Env& e = env_get();
  int c10 = (int)(env_sound_speed(comp) * 10 + 0.5);
  link_sendf("ENV,%d,%d,%d,%d,%d,%d", e.t10, e.h10, c10, e.cds, e.night, e.ok);
}

void send_log() {
  for (uint8_t i = 0; i < log_count(); i++) {
    const LogItem& it = log_get(i);
    link_sendf("LOG,%u,%lu,%u,%d,%d", i, it.sec, it.level, it.angle, it.d10);
  }
  link_sendf("LOGEND,%u,%lu", log_count(), millis() / 1000);
}

void set_armed(bool on) {
  armed = on;
  muted = false;
  link_sendf("EV,ARM,%d", armed);
  buzzer_tone(on ? 2200 : 1200, 80);
}

/* =====================================================================
 * 측정 결과 처리
 * ===================================================================*/
void on_point(const RadarPoint& p) {
  if (radar_mode() == MODE_AIM) {
    threat_store(aim_slot, p.d10);
    aim_slot ^= 1;
  } else {
    threat_store(radar_index(p.angle), p.d10);
  }
  link_sendf("PT,%d,%d", p.angle, p.d10);

  Threat t = threat_eval(effective_range(), map_fn(), map_points());
  if (armed && t.level > cur.level) { // 단계가 올라감
    link_sendf("EV,ALERT,%d,%d,%d", t.level, t.angle, t.d10);
    log_add(t.level, t.angle, t.d10);
    muted = false; // 더 위험해지면 소리 다시 켬
    next_beep = 0;
  } else if (armed && t.level == LV_CLEAR && cur.level != LV_CLEAR) {
    link_sendf("EV,CLEAR");
    muted = false;
  }
  cur = t;

  // 한 방향 스캔이 끝날 때 요약
  if (radar_mode() == MODE_SCAN && (p.angle == radar_a0() || p.angle == radar_a1())) {
    link_sendf("SWP,%d,%d,%d,%d", radar_points(), cur.level, cur.angle, cur.d10);
  }
}

/* =====================================================================
 * PC 명령
 * ===================================================================*/
bool need(const Packet& p, uint8_t n) {
  if (p.argc != n) {
    link_nak(p.type, "ARG");
    return false;
  }
  return true;
}

void handle(const Packet& p) {
  const char* t = p.type;
  const long* a = p.argv;

  if (!strcmp(t, "PING")) {
    if (need(p, 0))
      link_ack(t);
  } else if (!strcmp(t, "STAT")) {
    if (need(p, 0))
      send_status();
  } else if (!strcmp(t, "ARM")) {
    if (!need(p, 1))
      return;
    if (a[0] != 0 && a[0] != 1) {
      link_nak(t, "ARG");
      return;
    }
    link_ack(t);
    set_armed(a[0] == 1);
  } else if (!strcmp(t, "MUTE")) {
    if (!need(p, 0))
      return;
    muted = true;
    buzzer_stop();
    link_ack(t);
    link_sendf("EV,MUTE");
  } else if (!strcmp(t, "RANGE")) {
    if (!need(p, 1))
      return;
    if (a[0] != 0 && (a[0] < RANGE_MIN_CM || a[0] > RANGE_PC_MAX_CM)) {
      link_nak(t, "ARG");
      return;
    }
    range_pc = (int)a[0];
    link_ack(t);
  } else if (!strcmp(t, "SCAN")) {
    if (!need(p, 3))
      return;
    if (!radar_set_sector((int)a[0], (int)a[1], (int)a[2])) {
      link_nak(t, "ARG");
      return;
    }
    threat_reset();
    link_ack(t);
  } else if (!strcmp(t, "AIM")) {
    if (!need(p, 1))
      return;
    if (a[0] < SCAN_MIN || a[0] > SCAN_MAX) {
      link_nak(t, "ARG");
      return;
    }
    radar_aim((int)a[0]);
    threat_reset();
    link_ack(t);
  } else if (!strcmp(t, "RUN")) {
    if (!need(p, 0))
      return;
    radar_run();
    threat_reset();
    link_ack(t);
  } else if (!strcmp(t, "STOP")) {
    if (!need(p, 0))
      return;
    radar_stop();
    link_ack(t);
  } else if (!strcmp(t, "COMP")) {
    if (!need(p, 1))
      return;
    if (a[0] != 0 && a[0] != 1) {
      link_nak(t, "ARG");
      return;
    }
    comp = (a[0] == 1);
    radar_set_sound_speed(env_sound_speed(comp));
    link_ack(t);
    send_env();
  } else if (!strcmp(t, "RING")) {
    if (!need(p, 2))
      return;
    if (a[0] < 0 || a[0] > 15 || (a[1] != 1 && a[1] != -1)) {
      link_nak(t, "ARG");
      return;
    }
    store_set_ring((uint8_t)a[0], (int8_t)a[1]);
    display_set_ring((uint8_t)a[0], (int8_t)a[1]);
    link_ack(t);
  } else if (!strcmp(t, "LOG")) {
    if (need(p, 0))
      send_log();
  } else if (!strcmp(t, "LOGCLR")) {
    if (!need(p, 0))
      return;
    log_clear();
    link_ack(t);
  } else {
    link_nak(t, "UNK");
  }
}

/* =====================================================================
 * 입력 처리
 * ===================================================================*/
void read_switches() {
  noInterrupts(); // ISR 과 같이 쓰는 변수는 막고 복사
  uint8_t f = sw_flags;
  sw_flags = 0;
  interrupts();

  if (f & 0x01) { // SW1 : 경계 켜기/끄기
    set_armed(!armed);
  }
  if (f & 0x02) { // SW2 : 경보음 끄기
    muted = true;
    buzzer_stop();
    link_sendf("EV,MUTE");
  }
}

void read_pot() {
  if (millis() - t_pot < POT_MS)
    return;
  t_pot = millis();
  int sum = 0;
  for (uint8_t i = 0; i < 4; i++)
    sum += analogRead(POT_PIN);
  int r = map(sum / 4, 0, 1023, RANGE_MIN_CM, RANGE_MAX_CM);
  if (abs(r - range_pot) >= 2)
    range_pot = r; // 2cm 이하 떨림 무시
}

/* =====================================================================
 * setup / loop
 * ===================================================================*/
void setup() {
  // 모터 드라이버는 대기(STBY=L) 상태로 시작, 설정이 끝나면 H (11차시)
  pinMode(STBY_PIN, OUTPUT);
  digitalWrite(STBY_PIN, LOW);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);
  pinMode(PWMA_PIN, OUTPUT);
  beacon_write(0);

  // 릴레이 : 출력으로 바꾸기 전에 OFF 값부터 (12차시)
  digitalWrite(RELAY_PIN, RELAY_OFF);
  pinMode(RELAY_PIN, OUTPUT);

  // 스위치 : 내부 풀업 + INT0/INT1 하강 에지 (눌림)
  pinMode(SW1_PIN, INPUT_PULLUP);
  pinMode(SW2_PIN, INPUT_PULLUP);
  EICRA = (1 << ISC01) | (1 << ISC11); // ISCn1 ISCn0 = 10 : 하강 에지
  EIFR = (1 << INTF0) | (1 << INTF1);  // 남은 플래그는 1 을 써서 지움
  EIMSK = (1 << INT0) | (1 << INT1);   // 허용

  store_init();
  link_init();
  buzzer_init();
  display_init(store_settings().ring_ofs, store_settings().ring_dir);
  env_init();
  threat_reset();
  radar_init(); // 서보 정면

  display_boot_animation();
  buzzer_tone(2000, 80);
  digitalWrite(STBY_PIN, HIGH); // 준비 끝 -> 모터 드라이버 동작

  link_sendf("HELLO,RADAR,10");
  send_status();
}

void loop() {
  read_switches();

  Packet pk;
  if (link_poll(&pk)) {
    handle(pk);
  }

  RadarPoint pt;
  if (radar_update(&pt)) {
    on_point(pt);
  }

  if (env_update()) {
    radar_set_sound_speed(env_sound_speed(comp));
    send_env();
  }
  if (env_night_changed()) {
    link_sendf("EV,NIGHT,%d", env_get().night);
  }
  read_pot();

  update_outputs();
  buzzer_service();

  if (millis() - t_disp >= DISPLAY_MS) {
    t_disp = millis();
    View v = {armed, env_get().night, cur.level, effective_range(), radar_angle(), cur.d10};
    display_update(v, map_fn(), map_points());
  }
  if (millis() - t_status >= STATUS_MS) {
    t_status = millis();
    send_status();
  }
}
