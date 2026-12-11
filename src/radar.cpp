#include "radar.h"
#include "config.h"
#include <Servo.h>

// 스캔 상태
enum ScanState : byte { S_MOVE, S_WAIT, S_PING };

static Servo servo;
static RadarMode mode = MODE_SCAN;
static ScanState state = S_MOVE;
static int a0 = SCAN_MIN, a1 = SCAN_MAX, step = SCAN_STEP_DEFAULT;
static int angle = SERVO_HOME;
static int dir = 1;                     // +1 : 각도 증가, -1 : 감소
static unsigned long t_mark = 0;
static float sound_c = 343.5;           // 20℃ 음속
static bool attached = false;
static unsigned long t_moved = 0;       // 마지막으로 서보 각도를 쓴 시각

/*
  서보 떨림 방지
  Servo 라이브러리는 Timer1 인터럽트로 20ms 마다 펄스를 만든다. NeoPixel show()(약 0.6ms)와
  DHT22 읽기(약 5ms)가 인터럽트를 막으면 펄스 폭이 틀어져 서보가 떤다.
  -> 멈춰 있을 때(AIM, STOP)는 자리를 잡은 뒤 신호를 끊고(detach), 움직일 때 다시 붙인다(attach).
*/
static void servo_go(int a) {
  servo.write(a);                       // attach 전에 써 두면 첫 펄스부터 이 각도
  if (!attached) {
    servo.attach(SERVO_PIN);
    attached = true;
  }
  t_moved = millis();
}

static void servo_release_if_idle() {
  if (attached && millis() - t_moved >= HOLD_DETACH_MS) {
    servo.detach();
    attached = false;
  }
}

void radar_init() {
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  servo_go(SERVO_HOME);                 // attach 전에 위치부터 (켜질 때 튀는 것 줄임)
  angle = SERVO_HOME;
  state = S_MOVE;
  t_mark = millis();
}

// 초음파 한 번 측정 -> cm x 10, 실패하면 -1
static int measure_d10() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);                // 10µs 이상 HIGH 펄스 (9차시)
  digitalWrite(TRIG_PIN, LOW);
  // 서보, 부저 인터럽트가 끼어들어도 정확하도록 micros() 로 재는 pulseInLong
  unsigned long t = pulseInLong(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (t == 0) {
    return -1;
  }
  long d10 = (long)(t * sound_c / 2000.0);
  if (d10 < DIST_MIN_CM * 10L || d10 > DIST_MAX_CM * 10L) {
    return -1;
  }
  return (int)d10;
}

bool radar_update(RadarPoint* out) {
  unsigned long now = millis();
  switch (mode) {
    case MODE_STOP:
      servo_release_if_idle();
      return false;

    case MODE_AIM:
      servo_release_if_idle();
      if (now - t_mark < AIM_MS) {
        return false;
      }
      t_mark = now;
      out->angle = angle;
      out->d10 = measure_d10();
      return true;

    case MODE_SCAN:
      switch (state) {
        case S_MOVE:
          servo_go(angle);
          t_mark = now;
          state = S_WAIT;
          return false;

        case S_WAIT:
          if (now - t_mark >= SETTLE_MS) {
            state = S_PING;
          }
          return false;

        case S_PING:
          out->angle = angle;
          out->d10 = measure_d10();
          // 다음 각도 : 끝에 닿으면 방향을 바꾼다 (왕복)
          if (angle + dir * step > a1 || angle + dir * step < a0) {
            dir = -dir;
          }
          angle = angle + dir * step;
          angle = constrain(angle, a0, a1);
          state = S_MOVE;
          return true;
      }
  }
  return false;
}

bool radar_set_sector(int s0, int s1, int st) {
  if (s0 < SCAN_MIN || s1 > SCAN_MAX || s0 >= s1 || st < 1 || st > 30) {
    return false;
  }
  if ((s1 - s0) / st + 1 > MAX_POINTS) {
    return false;                       // 기억할 칸보다 지점이 많음
  }
  a0 = s0;
  a1 = s0 + ((s1 - s0) / st) * st;      // step 배수로 맞춤
  step = st;
  angle = a0;
  dir = 1;
  mode = MODE_SCAN;
  state = S_MOVE;
  return true;
}

void radar_aim(int a) {
  angle = constrain(a, SCAN_MIN, SCAN_MAX);
  servo_go(angle);
  mode = MODE_AIM;
  t_mark = millis();                    // 서보가 돌 시간을 한 번 줌
}

void radar_run() {
  angle = constrain(angle, a0, a1);
  angle = a0 + ((angle - a0) / step) * step;
  mode = MODE_SCAN;
  state = S_MOVE;
}

void radar_stop() {
  mode = MODE_STOP;
  t_moved = millis();                   // 지금부터 HOLD_DETACH_MS 뒤 신호 끊음
}

void radar_set_sound_speed(float c) {
  sound_c = c;
}

RadarMode radar_mode() { return mode; }
int radar_angle() { return angle; }
int radar_a0() { return a0; }
int radar_a1() { return a1; }
int radar_step() { return step; }
int radar_points() { return (a1 - a0) / step + 1; }

int radar_index(int a) {
  if (a < a0 || a > a1 || (a - a0) % step != 0) {
    return -1;
  }
  int i = (a - a0) / step;
  return (i < MAX_POINTS) ? i : -1;
}
