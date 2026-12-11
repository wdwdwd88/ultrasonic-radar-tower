/*
  config.h - 핀 배치와 설정 값 (초음파 레이더 관제탑)

  [핀 배치]
    D0, D1  UART (PC)
    D2      SW1 경계 켜기/끄기      INT0 (외부 인터럽트, 하강 에지) -> GND
    D3      SW2 경보음 끄기          INT1 (외부 인터럽트, 하강 에지) -> GND
    D4      릴레이 IN (항공 장애등)  부하: 어댑터 + -> COM -> NO -> 220Ω -> LED -> 어댑터 -
    D5      TB6612 PWMA (경광등 모터 속도)  Timer0 PWM
    D6      NeoPixel 링 DIN (전망대 데크에 수평 설치)
    D7, D8  TB6612 AIN1, AIN2 (모터 방향)
    D9      SG90 서보 (레이더 회전)  Timer1 = Servo 라이브러리
    D10~12  LED 3개 (경계 / 주의 / 경보)  핀 -> 220Ω -> LED -> GND
    D13     TB6612 STBY  (켜질 때 L, 설정이 끝나면 H)
    A0      가변저항 (감시 반경)     ADC
    A1      조도센서 (주야 판단)     ADC  5V -> CdS -> A1 -> 10kΩ -> GND (밝을수록 큰 값)
    A2      수동 부저                Timer2 비교 일치 인터럽트로 직접 토글
    A3      HC-SR04 Trig
    A4      HC-SR04 Echo
    A5      DHT22 DATA (온도 -> 음속 보정)

  [전원]
    UNO      : USB 5V
    서보, TB6612 VM, 릴레이 부하 : 5V 3A 어댑터 (GND 는 UNO 와 공통)
    470µF 커패시터 : 어댑터 5V 레일 - GND 레일 사이 (서보·모터 기동 전류 완충)

  [타이머]
    Timer0 : millis(), delay(), D5 PWM
    Timer1 : Servo 라이브러리 (D10 PWM 은 못 쓰지만 LED 는 디지털로만 씀)
    Timer2 : 부저 (CTC, 직접 설정) -> D3, D11 PWM 은 못 쓰지만 둘 다 디지털로만 씀
*/
#pragma once
#include <Arduino.h>

/* ---------- 핀 ---------- */
const uint8_t SW1_PIN = 2;      // INT0
const uint8_t SW2_PIN = 3;      // INT1
const uint8_t RELAY_PIN = 4;
const uint8_t PWMA_PIN = 5;
const uint8_t NEO_PIN = 6;
const uint8_t AIN1_PIN = 7;
const uint8_t AIN2_PIN = 8;
const uint8_t SERVO_PIN = 9;
const uint8_t LED_PINS[3] = {10, 11, 12};  // 경계, 주의, 경보
const uint8_t STBY_PIN = 13;

const uint8_t POT_PIN = A0;
const uint8_t CDS_PIN = A1;
const uint8_t BUZZER_PIN = A2;  // PC2
const uint8_t TRIG_PIN = A3;
const uint8_t ECHO_PIN = A4;
const uint8_t DHT_PIN = A5;

const uint8_t LED_ON = HIGH;    // 핀 -> 220Ω -> LED -> GND
const uint8_t LED_OFF = LOW;
const uint8_t RELAY_ON = HIGH;  // 트리거 점퍼 H
const uint8_t RELAY_OFF = LOW;

/* ---------- 통신 ---------- */
const unsigned long BAUD = 9600;     // 8N1

/* ---------- 레이더 스캔 ---------- */
const int SCAN_MIN = 0;              // 서보 각도 범위
const int SCAN_MAX = 180;
const int SCAN_STEP_DEFAULT = 5;     // 한 번에 돌리는 각도
const int MAX_POINTS = 37;           // 기억하는 지점 수 (0~180 을 5도씩)
const unsigned long SETTLE_MS = 70;  // 서보가 멈추고 메아리가 사라질 시간 (HC-SR04 는 60ms 이상 간격)
const unsigned long AIM_MS = 100;    // 한 방향 고정 측정 간격
const unsigned long ECHO_TIMEOUT_US = 20000; // 약 3.4m 왕복
const int DIST_MIN_CM = 2;           // HC-SR04 측정 범위
const int DIST_MAX_CM = 300;
const int SERVO_HOME = 90;           // 정면
const unsigned long HOLD_DETACH_MS = 400; // 고정/정지 후 이만큼 지나면 서보 신호를 끊음 (떨림 방지)

/* ---------- 감시 ---------- */
const int RANGE_MIN_CM = 20;         // 가변저항으로 정하는 감시 반경
const int RANGE_MAX_CM = 200;
const int RANGE_PC_MAX_CM = 300;     // PC 로 정할 수 있는 최대 반경
const int NIGHT_BOOST_PCT = 150;     // 밤에는 반경 1.5 배
const int DARK_TH = 300;             // 이보다 어두우면 밤
const int LIGHT_TH = 400;            // 이보다 밝으면 낮 (히스테리시스)
const uint8_t CONFIRM_HITS = 2;      // 반경 안 지점이 이만큼 있어야 침입 (잡음 한 번은 무시)

/* ---------- 시간 ---------- */
const unsigned long DEBOUNCE_MS = 200;   // 스위치 채터링
const unsigned long DHT_MS = 2000;       // DHT22 는 2초 이상 간격
const unsigned long STATUS_MS = 1000;    // 상태 자동 보고
const unsigned long DISPLAY_MS = 50;     // 링 갱신
const unsigned long POT_MS = 100;        // 가변저항 읽기
const unsigned long RELAY_MIN_MS = 1000; // 릴레이는 1초 안에 다시 바꾸지 않음 (수명)

/* ---------- 구동 ---------- */
const uint8_t BEACON_PWM_CAUTION = 120;  // 주의 단계 경광등 속도
const uint8_t BEACON_PWM_ALERT = 255;    // 경보 단계 경광등 속도

/* ---------- 링 ---------- */
const int RING_COUNT = 16;
const int RING_FRONT = 9;      // 앞쪽 반원 9칸 = 0, 22.5, ... 180 도
const int RING_GAUGE = 7;      // 뒤쪽 반원 7칸 = 가장 가까운 물체 거리 게이지
const uint8_t RING_BRIGHT = 50;
