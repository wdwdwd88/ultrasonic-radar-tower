#include "buzzer.h"
#include "config.h"
#include <avr/interrupt.h>

// Timer2 분주 후보와 CS22:CS20 비트 (Timer2 에는 32, 128 분주도 있다)
static const uint16_t DIVS[5] = {32, 64, 128, 256, 1024};
static const uint8_t CS[5] = {
    (1 << CS21) | (1 << CS20),
    (1 << CS22),
    (1 << CS22) | (1 << CS20),
    (1 << CS22) | (1 << CS21),
    (1 << CS22) | (1 << CS21) | (1 << CS20)};

static bool sounding = false;
static unsigned long t_start = 0;
static unsigned long t_len = 0;

// 비교 일치마다 A2(PC2) 를 뒤집는다
ISR(TIMER2_COMPA_vect) {
  PINC = (1 << PINC2);   // PINx 에 1 을 쓰면 그 비트의 PORT 가 뒤집힘
}

void buzzer_init() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  TCCR2A = (1 << WGM21); // CTC (TOP = OCR2A). |= 가 아니라 = 로 아두이노 PWM 설정을 덮어씀
  TCCR2B = 0;            // 클럭 없음 = 정지
  TIMSK2 = 0;
}

void buzzer_tone(unsigned int freq, unsigned long ms) {
  if (freq == 0) {
    buzzer_stop();
    return;
  }
  // OCR2A 가 0~255 안에 들어가는 가장 작은 분주를 고른다 (작을수록 정확)
  for (uint8_t i = 0; i < 5; i++) {
    unsigned long ocr = F_CPU / (2UL * DIVS[i] * freq) - 1;
    if (ocr <= 255) {
      noInterrupts();
      TCCR2B = 0;
      OCR2A = (uint8_t)ocr;
      TCNT2 = 0;
      TIFR2 = (1 << OCF2A);   // 남은 플래그는 1 을 써서 지움
      TIMSK2 = (1 << OCIE2A);
      TCCR2B = CS[i];         // 분주를 넣는 순간 시작
      interrupts();
      sounding = true;
      t_start = millis();
      t_len = ms;
      return;
    }
  }
}

void buzzer_stop() {
  noInterrupts();
  TCCR2B = 0;
  TIMSK2 = 0;
  PORTC = PORTC & ~(1 << PORTC2);
  interrupts();
  sounding = false;
}

void buzzer_service() {
  if (sounding && t_len > 0 && millis() - t_start >= t_len) {
    buzzer_stop();
  }
}

bool buzzer_busy() {
  return sounding;
}
