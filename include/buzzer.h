/*
  buzzer.h - 수동 부저 (Timer2 CTC + 비교 일치 인터럽트)

  Timer1 은 Servo 라이브러리가 쓰므로 부저는 Timer2 를 레지스터로 직접 설정한다.
    f = 16MHz / (2 x 분주 x (1 + OCR2A))
    인터럽트가 올 때마다 핀을 뒤집으니 두 번이 한 주기 -> 2 를 곱한다
  tone() 도 Timer2 를 쓰므로 이 프로젝트에서는 쓰지 않는다.
*/
#pragma once
#include <Arduino.h>

void buzzer_init();
void buzzer_tone(unsigned int freq, unsigned long ms); // ms 동안 울림 (0 이면 계속)
void buzzer_stop();
void buzzer_service();                                  // loop 에서 매번: 끝낼 시간 확인
bool buzzer_busy();
