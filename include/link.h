/*
  link.h - PC 와 주고받는 UART 패킷 (docs/protocol.md)

  형식 (NMEA 방식)  :  $TYPE,값1,값2,...*CS\n
    CS = '$' 와 '*' 사이 글자 전체를 XOR 한 값, 16진수 2자리 (대문자)
    예) $PING*10   $ARM,1*0A
  수신은 한 글자씩 상태 기계로 처리한다 (IDLE -> BODY -> CS1 -> CS2 -> END)
*/
#pragma once
#include <Arduino.h>

const uint8_t LINK_MAX = 40;              // '$' 와 '*' 사이 최대 길이
const uint8_t LINK_ARGS = 4;              // 숫자 값 최대 개수
const unsigned long LINK_TIMEOUT_MS = 300; // 패킷 도중 끊김 한도

struct Packet {
  char type[9];                // 명령 이름 (대문자 1~8자)
  uint8_t argc;                // 값 개수
  long argv[LINK_ARGS];        // 값 (정수)
};

void link_init();
bool link_poll(Packet* p);                   // 완성된 명령이 있으면 true (오류는 안에서 NAK)
void link_sendf(const char* fmt, ...);       // 본문을 printf 처럼 만들어 체크섬 붙여 보냄
void link_ack(const char* type);
void link_nak(const char* type, const char* reason);

// 통계 (상태 보고용)
unsigned int link_rx_ok();
unsigned int link_rx_err();
