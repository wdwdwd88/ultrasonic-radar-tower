#include "link.h"
#include "config.h"
#include <stdarg.h>

enum LinkState : uint8_t {
  L_IDLE,  // '$' 기다림
  L_BODY,  // 본문 ('*' 까지)
  L_CS1,   // 체크섬 첫 글자
  L_CS2,   // 체크섬 둘째 글자
  L_END    // '\n' 기다림
};

static LinkState st = L_IDLE;
static char body[LINK_MAX + 1];
static uint8_t len = 0;
static uint8_t cs_hi = 0;
static unsigned long t_last = 0;
static unsigned int n_ok = 0, n_err = 0;

static uint8_t xor_sum(const char* s) {
  uint8_t x = 0;
  while (*s) {
    x ^= (uint8_t)*s++;
  }
  return x;
}

static int hexval(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

void link_init() {
  Serial.begin(BAUD);
}

void link_sendf(const char* fmt, ...) {
  char out[LINK_MAX + 16];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(out, sizeof(out), fmt, ap);   // 아두이노 vsnprintf 는 %f 를 못 씀 -> 정수로 보냄
  va_end(ap);
  char tail[6];
  snprintf(tail, sizeof(tail), "*%02X\n", xor_sum(out));
  Serial.write('$');
  Serial.print(out);
  Serial.print(tail);
}

void link_ack(const char* type) {
  link_sendf("ACK,%s", type);
}

void link_nak(const char* type, const char* reason) {
  n_err++;
  link_sendf("NAK,%s,%s", type, reason);
}

// 본문 "TYPE,1,-2,3" 을 나눠 Packet 에 채움. 형식이 틀리면 false
static bool parse(char* s, Packet* p) {
  const char* tok = strtok(s, ",");
  if (tok == NULL) return false;
  uint8_t n = strlen(tok);
  if (n < 1 || n > 8) return false;
  for (uint8_t i = 0; i < n; i++) {
    if (tok[i] < 'A' || tok[i] > 'Z') return false;
  }
  strcpy(p->type, tok);
  p->argc = 0;
  while ((tok = strtok(NULL, ",")) != NULL) {
    if (p->argc >= LINK_ARGS) return false;
    char* end;
    long v = strtol(tok, &end, 10);
    if (end == tok || *end != '\0') return false;   // 숫자만 허용
    p->argv[p->argc++] = v;
  }
  return true;
}

bool link_poll(Packet* p) {
  if (st != L_IDLE && millis() - t_last > LINK_TIMEOUT_MS) {
    st = L_IDLE;
    link_nak("?", "TMO");          // 패킷 도중 끊김
  }
  while (Serial.available() > 0) {
    char c = Serial.read();
    t_last = millis();
    if (c == '$') {                // 어느 상태든 '$' 는 새 패킷 시작
      st = L_BODY;
      len = 0;
      continue;
    }
    switch (st) {
      case L_IDLE:
        break;                     // '$' 앞 잡음 무시
      case L_BODY:
        if (c == '*') {
          body[len] = '\0';
          st = L_CS1;
        } else if (c == '\n' || c == '\r') {
          st = L_IDLE;
          link_nak("?", "FMT");    // '*' 없이 끝남
        } else if (len >= LINK_MAX) {
          st = L_IDLE;
          link_nak("?", "LEN");
        } else {
          body[len++] = c;
        }
        break;
      case L_CS1: {
        int v = hexval(c);
        if (v < 0) { st = L_IDLE; link_nak("?", "FMT"); break; }
        cs_hi = v;
        st = L_CS2;
        break;
      }
      case L_CS2: {
        int v = hexval(c);
        if (v < 0) { st = L_IDLE; link_nak("?", "FMT"); break; }
        if (((cs_hi << 4) | v) != xor_sum(body)) { st = L_IDLE; link_nak("?", "CS"); break; }
        st = L_END;
        break;
      }
      case L_END:
        if (c == '\r') break;      // CRLF 허용
        st = L_IDLE;
        if (c != '\n') { link_nak("?", "FMT"); break; }
        if (!parse(body, p)) { link_nak("?", "FMT"); break; }
        n_ok++;
        return true;               // 남은 글자는 다음 호출에서
    }
  }
  return false;
}

unsigned int link_rx_ok() { return n_ok; }
unsigned int link_rx_err() { return n_err; }
