# 초음파 레이더 관제탑 (Ultrasonic Radar Tower)

마이크로컨트롤러응용 기말 프로젝트 · Arduino Uno + VS Code / PlatformIO

서보가 초음파 센서를 0~180° 왕복시키며 주변을 스캔하는 탁상형 레이더 관제탑입니다.
PC 관제 화면에 실시간 레이더 지도가 그려지고, 감시 반경 안에 물체가 들어오면 경계 단계에 따라
부저 · 경광등 모터 · 항공 장애등(릴레이) · LED · NeoPixel 링이 반응합니다.
DHT22 온도로 음속을 보정해 거리를 더 정확하게 잽니다.

| 정면 | 위에서 |
|---|---|
| ![정면 동작](docs/media/tower_front.gif) | ![위에서 본 동작](docs/media/tower_top.gif) |

![PC 관제 콘솔](docs/images/console.png)

![블록 다이어그램](docs/images/block_diagram.png)

## 주요 기능

| 기능 | 내용 |
|---|---|
| 레이더 스캔 | 서보 0~180°를 5°씩 왕복하며 각도마다 HC-SR04로 거리 측정 |
| 음속 온도 보정 | c = 331.5 + 0.6 × 온도 [m/s] (DHT22) |
| 경계 단계 | 0 안전 / 1 주의 (감시 반경 안) / 2 경보 (반경 절반 안) |
| 경보 출력 | 부저(가까울수록 빠르게), N20 경광등(단계별 PWM), LED 3개, 릴레이 장애등 |
| 방향 표시 | 수평으로 놓인 NeoPixel 링이 물체 방향을 빨갛게, 뒤쪽 7칸은 거리 게이지 |
| 주야 모드 | 조도센서로 밤 판단 → 감시 반경 1.5배, 장애등 켬 |
| PC 관제 | 레이더 지도, 원격 제어, 침입 기록(CSV), 오류 시험 (Web Serial) |

## 사용 기술

| 기술 | 사용 위치 |
|---|---|
| 외부 인터럽트 | SW1(D2, INT0) 경계 켜기/끄기, SW2(D3, INT1) 경보음 끄기 |
| 타이머 | Timer2 CTC 인터럽트로 부저 음 생성, Timer1 서보 |
| PWM | TB6612 PWMA(D5)로 경광등 모터 속도, 서보 펄스 |
| ADC | 가변저항(A0) 감시 반경, 조도센서(A1) 주야 판단 |
| UART | 9600 8N1, `$이름,값*체크섬` 형식의 자체 프로토콜, 양방향 |

## 폴더 구조

```
platformio.ini        수업 제공 설정 (수정하지 않음)
include/config.h      핀 배치와 모든 설정값
src/main.cpp          setup/loop, 인터럽트, 명령 처리, 경보 출력
src/link.cpp          UART 패킷 수신 FSM, 체크섬, ACK/NAK
src/radar.cpp         서보 스캔 FSM, 초음파 거리 측정
src/threat.cpp        각도별 거리 지도, 경계 단계 판정
src/display.cpp       NeoPixel 링, LED 표시
src/buzzer.cpp        Timer2 부저
src/env.cpp           DHT22, 조도센서
src/store.cpp         EEPROM 설정, 침입 기록
pc/radar_console.html PC 레이더 관제 콘솔 (Chrome / Edge)
docs/protocol.md      UART 프로토콜 명세서
docs/PROJECT.md       회로, 전원, 부품, 코드 구조, 사용 설명서
hardware/             3D 프린팅 STL 5개와 생성 스크립트
```

## 실행 방법

1. VS Code + PlatformIO로 이 폴더를 열고 **Upload** 합니다. (라이브러리는 자동 설치)
2. `pc/radar_console.html`을 **Chrome 또는 Edge**로 엽니다.
3. **[연결]** → 보드 포트 선택. 보드 없이 보려면 **[보드 없이 시험]**.
4. 보드의 SW1로 경계를 켜고, 가변저항으로 감시 반경(20~200cm)을 맞춥니다.

> VS Code 시리얼 모니터와 콘솔은 같은 포트를 동시에 쓸 수 없습니다.

## 문서

- [UART 프로토콜 명세서](docs/protocol.md)
- [프로젝트 문서 (회로 · 핀표 · 전원 · 코드 구조 · 사용 설명서)](docs/PROJECT.md)
- [3D 모델](hardware/README.md)
