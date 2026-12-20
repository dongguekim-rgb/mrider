# Gate: 조종기 override 두 층

**vehicle 1 · Electrical & Firmware · 담당 구자현 · 2026-12-21 작성**

| | |
|---|---|
| Target | 조종기(RC)가 차를 넘겨받는다. Layer A(Teensy가 RC 신호를 받아 각도 명령으로 넘겨줌)와 Layer B(하드웨어 signal MUX가 RC를 모터 드라이버에 바로 연결, **Teensy를 멈춘 채 시험**) **둘 다 시연** |
| 근거 문서 | `docs/course/teams.md` E 트랙 gate, `docs/design/safety.md` 6절 Stage 2, `docs/build/04-firmware.md` 4.5 |
| Measured | **Layer B: Teensy를 끈 채 RC로 조향과 구동이 모두 움직였다.** 그러나 Teensy 출력이 MUX를 지나면 모터 드라이버가 error를 내서 최종 배선에서 signal MUX를 뺐다. 그래서 지금 주행하는 차에는 Layer B가 없다. **Layer A: 시연하지 못했다.** i-BUS를 Teensy 15번 핀(Serial3 RX)에 연결했지만 Teensy가 값을 받지 못해 제거했다 |
| 판정 | **미달.** Layer B는 MUX를 쓰던 배선에서만 보였고, Layer A는 시연하지 못했다 |

## Layer B — 하드웨어 signal MUX

배선: Teensy(pin 2, 3)와 RC 수신기(CH1, CH2)를 MUX 입력에, MUX 출력을 MDDS30(RC1, RC2)에 연결했다.

| 04-firmware 4.5 항목 | 결과 |
|---|---|
| Teensy를 멈춘 채 MUX를 RC로 두면 조종기가 MDDS30을 직접 움직인다 | **통과.** Teensy를 끈 상태였다 |
| Teensy를 멈춘 채 조향이 스틱에 반응한다 | **통과** |
| Teensy를 멈춘 채 구동 채널이 설계대로 동작한다 | **통과.** 구동도 스틱에 반응했다 |
| Layer B의 동작을 기록한다(각도가 아니라 힘으로 움직인다는 점 포함) | Layer B에서 RC는 MDDS30에 바로 가므로 조향은 각도 제어가 아니라 모터의 힘(effort)으로 움직인다. 두 방식의 조작감 차이는 기록하지 않았다 |

날짜: 2026-12-10, 펌웨어를 처음 올리고 RC 수신기 동작을 처음 확인할 때 시험했다.

### MUX를 뺀 이유

| 시험 | 결과 |
|---|---|
| MUX에서 Teensy 선택 | **실패.** MDDS30이 error를 냈다 |
| Teensy를 MUX 없이 MDDS30에 직결 | **동작.** 12/19부터 이 배선으로 바닥 주행 |
| MUX 출력 전압(멀티미터) | RC 선택 0.37 V, Teensy 선택 0.25 V |

RC 경로와 직결 경로는 둘 다 동작했다. 그래서 문제는 Teensy 출력 자체가 아니라 Teensy 신호가 MUX를 지나는 경로에 있다. 전압 차이의 원인은 찾지 못했다. 다음에 볼 것: 오실로스코프로 MUX 출력의 펄스 모양과 전압을 RC 선택과 Teensy 선택에서 비교한다.

## Layer A — RC 신호를 Teensy가 받음

**시연하지 못했다.** RC 수신기(FS-iA6B)의 i-BUS를 Teensy 15번 핀(Serial3 RX)에 연결했지만 Teensy가 i-BUS 값을 받지 못해 제거했다. 값을 받지 못했으므로 04-firmware 4.5의 확인 항목(스위치로 `MANUAL_RC` 전환, 스틱이 각도를 명령, 200 ms 이내 전환, RC 신호가 끊기면 ESTOP)은 시험할 수 없었다. 주행 build(`vehicle1_drive`)는 조종기 CH6 스위치 대신 노트북의 `/mitt_dbw/arm`으로 arm한다(`MITT_LAPTOP_AUTHORITY`, `platformio.ini`). 지금 구성에서는 RC를 쓰지 않는다.

## 지금 차를 멈추는 수단

- E-stop 버튼: 하드웨어에서 구동 전원을 끊는다. 정상 작동한다([bringup-stages.md](bringup-stages.md)).
- 500 ms 명령 timeout: 노트북 명령이 끊기면 firmware가 ESTOP으로 간다.
- RC로 넘겨받는 수단은 없다. 주행할 때 한 사람이 E-stop 앞에 선다.

## 조건

- Layer B 시험: 2026-12-10, 차에서 바퀴를 띄운 채, Teensy를 끈 상태, signal MUX를 거친 배선. 시도 횟수는 기록하지 않았다.
- 최종 배선: Teensy → MDDS30 직결, firmware `ca982bc`, `vehicle1_drive` build.

## 원자료

없음. 결과와 전압 값은 시험한 사람(구자현)의 보고다. 보고서 4절 "MUX에서 Teensy를 선택하면 모터 드라이버가 에러를 냈다"에 같은 내용이 있다.
