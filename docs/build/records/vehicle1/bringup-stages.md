# Bring-up stage 기록 — vehicle 1

**2026-12-20 · 저장소에 있는 것만으로 작성(김동규).** 절차는 [safety.md 6절](../../../design/safety.md#6-bring-up-protocol-staged-wheels-off-first)이다. 각 stage에 대해 저장소가 말해 주는 것과 말해 주지 않는 것을 나눠 적었다. **시험한 날짜와 횟수는 저장소에 없으므로 적지 않았다.** 담당(구자현)이 아는 것이 있으면 이 파일에 더한다.

| Stage | 요구하는 것 | 저장소에 있는 근거 | 저장소에 없는 것 | 상태 |
|---|---|---|---|---|
| 0 | Teensy만. status ≥ 50 Hz, USB 30분 안정 | status 100 Hz(3회), USB 5분 3회와 30분 이상 1회 끊김 0([gate-dbw-status-rate.md](gate-dbw-status-rate.md)) | `dbw_link_monitor`의 출력 파일 | 값은 있고 원자료는 없다 |
| 1 | 조향 모터만. 위치 제어, 오차 ≤ 1°, 신호가 끊기면 정지 | 조향 loop가 카메라 각도로 동작해 12/19부터 바닥 주행(보고서 4절). 500 ms 넘게 각도가 오지 않으면 firmware가 fault를 낸다(`scripts/steer_cam.py`, `platformio.ini`) | 오차 ≤ 1°의 측정, `dbw_steer_test`의 출력. AS5600으로는 닫지 못했다 | **설계대로는 닫지 못함.** 센서를 카메라로 바꿔 진행 |
| 2 | 구동 추가. RC override 두 층 | Layer B: 2026-12-10, 바퀴를 띄우고 Teensy를 끈 채 signal MUX 배선에서 RC로 조향·구동이 움직였다([gate-override-layers.md](gate-override-layers.md)) | Layer A(Teensy가 i-BUS 값을 받지 못해 제거), 최종 배선의 Layer B | **통과하지 못함.** MUX에서 Teensy를 선택하면 MDDS30이 error를 낸다. Teensy를 MDDS30에 직결했고 RC override가 없다(보고서 4절) |
| 3 | MUX와 E-stop. failsafe 항목 전부, 노트북을 끈 채 E-stop | E-stop 버튼이 하드웨어에서 구동 전원을 끊는다, 버튼은 정상 작동한다(보고서 2절, 4절). 배선은 `drive-wiring-photo-guide.pdf` 9단계대로다: 로직 배터리 + → 5 A 퓨즈 → E-stop 접점 유닛 두 개의 ①, 유닛 1 ② → 컨택터(K0) 코일 85, 유닛 2 ② → 릴레이 구동 보드 +12 V. 버튼에는 코일 전류만 흐르고, 구동 전류는 컨택터(K0)가 끊는다(03-electrical 3.4와 같은 방식). 릴레이 MUX(K1–K4)는 시간 관계상, override 구현에 꼭 필요하지 않아 최종 배선에서 뺐다. 그래서 E-stop이나 fault 때 차가 STOCK(순정 제어기)으로 돌아가지 않는다. 노트북 명령이 500 ms 끊기면 firmware가 ESTOP으로 간다(`platformio.ini`의 `vehicle1_drive`). firmware는 버튼을 보지 못한다(`MITT_NO_ESTOP_SENSE`): 감지선을 20번 핀에 연결했지만 값이 제대로 들어오지 않아 제거했다 | failsafe 항목별 시험 결과, `dbw_stale_test`의 출력, 노트북을 끈 채 E-stop을 누른 기록 | **일부.** E-stop과 명령 timeout만 있고, MUX는 빠졌다 |
| 4 | 차에서 바퀴를 띄운 채 전체 시험 | 12/10의 bench build(`vehicle1`, `platformio.ini`의 `[bench_v1]`): 바퀴를 띄운 시험용. `mitt_hardware`는 가상 DBW로 테스트 82개 통과 | 바퀴를 띄운 채 failsafe를 다시 시험한 기록 | **일부.** 2026-12-10에 차에서 바퀴를 띄운 채 RC로 조향과 구동을 확인했고(Teensy를 끈 채, [gate-override-layers.md](gate-override-layers.md)), 돌던 바퀴가 E-stop으로 멈추는 것을 확인했다. failsafe 항목 전부를 다시 시험한 기록은 없다 |
| 5 | 바닥, 걷는 속도. 이동 중 E-stop. 통과 뒤 자율주행 | 12/19 조이스틱 주행, 12/20 Nav2 goal 주행([run-log.md](run-log.md)). Nav2 속도 제한 0.30 m/s | 이동 중 E-stop의 횟수와 미끄러진 거리(build 7.5: 직진, 좌회전, 우회전 각 1회) | **주행은 했다.** 바닥에서 이동 중 E-stop으로 멈추는 것은 확인했다(구자현, 아래 표). 미끄러진 거리는 재지 않았다 |

## 정리

- **순서대로 닫은 기록이 없다.** Stage 2(RC override)를 통과하지 못한 채 Stage 5에 해당하는 바닥 주행을 했다.
- 지금 차를 멈추는 수단은 둘이다: 사람이 누르는 **E-stop 버튼**(하드웨어에서 구동 전원을 끊음)과 **500 ms 명령 timeout**(노트북, agent, launch가 죽으면 firmware가 ESTOP으로 감). 조향 카메라가 500 ms 넘게 멈춰도 fault가 난다.
- RC로 넘겨받는 수단은 없다. 그래서 주행할 때 한 사람이 E-stop 앞에 선다.

## 시연 전에 다시 확인하고 여기에 적을 것

| 확인 | 날짜·시각 | 결과 | 누가 |
|---|---|---|---|
| 정지 상태에서 E-stop: 구동이 끊긴다 | 처음: 2026-12-10(펌웨어를 처음 올리고 RC 수신기 동작을 확인한 날). 그 뒤 주행할 때마다 | **확인.** 구동이 끊겼다 | 구자현 |
| 걷는 속도로 움직이는 중 E-stop: 멈춘다 | 2026-12-10(바퀴를 띄운 채 RC로 바퀴를 돌리며), 12/19–12/20 바닥 주행 중 | **확인.** 두 경우 모두 멈췄다. 바닥에서는 눈으로 보기에 거의 미끄러지지 않았다. 횟수와 미끄러진 거리는 재지 않았다. build 7단계 7.5가 요구하는 3회(직진, 좌회전 중, 우회전 중)와 coast-down 거리는 아직이다(`tools/failsafe_test.py coast`) | 구자현 |
| 노트북 명령이 끊김: 0.5초 안에 ESTOP(바퀴 띄움) | — | **시험하지 않음**(`tools/failsafe_test.py stale`) | — |
| Teensy USB를 뽑음(failsafe 2번, 바퀴 띄움): 바퀴가 멈춘다 | — | **시험하지 않음** | — |
| 노트북을 끈 채 E-stop(failsafe 5번, safety.md 4.4 3단계): 구동이 끊긴다 | — | **시험하지 않음** | — |
| 주행 중 launch를 끔(Ctrl-C, build 7.9 명령 끊김): 멈춘다 | — | **시험하지 않음** | — |
| 주행 중 Teensy USB를 뽑음(build 7.9 USB 끊김): 멈춘다 | — | **시험하지 않음** | — |
| RC 끊김(failsafe 3번) | — | **해당 없음.** 지금 구성에서는 RC를 쓰지 않는다. i-BUS(15번 핀)는 연결했지만 Teensy가 값을 받지 못해 제거했고, RC override가 없다([gate-override-layers.md](gate-override-layers.md)) | — |
| 전압 강하(failsafe 4번): 로직 전원 저전압 감시 → MUX 해제 | — | **구현하지 않음.** firmware에 저전압 감시 코드가 없고, 로직 전원 전압을 Teensy로 읽는 배선도 없다. 감시가 끊을 릴레이 MUX(K1–K4)도 최종 배선에서 뺐다. 시연 전에 시험하지 않은 firmware를 올리지 않으려고 새로 만들지 않았다 | — |
| `ros2 run mitt_bench dbw_link_monitor` 30분: 출력 파일을 이 폴더에 commit | — | **실행하지 않음.** 사람이 지켜본 결과만 있다: 5분 3회(구자현), 30분 이상 1회(김동규, 12/20), 모두 끊김 0회([gate-dbw-status-rate.md](gate-dbw-status-rate.md)) | — |

위 표의 결과는 구자현이 2026-12-21에 기억으로 적었다. 영상이나 로그는 없다.
