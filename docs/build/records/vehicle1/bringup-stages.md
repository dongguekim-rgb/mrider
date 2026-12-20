# Bring-up stage 기록 — vehicle 1

**2026-12-20 · 저장소에 있는 것만으로 작성(김동규).** 절차는 [safety.md 6절](../../../design/safety.md#6-bring-up-protocol-staged-wheels-off-first)이다. 각 stage에 대해 저장소가 말해 주는 것과 말해 주지 않는 것을 나눠 적었다. **시험한 날짜와 횟수는 저장소에 없으므로 적지 않았다.** 담당(구자현)이 아는 것이 있으면 이 파일에 더한다.

| Stage | 요구하는 것 | 저장소에 있는 근거 | 저장소에 없는 것 | 상태 |
|---|---|---|---|---|
| 0 | Teensy만. status ≥ 50 Hz, USB 30분 안정 | status 100 Hz(3회), USB 5분 3회와 30분 이상 1회 끊김 0([gate-dbw-status-rate.md](gate-dbw-status-rate.md)) | `dbw_link_monitor`의 출력 파일 | 값은 있고 원자료는 없다 |
| 1 | 조향 모터만. 위치 제어, 오차 ≤ 1°, 신호가 끊기면 정지 | 조향 loop가 카메라 각도로 동작해 12/19부터 바닥 주행(보고서 4절). 500 ms 넘게 각도가 오지 않으면 firmware가 fault를 낸다(`scripts/steer_cam.py`, `platformio.ini`) | 오차 ≤ 1°의 측정, `dbw_steer_test`의 출력. AS5600으로는 닫지 못했다 | **설계대로는 닫지 못함.** 센서를 카메라로 바꿔 진행 |
| 2 | 구동 추가. RC override 두 층 | 없음 | 두 층 모두 | **통과하지 못함.** MUX에서 Teensy를 선택하면 MDDS30이 error를 낸다. Teensy를 MDDS30에 직결했고 RC override가 없다(보고서 4절) |
| 3 | MUX와 E-stop. failsafe 항목 전부, 노트북을 끈 채 E-stop | E-stop 버튼이 하드웨어에서 구동 전원을 끊는다, 버튼은 정상 작동한다(보고서 2절, 4절). 노트북 명령이 500 ms 끊기면 firmware가 ESTOP으로 간다(`platformio.ini`의 `vehicle1_drive`). firmware는 버튼을 보지 못한다(`MITT_NO_ESTOP_SENSE`) | failsafe 항목별 시험 결과, `dbw_stale_test`의 출력, 노트북을 끈 채 E-stop을 누른 기록 | **일부.** E-stop과 명령 timeout만 있고, MUX는 빠졌다 |
| 4 | 차에서 바퀴를 띄운 채 전체 시험 | 12/10의 bench build(`vehicle1`, `platformio.ini`의 `[bench_v1]`): 바퀴를 띄운 시험용. `mitt_hardware`는 가상 DBW로 테스트 82개 통과 | 바퀴를 띄운 채 failsafe를 다시 시험한 기록 | 기록 없음 |
| 5 | 바닥, 걷는 속도. 이동 중 E-stop. 통과 뒤 자율주행 | 12/19 조이스틱 주행, 12/20 Nav2 goal 주행([run-log.md](run-log.md)). Nav2 속도 제한 0.30 m/s | 이동 중 E-stop 시험의 기록 | **주행은 했다.** 이동 중 E-stop의 기록은 없다 |

## 정리

- **순서대로 닫은 기록이 없다.** Stage 2(RC override)를 통과하지 못한 채 Stage 5에 해당하는 바닥 주행을 했다.
- 지금 차를 멈추는 수단은 둘이다: 사람이 누르는 **E-stop 버튼**(하드웨어에서 구동 전원을 끊음)과 **500 ms 명령 timeout**(노트북, agent, launch가 죽으면 firmware가 ESTOP으로 감). 조향 카메라가 500 ms 넘게 멈춰도 fault가 난다.
- RC로 넘겨받는 수단은 없다. 그래서 주행할 때 한 사람이 E-stop 앞에 선다.

## 시연 전에 다시 확인하고 여기에 적을 것

| 확인 | 날짜·시각 | 결과 | 누가 |
|---|---|---|---|
| 정지 상태에서 E-stop: 구동이 끊긴다 | | | |
| 걷는 속도로 움직이는 중 E-stop: 멈춘다 | | | |
| 주행 중 launch를 끔(Ctrl-C): 0.5초 안에 ESTOP | | | |
| 조향 카메라를 가림: 조향 fault로 멈춘다 | | | |
| `ros2 run mitt_bench dbw_link_monitor` 30분: 출력 파일을 이 폴더에 commit | | | |
