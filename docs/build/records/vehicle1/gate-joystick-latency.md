# Gate: 조이스틱 → 바퀴 움직임 지연

**vehicle 1 · Electrical & Firmware (+ Software) · 담당 구자현**

> 숫자는 담당자가 PR #9의 보고서와 발표자료로 보고한 것이다. 이 파일은 그 내용을 팀장(김동규)이 2026-12-20에 옮겨 적었다.

| | |
|---|---|
| Target | F710 gamepad 입력부터 바퀴가 움직이기 시작할 때까지 **p95 ≤ 100 ms** |
| 근거 문서 | 최종 시연 공지 §6, `docs/design/software.md` §8 |
| Measured | **약 130 ms.** 구간별: PC → Teensy 7 ms, 모터 회전 20 ms, 카메라 이미지 인식 100 ms. median, p95, 최대는 따로 내지 않았다 |
| Trials | 3회 |
| 판정 | **미달.** 목표보다 약 30 ms 길다 |

## 절차

노트북에서 명령 경로를 세 구간으로 나눠 각각 쟀다. 세 구간 모두 터미널에서 `ros2 topic` 명령으로 topic을 보고 읽었다. 카메라 구간은 `scripts/steer_cam.py`를 띄우고 그 topic을 봤다(구자현, 2026-12-21 확인). 구간마다 시작과 끝으로 삼은 메시지와 쓴 하위 명령은 기록하지 않았다.

| 구간 | 지연 | 도구 |
|---|---:|---|
| PC → Teensy (USB, micro-ROS) | 7 ms | `ros2 topic` |
| 모터 회전 (명령을 받은 뒤 움직이기까지) | 20 ms | `ros2 topic` |
| 카메라 이미지 인식 (조향각을 마커에서 읽는 시간) | 100 ms | `scripts/steer_cam.py` + `ros2 topic` |
| **합** | **약 130 ms** |

명령 경로: F710 → `joy_node` → `teleop_twist_joy` → `/cmd_vel_joy` → `twist_mux` → `ackermann_steering_controller` → `mitt_hardware` → `/mitt/dbw/command` → micro-ROS agent → Teensy → 모터 드라이버. 조향 loop는 여기에 `scripts/steer_cam.py` → `/mitt/dbw/steer_camera`가 더해진다.

## 조건

- Firmware: `ca982bc`, `vehicle1_drive` build(12/19 flash). 조향각은 카메라에서 받는다(`MITT_CAMERA_STEER`).
- 날짜, 바퀴를 띄웠는지, 배터리 상태는 기록에 없다.

## 결과

- 지연의 약 77%(100 / 130 ms)가 카메라 인식이다. 조향 각도 센서(AS5600)를 쓸 수 없어 카메라로 바꾼 데서 온 것이다(보고서 4절).
- 카메라를 뺀 두 구간의 합은 27 ms다.
- 이 숫자는 구간별 값을 더한 것이다. 스틱을 민 순간부터 바퀴가 움직이는 순간까지를 한 번에 잰 값이 아니다.
- `scripts/steer_cam.py`의 12/20 기록은 Nav2와 RViz를 함께 띄우면 카메라 node가 약 10 Hz로 떨어진다고 적고 있다. 그 조건의 지연은 재지 않았다.

## 원자료

없음. 터미널 출력을 저장하지 않아 시도별 값과 측정 로그가 남아 있지 않다.
