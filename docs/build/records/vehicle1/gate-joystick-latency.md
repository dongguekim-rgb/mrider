# Gate: 조이스틱 → 바퀴 움직임 지연

**vehicle 1 · Electrical & Firmware (+ Software) · 담당 구자현**

> 숫자는 담당자가 PR #9의 보고서와 발표자료로 보고한 것이다. 이 파일은 그 내용을 팀장(김동규)이 2026-12-20에 옮겨 적었다.

| | |
|---|---|
| Target | F710 gamepad 입력부터 바퀴가 움직이기 시작할 때까지 **p95 ≤ 100 ms** |
| 근거 문서 | 최종 시연 공지 §6, `docs/design/software.md` §8 |
| Measured (2026-12-21, 파일 있음) | **구동: p95 260 ms**(20회). **조향: p95 196 ms**(20회, 카메라로 잰 움직임). 카메라 구간만 약 171 ms(하한). 조이스틱 → Teensy는 p95 9 ms |
| Measured (PR #9 보고) | 약 130 ms. 구간별: PC → Teensy 7 ms, 모터 회전 20 ms, 카메라 이미지 인식 100 ms. median, p95, 최대는 따로 내지 않았다(3회) |
| 판정 | **미달.** 조향은 카메라 때문에, 구동은 firmware의 출력 증가 제한 때문에 100 ms를 넘는다. 노트북과 통신 구간은 10 ms 미만이다(아래 2026-12-21 측정) |

## 절차 (PR #9 보고 값)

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

PR #9 보고 값: 없음. 터미널 출력을 저장하지 않아 시도별 값과 측정 로그가 남아 있지 않다. 2026-12-21 측정은 아래에 파일이 있다.

## 2026-12-21 측정 (구자현)

조건: 바퀴를 띄움, `scripts/drive.sh` + `teleop.launch.py`(`scale_linear` 0.30), 노트북 LENOVO 21ED004EKD, 저장소 `2064c96`, firmware `ca982bc`(`vehicle1_drive`), `steer_kp` 1.0, `steer_ki` 1.5. 시각은 모두 노트북이 메시지를 받은 시각이다. 엄지에서 `joy_node`까지(F710 무선과 USB)는 재지 않았다.

### 구동 (C2): 조이스틱 → 뒷바퀴가 돌기 시작

`tools/latency_test.py --kind drive --events 20`. 왼쪽 스틱을 1초 넘게 놓았다가 앞으로 끝까지 민 것을 20회. 바퀴 움직임은 엔코더(`drive_ticks`)가 처음 바뀐 시각이다. 카메라를 쓰지 않는다.

| 조이스틱에서 | n | median | p95 | max |
|---|---:|---:|---:|---:|
| `/cmd_vel_joy` | 20 | 0.1 ms | 2.3 ms | 3.4 ms |
| `/mitt/dbw/command` (Teensy로 보내는 명령) | 20 | 4.2 ms | 9.1 ms | 14.0 ms |
| 엔코더 첫 눈금 | 20 | 209.8 ms | **260.1 ms** | 271.7 ms |

파일: [latency_drive_20261221_112027.yaml](data/latency_drive_20261221_112027.yaml), `_events.csv`, `_raw.csv`. 20회 모두 바퀴가 움직였다. yaml의 `vehicle` 칸이 비어 있지만 vehicle 1이다.

**지연이 생기는 곳.** 명령이 Teensy로 나가기까지는 p95 9 ms다. 나머지 약 200 ms는 Teensy가 명령을 받은 뒤 엔코더 첫 눈금까지다.

- **firmware의 출력 증가 제한.** 구동 출력은 1초에 `accel_effort_per_s` = 0.8씩만 커진다([dbw_types.h:103](../../../../firmware/mitt_dbw/lib/dbw_core/src/dbw_types.h#L103), [actuators.cpp:116-123](../../../../firmware/mitt_dbw/lib/dbw_core/src/actuators.cpp#L116-L123)). 0.3 m/s 명령의 목표 출력은 0.3 × `drive_effort_per_mps` 0.5 = 0.15이므로, 0에서 0.15까지 **약 190 ms**가 걸린다(계산값). 급출발을 막으려고 둔 제한이다.
- **엔코더 분해능.** 한 눈금이 1.87 cm다(`drive_m_per_tick` 0.01866). 첫 시도의 원자료에서 명령은 스틱을 민 뒤 46 ms 안에 0.3 m/s가 되었고, 첫 눈금은 259 ms에 들어왔다. 그 뒤 눈금은 약 100 ms마다 2칸씩 들어왔다. 바퀴가 돌기 시작한 순간과 첫 눈금 사이에도 시간이 있다.
- 두 원인을 나누려고 `accel_effort_per_s`를 RAM에서만 10으로 올려 다시 재려 했지만, DBW가 다른 이유로 계속 멈춰(아래 "측정 중 문제") 끝내지 못했다. 그래서 두 원인 각각의 몫은 모른다.

### 조향 카메라: 조향이 바뀐 뒤 각도가 나오기까지

`tools/camera_latency_test.py`. `scripts/steer_cam.py`와 같은 설정(1600×1200 MJPG, 30 fps 요청, ArUco DICT_4X4_50)으로 카메라를 열고, 300 프레임 동안 V4L2 buffer 시각부터 각도가 나오기까지를 쟀다. `drive.sh`는 끈 상태, 차는 정지.

| 항목 | 값 |
|---|---|
| 실제 프레임 수 | 10.04 fps (프레임 간격 median 100.0 ms) |
| buffer → 각도 | median 120.5 ms, p95 123.0 ms (읽기 88.6 ms, 마커 검출 11.1 ms) |
| 다음 프레임까지 기다리는 시간 | 평균 50 ms (간격의 절반) |
| **카메라 지연 추정** | **170.5 ms** = 50 + 120.5 |
| 마커 검출 | 300/300, 각도 잡음 SD 0.033° |

파일: [camera_latency_20261221_104005.yaml](data/camera_latency_20261221_104005.yaml), `_frames.csv`. 이 값은 **하한**이다. 노출 시간과 카메라 안의 JPEG 압축은 buffer 시각보다 앞이라 들어가지 않는다.

- 카메라는 `exposure_dynamic_framerate` 1(전원을 켰을 때의 값)이다. 이 설정에서는 카메라가 노출에 따라 프레임 수를 낮춘다. 같은 설정으로 잰 시험 실행에서 14.4 fps, 약 123 ms가 나온 적도 있다(파일 없음). 0으로 바꾸면 30 fps가 나왔지만 마커 검출이 125/894로 떨어져 쓰지 않았다(파일 없음).
- 해상도를 낮춰도 프레임 수는 거의 그대로였다(카메라가 프레임 수를 정함). 줄어드는 시간은 최대 약 18 ms이고 각도 잡음이 커져 1600×1200을 유지했다(파일 없음).

**결론: 조향은 카메라만으로 100 ms를 넘는다.** 카메라 구간 하나가 약 171 ms이고, 조이스틱 → Teensy는 p95 9 ms다(위 C2). 그래서 이 카메라로는 조향 지연 gate를 맞출 수 없다.

### 조향 전체 (C1): 조이스틱 → 카메라가 조향 움직임을 본 시각

`tools/latency_test.py --kind steer --events 20`, 2026-12-21 12:38. 오른쪽 스틱을 좌우 끝까지 밀어 약 1초 유지하고 놓은 것을 20회. 매번 바퀴가 가운데로 돌아온 뒤 3초 넘게 쉬었다. 조향 게인 `steer_kp` 1.0, `steer_ki` 1.0, `steer_kd` 0.05. 저장소 `8fbec83`.

움직임은 카메라 각도(`DbwStatus.steering_angle`)가 0.02 rad 넘게 바뀐 시각이다. 그래서 이 값에는 카메라 지연이 들어 있다.

| 조이스틱에서 | n | median | p95 | max |
|---|---:|---:|---:|---:|
| `/cmd_vel_joy` | 21 | 0.1 ms | 1.6 ms | 4.1 ms |
| 카메라가 본 조향 움직임 | 20 | 166.8 ms | **196.4 ms** | 203.6 ms |

파일: [latency_steer_20261221_123805.yaml](data/latency_steer_20261221_123805.yaml), `_events.csv`, `_raw.csv`. 20회 모두 조향이 움직였다(최소 137.0 ms). 21번째는 끝난 뒤 스틱을 건드린 것으로 움직임이 없다(`pushes_without_motion: 1`).

- yaml의 `command`, `setpoint` 구간은 쓰지 않는다. 9회가 600–1100 ms로 나왔는데 같은 회차의 조향 움직임(137–204 ms)보다 늦다. 기록 스크립트가 그 메시지를 늦게 잡은 것이다. 명령이 Teensy로 나가는 시간은 C2에서 잰 p95 9 ms를 쓴다.
- median 167 ms는 따로 잰 카메라 구간 하한 170.5 ms와 같은 크기다. 지연의 대부분이 카메라라는 위 결론과 맞는다.

### 조향 게인 (2026-12-21 변경)

스틱을 놓을 때 조향이 가운데를 지나치는 것(최대 0.13 rad)을 줄이려고 `steer_ki` 1.5 → 1.0, `steer_kd` 0 → 0.05로 바꿨다(지나침 약 0.04 rad, 파일 없음). Teensy EEPROM에 저장했고 `drive.launch.py`도 같은 값을 넣는다.

### 측정 중 문제

DBW가 여러 번 멈춰(`mitt_hardware`의 "DBW stopped; reconfigure required") 그때마다 `drive.sh`를 다시 띄웠다.

- 조향 카메라 USB가 여러 번 끊겼다(커널 로그 기준 10:52, 10:56, 10:58). 각도가 0.5초 넘게 오지 않아 DBW가 멈췄다.
- 시동(arm)을 건 뒤에 `teleop.launch.py`를 띄우면 곧 "autonomous authority lost"(faults=2)로 멈췄다(2회). 조이스틱을 먼저 띄우고 시동을 걸면 일어나지 않았다.
- `drive.sh`를 다시 띄울 때 Teensy가 새 agent에 붙지 않는 일이 잦았다. Teensy USB를 다시 꽂으면 붙었다.
- 10:55 무렵부터 조향이 목표의 약 20%만 따라가고 stall(faults=8)을 냈다. 조향 모터 드라이버를 꺼도 바퀴가 손으로 돌지 않아 기구가 걸린 것이었다. 기구를 손본 뒤 정상으로 돌아왔고, C1은 그 뒤에 쟀다.
- 시동 직후 `faults=1`(각도 stale)로 DBW가 멈추는 일이 3회 넘게 있었다. vehicle 1은 이제 AUTO일 때만 fault로 멈춘다(`faults_only_in_autonomous`, `config/vehicles.yaml`).
