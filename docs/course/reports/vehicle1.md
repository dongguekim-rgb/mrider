# Vehicle 1 — Final Report

> 각 track이 자기 부분을 PR로 채웠다: Electrical PR #9, Chassis PR #10, Software PR #8(개인 보고서: [vehicle1-software-kim-minjun.md](vehicle1-software-kim-minjun.md)). 측정하지 못한 항목은 비우지 않고 이유를 적었다.

| | |
|---|---|
| Team | 한슬라 (Team 1) |
| Members and tracks | 구자현 — Electrical & Firmware, 윤지상 — Chassis & Measurement, 김동규 — Simulation & Validation (팀장), 김민준 — Software & Autonomy |
| Fork | https://github.com/dongguekim-rgb/mrider |
| Fork commit this report describes | `7d69aec` (이 표의 hash만 채운 commit의 바로 앞) |
| Firmware commit on the vehicle | `ca982bc`, `vehicle1_drive` 빌드(12/19 flash). HEX의 SHA-256 `177ff771119acd21db99aedb7a2e10ecaaf7edf606bdb4a369c4df40ec165ed3` |
| Bring-up stage passed | 공식 절차(safety.md 6절)를 순서대로 닫은 기록은 없다. stage별로 저장소에 있는 근거는 [bringup-stages.md](../../build/records/vehicle1/bringup-stages.md)에 모았다. Stage 2의 override 두 층 중 Layer B는 12/10에 Teensy를 끈 채 signal MUX 배선에서 RC로 조향·구동이 움직였지만, MUX 문제로 최종 배선에서 signal MUX를 뺐다. Layer A는 Teensy가 i-BUS 값을 받지 못해 제거했다([gate-override-layers.md](../../build/records/vehicle1/gate-override-layers.md)). 12/19–12/20에 `vehicle1_drive` build로 바닥에서 조이스틱 주행과 Nav2 goal 주행을 했다 |

## 1. Approach

**Electrical & Firmware.** 처음 목표는 Teensy DBW firmware로 노트북 명령을 바퀴까지 전달하고, 사람이 언제든 차를 되찾을 수 있게 하는 것이었다. 닫을 gate는 세 개였다: `/mitt/dbw/status` 50 Hz 이상, 30분 동안 USB 끊김 0회, 조종기 override 두 층 시연. firmware와 micro-ROS 통신은 동작했고, status는 100 Hz로 들어왔다. 달라진 것은 두 가지다. MUX 전환이 실패해 Teensy를 MDDS30에 직결했고, 그래서 조종기 override를 포기했다. 조향 각도 센서(AS5600)를 믿을 수 없어 조향각을 카메라로 읽는다.

**Simulation & Validation.** 처음 목표는 teams.md의 다섯 가지였다: functional test와 launch test, CI에서의 build와 test, sim과 real의 10% 일치, `mitt_bench`, 실제 시험 공간과 같은 world. 실제로 한 것은 앞의 둘과 세 번째의 twin 쪽 절반, 그리고 12/20에 더한 world 하나다. world는 시연 장소(로비)가 아니라 vehicle 1이 12/19에 저장한 연구실 지도로 만들었다. `mitt_bench`는 Electrical이 작성했다.

**Chassis & Measurement.** 처음 목표는 차체 치수와 최소 회전 반경을 재서 `vehicle1.yaml`에 넣고, 조향 각도 센서, 구동 엔코더, 카메라, LiDAR를 차에 다는 것이었다. 측정값 4개와 센서 장착 부품은 했다. 달라진 것은 세 가지다. 카메라와 LiDAR는 2020 마스트 대신 앞 본네트에 달았다. upstream의 엔코더 링과 킹핀 캡은 우리 프린터에 맞춰 치수를 바꿨다. 조향 한계는 직접 재지 못해 회전 반경에서 계산했다. verification gate V1–V3(조향 모터 stall 전류, 센서 축 travel, 축 지름)는 하지 않았다.

## 2. Implementation

### Electrical & Firmware

구자현이 작성했다. 센서 마운트는 Chassis(윤지상)와 함께 설치했고, 주행용 빌드 `vehicle1_drive`는 Software & Autonomy(김민준)와 함께 만들었다.

| 있는 것 | 위치 |
|---|---|
| Teensy 4.1 DBW(drive-by-wire) firmware. micro-ROS 통신, 상태 기계(ESTOP · MANUAL_RC · AUTONOMOUS), IMU, EEPROM 저장. 11/24 작성, 차량 3대용으로 빌드됨 | `firmware/mitt_dbw/` |
| 구동·센서 회로 배선 가이드(11/26) | `drive-wiring-photo-guide.pdf` |
| 센서 bring-up 문서(11/30) | `teensy-sensor-bringup.pdf` |
| 바퀴를 띄운 bench 시험용 빌드 옵션(12/10) | `firmware/mitt_dbw/platformio.ini`의 `[bench_v1]` |
| 주행용 빌드 `vehicle1_drive`(12/19). 차에 올린 HEX의 SHA-256은 `177ff771…` | `platformio.ini`의 `[env:vehicle1_drive]`, `mitt_hardware/config/vehicles.yaml` |
| 카메라로 조향각을 읽는 노드(12/19) | `scripts/steer_cam.py` |

**commit에 남지 않은 일(구자현).** 구동·센서 회로 제작과 배선, MUX 전환 실패 진단(멀티미터), 조향 각도 센서 충격 시험, 구동 인코더 진단, 실차 조향 게인 튜닝과 카메라 0점 측정. 12/10 펌웨어를 처음 올린 날 Teensy를 끈 채 RC로 조향·구동 확인(override Layer B), 그날부터 정지 상태와 움직이는 중 E-stop 확인. i-BUS(15번 핀)와 E-stop 감지선(20번 핀) 연결 시도, IMU 전원 확인(전원 LED가 켜지지 않음). 결과는 4절과 [gate-override-layers.md](../../build/records/vehicle1/gate-override-layers.md), [bringup-stages.md](../../build/records/vehicle1/bringup-stages.md)에 있다.

**회로.** Teensy(pin 2, 3)와 RC 수신기(CH1, CH2)를 MUX 입력에, MUX 출력을 MDDS30(RC1, RC2)에 배선했다. MUX에서 Teensy를 선택하면 MDDS30이 에러를 내서, 최종적으로는 Teensy를 MDDS30에 직결했다(4절). 구동 인코더 출력이 open-drain이라 신호 보드에 10 kΩ pull-up을 달았다.

**조향 제어.** 최종 게인은 `steer_kp` 1.0, `steer_ki` 1.5, `steer_kd` 0이다. `drive.launch.py`가 기동할 때 이 값을 Teensy의 RAM에 넣는다. EEPROM에는 저장하지 않는다. `steer_kd`를 0으로 둔 이유는 카메라 각도가 약 15 Hz로 들어와 미분값을 쓸 수 없기 때문이다. 카메라 0점은 바퀴를 똑바로 놓고 잰 마커 roll -4.72°다(12/20).

설계 문서와 다른 점:

| 설계 | vehicle 1 (`vehicle1_drive` 빌드 옵션) | 이유 |
|---|---|---|
| MDDS30 신호가 RC signal MUX를 거친다(dbw.md §4) | Teensy → MDDS30 직결 | MUX에서 Teensy를 선택하면 MDDS30이 에러를 낸다(4절) |
| 릴레이 MUX(K1–K4)가 모터를 STOCK(순정 제어기)과 DBW 사이에서 전환한다(safety.md 1절) | 릴레이 MUX를 뺐다. 모터는 MDDS30에 고정 | 시간 관계상, override 구현에 꼭 필요하지 않아 제외했다. 그래서 E-stop이나 fault 때 STOCK으로 돌아가지 않는다 |
| 조향각은 AS5600 절대각 센서로 잰다(dbw.md ADR B) | `MITT_CAMERA_STEER`: 노트북 카메라가 ArUco 마커로 잰 각도. AS5600은 원시값 기록에만 쓴다 | AS5600이 토크가 걸리면 축 위에서 미끄러진다(4절) |
| AS5600 자석이 약하면 각도를 믿지 않는다 | `MITT_ACCEPT_WEAK_MAGNET`: 약한 자석도 받아들인다 | 모든 조향각에서 "자석 약함" 비트가 켜진다(4절) |
| 구동 인코더 A/B 두 채널, 하드웨어 decoder | `MITT_ENC_SINGLE_B`: B 채널만 센다. 방향은 마지막 구동 명령의 부호 | Hall A 센서의 하드웨어 문제. 예비 센서가 없었다(4절) |
| 조종기 CH6 스위치로 arm | `MITT_LAPTOP_AUTHORITY`: `/mitt_dbw/arm` 서비스. 차가 멈춰 있고 명령이 0일 때만 받는다 | 조종기 수신기의 i-BUS를 Teensy 15번 핀에 연결했지만 Teensy가 값을 받지 못해 제거했다 |
| E-stop 신호를 pin 20으로 감지 | `MITT_NO_ESTOP_SENSE`: 펌웨어는 버튼을 보지 못한다. 버튼은 하드웨어에서 구동 전원을 끊고, 노트북 명령이 500 ms 끊기면 펌웨어가 ESTOP으로 간다 | 감지선(분압 저항을 거쳐 Teensy 20번 핀)을 연결했지만 값이 제대로 들어오지 않아 제거했다 |

이 빌드로는 조종기 override 두 층(Layer A, B)을 시연할 수 없다. Electrical gate인 "both override layers demonstrated"는 닫지 못했다.

### Chassis & Measurement

윤지상이 작성했다.

| 있는 것 | 위치 |
|---|---|
| vehicle 1 측정값 4개 (wheelbase 0.533 m, track width 0.435 m, wheel radius 0.101 m, min turning radius 2.10 m) | `ros2_ws/src/mitt_description/config/vehicles/vehicle1.yaml` (upstream PR #4, 11/26 merge) |
| 실측 기록 (차체, 회전 반경과 조향각, 허브, 장착부, 출력물 끼움) | `docs/build/records/vehicle1/chassis-measurements.md` |
| 3D 프린트 부품: 엔코더 자석 링, 홀센서 브래킷, 킹핀 자석 캡, 조향각 센서 마운트, 카메라·LiDAR 마운트 | `cad/vehicle1/` (`build.sh`, `README.md`) |

설계 문서와 다른 점:

- **엔코더 자석 링의 두께와 자석 구멍.** upstream 그대로(두께 6.0 mm, 구멍 Ø4.9)는 자석이 들어가지 않았다. 두께 6.5 mm, 구멍 Ø5.1로 바꿨다(4절). 링 중심은 그대로 8 mm 틈의 가운데라 홀센서 위치는 바뀌지 않는다.
- **킹핀 캡의 육각 구멍.** 13.6 mm에서 13.0 mm로 줄였다. 볼트 머리는 12.9–13.0 mm이고, 처음 읽은 13.3 mm는 잘못 잰 값이었다.
- **홀센서 브래킷.** 기어박스 노즈가 2.8 mm로 짧아 나사로 고정할 자리가 없다. 노즈(Ø75)에 끼우는 C자 고리로 만들었다. 센서와 링 사이 간격은 조절 슬롯 없이 2.0 mm로 고정했다.
- **카메라와 LiDAR 위치.** 설계 문서는 2020 마스트 꼭대기(LiDAR)와 붐 끝(카메라)이다. 실제로는 앞바퀴 조향축 부근 본네트에 `cam-lidar-mount`로 고정했다(12/03). 마스트용으로 그린 `lidar_cap`과 `camera_mount`는 설계안으로 남겼다.
- **조향 한계는 계산값이다.** 직접 재지 못해 회전 반경에서 계산했다: 좌 약 14.3°, 우 약 15.3°. `vehicle1.yaml`에는 넣지 않았다([chassis-measurements.md](../../build/records/vehicle1/chassis-measurements.md) 2절).

### Simulation & Validation

김동규가 작성했다.

| 있는 것 | 위치 |
|---|---|
| Functional test (11/28에 40개, PR #6이 `test_vehicle_geometry.py`에 더해 지금 51개) | `ros2_ws/src/mitt_bringup/test/test_vehicle_geometry.py`, `test_launch_refusal.py` |
| CI의 `colcon test` 단계 | `.github/workflows/workspace.yml` 끝의 두 단계 |
| vehicle 1 twin의 주행 기록 | `docs/build/evidence/merge2-sim-2026-11-28/` |
| 실차 지도로 만든 world와 그 생성 스크립트(12/20) | `ros2_ws/src/mitt_sim/worlds/test_course.sdf`, `scripts/map_to_world.py` |
| world를 지도와 대조하는 테스트 4개, twin을 그 world에 띄워 주행시키는 launch test 2개(12/20) | `ros2_ws/src/mitt_bringup/test/test_world_from_map.py`, `test_twin_test_course.py` |
| 그 world에서의 twin 주행 기록(12/20) | `docs/build/evidence/test-course-twin-2026-12-20/` |
| twin으로 잰 주행 gate 세 개: 20 m 직진, figure-8, 30 m SLAM loop(12/21). 실차 값이 아니다 | `docs/build/evidence/twin-gates-2026-12-21/` |
| gate 기록 3개와 측정 스크립트 | `docs/build/records/vehicle1/` |

설계 문서와 다른 점:

- **launch test는 하나뿐이고 CI에서는 돌지 않는다.** `test_twin_test_course.py`(12/20)가 Gazebo를 headless로 띄워 LiDAR가 벽을 보는지와 속도 명령에 twin이 움직이는지를 확인한다. 1~3분이 걸릴 수 있어 CI(`CI=true`)와 Gazebo가 없는 곳에서는 스스로 건너뛴다. Nav2 goal 주행까지 가는 테스트는 없고, 그것은 손으로 돌려 기록했다.
- **CI는 linter를 강제하지 않는다.** upstream의 launch 파일이 flake8과 pep257에서 이미 실패하기 때문에 linter 단계를 `continue-on-error`로 두었다.
- **시험 공간 world는 로비가 아니라 연구실이다.** 12/19에 저장한 지도의 occupied cell 1456개를 벽 상자 508개로 세운 `test_course.sdf`다. LiDAR가 0.40 m 높이에서 본 것만 있고, 지도의 unknown 영역은 비어 있다. twin의 30 m loop closure gate는 하지 않았다.
- `mitt_bench`는 Simulation의 산출물로 적혀 있으나 구자현이 작성했다.

### Software & Autonomy

자세한 내용과 commit별 작업은 Software 담당의 개인 보고서 [vehicle1-software-kim-minjun.md](vehicle1-software-kim-minjun.md)에 있다(PR #8). 아래는 그 요약이다.

- **fork에 있는 것(김민준, 구자현):** `mitt_hardware`(ros2_control plugin), LiDAR scan matching odometry와 scan mask(`mitt_localization`), `mapping.launch.py`·`sensor_mapping.launch.py`·`drive.launch.py`(`mitt_bringup`), `scripts/drive.sh`·`save_map.sh`·`clean_map.py`·`steer_cam.py`·`arm_on_pose.py`, 저장한 지도(`config/maps/`).
- **commit 작성자 표기:** commit `0468022`(작성자 `junkybox`, 12/20, "Checkpoint vehicle 1 navigation, localization and mapping updates", 32개 파일)는 김민준의 작업이다. PR #8의 branch `mjk-final`로 들어왔고, commit을 만든 PC의 git 계정이 달라 이름만 다르게 찍혔다. 김민준의 commit은 `Minjun Kim` 2개와 이것을 합해 3개다.
- **설계 문서와 다른 점:**
  - 조향 loop가 AS5600 대신 카메라가 읽은 ArUco 마커 각도를 쓴다(`scripts/steer_cam.py` → `/mitt/dbw/steer_camera`, firmware `MITT_CAMERA_STEER`).
  - IMU(BNO085)에 전원이 들어가지 않아 검출되지 않는다. 전원을 넣어도 IMU 보드의 전원 LED가 켜지지 않는다(구자현 확인). EKF는 wheel odometry만 쓴다(`imu:=false`).
  - LiDAR가 뒤를 보게 달려 있어 `real_lidar_yaw_deg: 180`을 overlay에 더했고, 차체에서 돌아온 반사를 지우는 scan mask를 더했다.
  - 실차 Nav2는 0.30 m/s로 제한하고, 전진·후진 경로를 허용한다(`REEDS_SHEPP`, `allow_reversing: true`).
  - `drive.launch.py`는 RViz의 2D Pose Estimate를 받으면 DBW를 arm한다(`scripts/arm_on_pose.py`). RC override가 없어 사람이 E-stop 앞에 선다.

## 3. Results

| Gate | Target | Measured | Trials | Procedure and conditions | Raw data |
|---|---|---|---|---|---|
| `colcon build && colcon test` | clean, non-linter tests | build 성공(10개 패키지). 370개 중 실패 65, 전부 linter(flake8, pep257). **기능 테스트 실패 0** | 로컬 1 | `colcon build && colcon test`, PR #8·#9·#10을 merge하고 world 테스트를 더한 최종 main(12/20), Humble, Gazebo Harmonic | [gate-colcon-build-test.md](../../build/records/vehicle1/gate-colcon-build-test.md) |
| `/mitt/dbw/status` rate | ≥ 50 Hz | **100 Hz**. 12/21 monitor 191.7 s: 19,169개, 100.0 Hz, 끊김 0 | 3회 + monitor 1회 | 노트북에서 `ros2 topic hz /mitt/dbw/status` | [gate-dbw-status-rate.md](../../build/records/vehicle1/gate-dbw-status-rate.md) |
| USB session dropouts | 0 over ≥ 30 min | **30분 넘게 0회, 통과**(12/20, 김동규). 그 전: 5분 동안 0회(구자현) | 30분 이상 1회, 5분 3회 | 노트북에서 Teensy와의 USB session 유지 확인. monitor의 YAML 기록은 남기지 않았다 | [gate-dbw-status-rate.md](../../build/records/vehicle1/gate-dbw-status-rate.md) |
| Joystick to wheel latency | ≤ 100 ms p95 | **미달.** 조향 **p95 196 ms**(median 167 ms, 카메라로 잰 조향 움직임), 구동 **p95 260 ms**(median 210 ms, 엔코더 첫 눈금). 조이스틱 → Teensy 명령은 p95 9 ms. 조향은 카메라 구간(하한 약 171 ms), 구동은 firmware의 출력 증가 제한(0 → 0.15에 약 190 ms, 계산값)이 대부분이다. PR #9 보고 값은 약 130 ms(3회, 원자료 없음) | 조향 20, 구동 20 | 12/21, 바퀴를 띄움, `drive.sh` + `teleop.launch.py`, `tools/latency_test.py`(조향 게인 kp 1.0, ki 1.0, kd 0.05). 카메라 구간은 `tools/camera_latency_test.py` 300 프레임 | [gate-joystick-latency.md](../../build/records/vehicle1/gate-joystick-latency.md) |
| Same launch, sim and hardware | plugin only | **미측정.** sim 쪽은 실행해 기록, real 쪽은 launch 파일을 읽어 비교 | sim 1 | `ros2 node list`, `ros2 control list_controllers` | [gate-same-launch-sim-hardware.md](../../build/records/vehicle1/gate-same-launch-sim-hardware.md) |
| Twin vs vehicle | within 10% | wheelbase 0%. **조향 범위는 미달:** twin ±22.5°, 실차는 회전 반경에서 계산한 14.2°와 핸들 마커 ±16°(바퀴를 직접 잰 값은 없음), 차이 41~58%. 지연: 명령 → 조향 구간은 twin 20 ms, 실차 27 ms(PC → Teensy 7 + 모터 20, 구간별 보고). 실차에는 twin에 없는 카메라 인식 100 ms가 더해져 조이스틱 → 바퀴가 약 130 ms다. 조향 속도는 실차 값 없음(twin 1.00 rad/s) | twin n = 42 | 조향 step test, headless twin | [gate-twin-vs-vehicle.md](../../build/records/vehicle1/gate-twin-vs-vehicle.md) |
| Odometry drift, 20 m straight | ≤ 2% | **미측정.** 조향각 문제로 20 m 직진을 유지하지 못했다. 거리 환산 보정만 했다: 15 m를 손으로 밀어 804 tick, 0.01866 m/tick **Twin(실차 아님, 12/21):** drift 0.002%, 3회 | 보정 3회(각 5 m) | 차를 손으로 밀며 tick 변화 기록(12/19, `config/calibration/odom.yaml`) | [gate-odometry.md](../../build/records/vehicle1/gate-odometry.md) |
| Heading after 20 m figure-8 | ≤ 5° | **미측정.** 회전 반경 2.10 m로 figure-8을 돌 공간이 없었고, 12/19에 카메라 조향으로 차가 움직인 뒤에는 시간이 없었다 **Twin(실차 아님, 12/21):** 27.5 m figure-8 뒤 0.02°, 3회. 주행 중에는 최대 6.26°, 끝의 위치 오차 0.47 m | 0 | 하지 않음 | [gate-odometry.md](../../build/records/vehicle1/gate-odometry.md) |
| SLAM loop | ≥ 30 m, walls within 10 cm | 지도 저장(409 × 233 cell, 0.05 m/cell), Nav2에서 사용. 차를 **손으로 밀어** 30 m 넘는 loop(팀장이 현장에서 확인, 경로 기록 없음). 저장한 지도의 직선 벽 5곳 9.45 m에서 벽 두께 중앙값 10 cm, 10 cm 이하 68%, 15 cm 18%, 20 cm 이상 14%. 두 줄로 그려진 벽은 없다 **Twin(실차 아님, 12/21):** 32.77 m loop, SLAM 위치 오차 최대 1.7 cm, 벽 cell의 100%가 실제 벽면에서 10 cm 이내 | 지도 1 | `sensor_mapping.launch.py`, `scripts/save_map.sh`(12/19). 벽 두께는 `tools/map_wall_check.py`로 지도에서 계산 | [gate-slam-loop.md](../../build/records/vehicle1/gate-slam-loop.md) |

시연 기록: [run-log.md](../../build/records/vehicle1/run-log.md)

Merge ladder, as it happened:

| Merge | Date | Shown | Not shown, and why |
|---|---|---|---|
| 1 — Electrical + Chassis | 11/23 | **저장소 기록 기준:** vehicle 1 측정값 4개(wheelbase, track, wheel radius, 최소 회전 반경)를 11/23에 commit(윤지상, upstream PR #4로 11/26 merge). 현장에서는 RC 수신기로 차를 제어하는 것까지 시연했다. | firmware는 다음 날(11/24) 저장소에 처음 올라왔고, 11/26의 `firmware/mitt_dbw/TODO.md`는 "코드는 다 썼고 빌드도 되지만 차에서 한 번도 돌려 보지 않았다"고 적고 있다. 조향 오차 1°, loop 200 Hz 등 Merge 1 항목의 실차 측정 기록은 저장소에 없다. 하드웨어 설치가 늦어져 RC 수신기 제어까지만 시연했다. 펌웨어 실차 시험은 그 뒤에 했다(12/10 bench 시험). |
| 2 — Simulation + Software | 11/30 | vehicle 1 twin이 측정 치수로 기동(컨트롤러 2개 active). Nav2가 2.21 m로 계획해 goal 2개 도착(2회 중 2회). functional test 40개. CI에서 build와 test 통과 | sim과 real 비교: 조향 범위·조향 속도·명령 지연은 실차 값이 없었다 |
| 3 — the ADR-SW4 gate | 12/07 | **저장소 기록 기준:** `mitt_hardware`가 합성 DBW로 동작(11/30 테스트 56개 통과, 12/08 63개 통과, 명령 주기 100 Hz). 공식 bringup 테스트 44개 통과. 현장 시연의 기록은 저장소에 없다 | 팀 실험 기록(`docs/experiment-log.md`, PR #2 branch)은 12/08 기준 "실제 Teensy·구동·정지 시험은 NOT RUN", 12/10 기준 "실제 flash는 미확인"이라고 적고 있다. `/mitt/dbw/status` 100 Hz 관측은 Merge 3 뒤인 12/09다(`ros2_ws/setup_env.sh`). 조향 각도 센서 문제로 12/19 카메라 조향 전까지 실차를 구동하지 못했다 |
| 4 — full integration | 12/14 | **저장소 기록 기준:** 당일 vehicle 1용 drive firmware 설정과 실차 Nav2를 전진 전용·0.30 m/s로 제한하는 설정을 commit(김민준, `932a7d1`). 바닥 주행은 이날 하지 못했다. **그 뒤:** 12/19에 카메라 조향 firmware를 올려 조이스틱 주행과 지도 저장, 12/20에 저장한 지도에서 Nav2 goal 주행(전진, 후진)을 했다 | 12/14 시점의 `mitt_hardware/config/vehicles.yaml`은 vehicle 1을 `firmware_drive_verified: false`, `meters_per_tick: 0.0`으로 두고 있었고, 이 설정이면 plugin이 초기화 단계에서 멈춘다. 조향 각도 센서의 자력이 약해 주행 build를 쓸 수 없었다. Nav2 goal은 최종 코드로 3회 시도해 3회 도착했다(전진 2, 후진 1, 사람 개입 0회, 12/20). 20 m drift와 figure-8은 지금도 기록이 없다 |

## 4. Failure analysis

### twin이 22.5°까지 조향하는데, 측정한 회전 반경은 2.10 m였다

- **Observed:** `vehicle:=1` twin의 조향 관절이 주행 중 22.5°까지 꺾였다. 조향한 38.6초 중 13.2초(34%)가 14.2°를 넘었다. wheelbase 0.533 m에서 22.5°는 반경 1.29 m이고, 실차에서 측정한 최소 회전 반경은 2.10 m다.
- **Subsystem:** 차 모델의 조향 한계(`steer_limit_deg`). `mitt_dimensions.yaml`의 추정값 22.5°가 그대로 쓰였고 `vehicle1.yaml`에 측정값이 없다. 측정한 `min_turning_radius`는 Nav2 planner에만 들어가고 조향 관절에는 들어가지 않는다.
- **Evidence:** `docs/build/evidence/merge2-sim-2026-11-28/twin_v1_steering.png`와 README 5절. 조향 step test에서 twin의 lock이 ±22.5°(n = 42, 편차 0): `docs/build/records/vehicle1/gate-twin-vs-vehicle.md`. calibration.md 1.5의 검증(`wheelbase / tan(steer limit)`과 비교)에서 0.81 m 차이.
- **Change:** 11/28에 Chassis에 조향 한계 실측을 요청했다. 각도기로 직접 잰 값은 부정확했고, 조향 각도 센서는 자력이 약해 값을 믿을 수 없었다. 그래서 Chassis가 측정한 회전 반경에서 계산했다(조향각 = atan(wheelbase / 회전 반경)): 좌 약 14.3°(2.10 m), 우 약 15.3°(1.96 m). 핸들에 붙인 ArUco 마커로 읽은 값(약 ±16°)과 1~2° 안에서 맞는다([chassis-measurements.md](../../build/records/vehicle1/chassis-measurements.md) 2절). 계산값이라 `vehicle1.yaml`의 `steer_limit_deg`에는 넣지 않았다. 12/21에 그 값을 실험으로만 넣어 twin을 다시 주행시켰다: 한계를 14.2°로 낮추고 같은 주행 세 가지를 22.5°일 때와 비교했다([twin-steer-limit-2026-12-21](../../build/evidence/twin-steer-limit-2026-12-21/README.md)).
- **Outcome:** **원인과 고치는 방법은 확인했고, main에는 반영하지 않았다.** 한계를 14.2°로 낮추면 twin이 끝까지 꺾고 도는 반경이 1.40 m에서 2.25 m가 되어 실차의 2.10 m와 7% 차이다(22.5°에서는 33% 작았다). 11/28의 창고 world goal 2개는 14.2°에서도 도착했고 경로가 18.09 m에서 22.30 m로 길어졌다. 12/20의 실차 지도 world 주행은 22.5°에서도 12.5°까지만 꺾어서 결과가 같다. main의 twin은 지금도 ±22.5°다: `vehicle1.yaml`은 실차도 쓰는 파일이고, 넣을 값이 바퀴에서 직접 잰 값이 아니라 계산값(14.3°, 15.3°)과 핸들 각도(±16°)뿐이기 때문이다. 그 전까지 twin에서 큰 조향이 필요한 goal의 성공은 실차의 성공으로 볼 수 없다.

### 거부된 `real.launch.py`가 exit status 0으로 끝난다

- **Observed:** `ROS_DOMAIN_ID=0`에서 `ros2 launch mitt_bringup real.launch.py vehicle:=1`을 실행하면 `NOT STARTING THE VEHICLE`을 출력하고 `echo $?`가 0이다. `sim.launch.py`와 `nav2.launch.py`는 같은 상황에서 1이다.
- **Subsystem:** `mitt_bringup/launch/real.launch.py`의 `_refuse()`. `LogInfo` + `Shutdown`으로 끝낸다.
- **Evidence:** `test_launch_refusal.py::test_real_refusal_exits_nonzero`가 xfail. 11/28 로컬에서 수정 전 0, 수정 후 1을 확인.
- **Change:** `_refuse()`가 `RuntimeError`를 내도록 바꾼 commit `3f75a20`을 upstream에 PR로 보냈다(jrkwon/mrider #6). 세 팀이 함께 쓰는 파일이라 fork의 main에서는 고치지 않았다.
- **Outcome:** **고쳐지지 않았다.** PR은 merge되지 않고 닫혔고 upstream 코드는 그대로다. 테스트는 xfail로 남아 있다. fork의 PR #6·#8 뒤에도 이 테스트는 xfail(strict) 그대로다(12/20 실행).

### 추정값 twin이 움직이지 않았는데 `Goal succeeded`가 찍혔다

- **Observed:** `vehicle:=0` twin을 x = 4.90 m에 세운 뒤 3.2 m 떨어진 goal을 주자, 로봇이 움직이지 않은 채 `Reached the goal!`과 `Goal succeeded`가 찍혔다. 조향각과 `/cmd_vel`이 0이었다.
- **Subsystem:** 확인하지 못했다. Nav2(planner 또는 controller)의 범위다.
- **Evidence:** 11/28의 한 차례 실행. 그 실행의 로그는 저장소에 넣지 않았다. 같은 시나리오에서 x = 2.63 m에 세운 두 번은 `Starting point in lethal space!`로 거부됐고, 두 위치 모두 선반 기둥이 footprint 안에 들어오는 자리였다.
- **Change:** 없음. 정지 위치를 x = 4.22 m로 옮기자 두 goal 모두 주행해서 도착했다.
- **Outcome:** **원인을 찾지 못했다.** 재현을 시도하지 않았다. "Goal succeeded"만으로는 차가 goal에 갔다고 볼 수 없다는 것이 남는다. 실차 시연에서는 로그가 아니라 차의 위치로 판정해야 한다.

### MUX에서 Teensy를 선택하면 모터 드라이버가 에러를 냈다

- **Observed:** MUX에서 RC 수신기를 선택하면 제어 명령이 MDDS30에 잘 전달됐다. Teensy를 선택하면 MDDS30이 에러를 표시했다. 두 경우 모두 MUX LED는 선택에 따라 바뀌었다.
- **Subsystem:** RC signal MUX를 거쳐 MDDS30으로 가는 신호 경로. Teensy(pin 2, 3) → MUX(M1, M2), RC 수신기(CH1, CH2) → MUX(S1, S2), MUX(OUT1, OUT2) → MDDS30(RC1, RC2).
- **Evidence:** 구자현이 멀티미터로 MUX OUT 전압을 쟀다. RC 수신기를 선택하면 0.37 V, Teensy를 선택하면 0.25 V였다. Teensy를 MDDS30에 직결하면 문제없이 제어됐다. 그래서 문제는 Teensy 출력이 아니라 MUX를 거치는 경로에 있다. 전압 차이의 원인은 찾지 못했다.
- **Change:** Teensy를 MDDS30에 직결했다. 수동 조작은 노트북에 연결한 Logitech 조이스틱으로 한다.
- **Outcome:** **고치지 못했다.** RC override를 쓸 수 없다. E-stop 버튼은 정상으로 작동한다.

### 조향 각도 센서가 자석을 약하다고 읽고, 토크가 걸리면 축 위에서 미끄러졌다

- **Observed:** 12/09, AS5600이 모든 조향각에서 "자석 약함"(ML) 비트를 세웠고 AGC(자동 이득)가 최대인 128이었다. 그래도 원시값은 왼쪽 끝에서 오른쪽 끝까지 약 710–1023을 반복해서 읽었다. 그 뒤 조향 모터에 토크가 걸리면 센서가 축 위에서 미끄러졌다.
- **Subsystem:** 조향 각도 센서(AS5600)와 자석의 장착.
- **Evidence:** 칩의 status 레지스터(ML 비트)와 AGC 값, 원시값 범위의 반복성. 구자현이 조향을 고정한 채 차체에 충격을 주자 센서 값이 튀었다. 바퀴는 움직이지 않았으므로 원인은 센서와 자석의 장착 쪽이다. 기록은 `firmware/mitt_dbw/src/hw.cpp`, `control.cpp`의 주석과 `scripts/steer_cam.py`에 있고, 원시 로그는 저장소에 없다.
- **Change:** 12/10, `MITT_ACCEPT_WEAK_MAGNET`으로 약한 자석을 받아들였다. 12/19, 조향 루프가 카메라 각도를 쓰도록 바꿨다(`MITT_CAMERA_STEER`). 노트북 카메라가 조향 기구에 붙인 ArUco 마커의 roll을 읽어 `/mitt/dbw/steer_camera`로 보낸다. 500 ms 넘게 각도가 오지 않으면 펌웨어는 각도를 믿지 않는다.
- **Outcome:** **우회만 했다.** 카메라 각도로 조향 제어가 동작했다. 남은 문제는 세 가지다. 조향이 노트북과 카메라에 의존한다. Nav2를 함께 켜면 카메라 각도가 약 10 Hz로 떨어진다. AS5600 자체는 지금도 조향 제어에 쓸 수 없다.

### 구동 인코더의 Hall A가 바퀴 자석을 감지하지 못했다

- **Observed:** 12/10, 구동 인코더의 두 채널 중 Hall A가 바퀴 자석을 전혀 감지하지 못했다. Hall B는 정상으로 감지했다.
- **Subsystem:** 구동 인코더의 Hall A 센서.
- **Evidence:** 구자현이 확인한 결과, Hall A 센서 자체의 하드웨어 문제였다. 같은 배선의 Hall B는 정상이었다. 교체할 예비 센서가 없었다.
- **Change:** B 채널만 쓰고 edge 하나를 2 count로 센다. 방향은 마지막 구동 명령의 부호로 정한다(`MITT_ENC_SINGLE_B`). B 입력은 control loop(250 Hz)에서 읽고, 2 tick(8 ms) 연속 같은 값일 때만 새 값으로 받는다.
- **Outcome:** **우회만 했다.** B 채널로 거리는 센다. 정지 상태에서 문제가 없음을 확인했다. 한 채널이라 회전 방향은 측정하지 못한다. 그래서 손으로 밀거나 차가 뒤로 구르면 반대 방향으로 센다.

### 엔코더 링의 구멍에 자석이 들어가지 않았다

- **Observed:** upstream 그대로 뽑은 엔코더 링(자석 구멍 Ø4.9)과 구멍을 Ø5.1로 키운 링 모두 Ø5 × 2 자석이 들어가지 않았다.
- **Subsystem:** 구동 엔코더의 자석 링(`cad/drive_encoder_carrier.scad`)과 3D 출력.
- **Evidence:** 링을 눕혀 뽑으면 자석 구멍이 가로 구멍이 되어 윗부분이 처진다. upstream 파일의 출력 주석도 "slightly flattened"라고 적고 있다. 두께 6.0 mm 링에서 Ø5.1 구멍은 위아래 벽이 0.45 mm뿐이라 더 키울 수 없었다([chassis-measurements.md](../../build/records/vehicle1/chassis-measurements.md) 5절).
- **Change:** 링 두께를 6.5 mm로 늘리고, 구멍 Ø5.0 / 5.1 / 5.2 / 5.3을 시험 출력해 Ø5.1을 골랐다(`cad/vehicle1/build.sh`). 노즈 끝과 바퀴 사이 틈(8.0 mm) 양쪽에 0.75 mm씩 남는다.
- **Outcome:** **고쳤다.** 6.5 mm 링에 자석을 넣어 차에 달았다. 링과 홀센서 사이의 실제 간격은 재지 않았다.

### 킹핀 캡이 볼트 머리에서 헐거웠다

- **Observed:** upstream 값(육각 구멍 13.6 mm)으로 뽑은 킹핀 캡이 볼트 머리에서 흔들렸다. AS5600은 자석이 축 중심에서 벗어나면 각도를 잘못 읽는다.
- **Subsystem:** 킹핀 자석 캡(`cad/steering_magnet_cap.scad`)의 `HEAD_AF`.
- **Evidence:** 처음 잰 볼트 머리 13.3 mm가 잘못 읽은 값이었다. 다시 재니 12.9–13.0 mm였다. 출력물은 구멍이 설계보다 약 0.3 mm 작게 나왔다([chassis-measurements.md](../../build/records/vehicle1/chassis-measurements.md) 4–5절).
- **Change:** 육각 구멍 13.4, 13.3, 13.0–13.2 mm를 차례로 뽑아 끼워 봤고, 13.0 mm를 골랐다.
- **Outcome:** **고쳤다.** 13.0 mm 캡을 차에 달았다. 그래도 조향 각도 센서의 자력 문제는 남았다(위 22.5° 항목).

### 카메라 조향각이 Nav2와 함께 돌 때 끊긴다

- **Observed:** Nav2와 RViz를 함께 띄우면 조향 카메라 node가 약 10 Hz로 떨어지고, 각도 사이의 간격이 firmware의 한계 500 ms에 가까워졌다. 시작 직후의 부하에서는 firmware가 조향각 fault를 냈다.
- **Subsystem:** `scripts/steer_cam.py`(Software)와 firmware의 `MITT_CAMERA_STEER` 조향 loop(Electrical).
- **Evidence:** `scripts/steer_cam.py` 머리말의 2026-12-20 기록. 조이스틱 지연 gate에서도 지연 약 130 ms 중 약 100 ms가 카메라 인식이다([gate-joystick-latency.md](../../build/records/vehicle1/gate-joystick-latency.md)).
- **Change:** 마커를 마지막 위치 주변만 잘라서 찾고(놓쳤을 때만 전체 화면), RViz용 화면을 640×480, 3 Hz로 줄였다. V4L2 buffer를 1 frame으로 줄이는 것은 frame rate가 5 Hz로 반이 되어 쓰지 않았다. 직진 기준각도 다시 잡았다(−0.98° → −4.72°).
- **Outcome:** **부분적으로 고쳤다.** 12/20에 Nav2 goal 주행을 했다. 바꾼 뒤의 주기와 간격을 수치로 다시 재지는 않았다.

### Failures we did not fix

- 위 Simulation의 세 가지 모두.
- sim과 real 비교의 세 항목(조향 범위, 조향 속도 한계, 명령 지연)을 실차에서 재지 못했다. 조향 범위는 회전 반경에서 계산한 값(좌 14.3°, 우 15.3°)만 있다. 조향 속도와 명령 지연은 조향 각도 센서의 자력이 약해 재지 못했다.
- `colcon test`가 linter 65건 때문에 깨끗하지 않다.
- AS5600: 카메라로 우회했을 뿐, 센서는 지금도 조향 제어에 쓸 수 없다.
- 구동 인코더: Hall A 센서가 고장 났고 예비가 없었다. B 한 채널이라 회전 방향을 측정하지 못한다.
- MUX 전환: Teensy를 선택하면 MDDS30이 에러를 내는 원인을 찾지 못했다. 그래서 MDDS30을 Teensy에 직결했고, RC override를 쓸 수 없다.
- 조종기 override 두 층을 시연하지 못했다. i-BUS는 15번 핀에 연결했지만 Teensy가 값을 받지 못해 제거했고, E-stop 감지선은 20번 핀에 연결했지만 값이 제대로 들어오지 않아 제거했다.
- IMU(BNO085)에 전원이 공급되지 않는다. 전원을 넣어도 IMU 보드의 전원 LED가 켜지지 않아 검출되지 않는다. 전원 경로의 어느 지점에서 끊기는지는 찾지 못했다. EKF는 wheel odometry만 쓴다.
- Odometry의 20 m drift와 figure-8 heading을 재지 못했다. Nav2 goal은 최종 코드로 3회만 시도했다(3회 성공). 장애물, 다른 장소, 더 긴 거리에서는 시험하지 않았다.

## 5. Reproduction

1. Clone https://github.com/dongguekim-rgb/mrider at the commit in the header.
2. `docs/course/environment.md`대로 ROS 2 Humble, Gazebo Harmonic, `gz_ros2_control`(source)을 준비한다.
3. Build와 test:

   ```bash
   cd ros2_ws && source setup_env.sh
   colcon build --symlink-install
   colcon test --packages-select mitt_bringup \
     --ctest-args -R 'test_vehicle_geometry|test_launch_refusal'
   colcon test-result --test-result-base build/mitt_bringup --verbose
   ```

4. vehicle 1의 twin과 Nav2 goal:

   ```bash
   ros2 launch mitt_bringup sim.launch.py vehicle:=1 gz_args:="-r -s"
   ros2 launch mitt_navigation slam.launch.py
   ros2 launch mitt_navigation nav2.launch.py vehicle:=1
   bash docs/build/evidence/merge2-sim-2026-11-28/tools/run_twin.sh 1 /tmp/twin_v1   # 위 셋과 goal 2개를 한 번에
   ```

5. twin의 조향 범위, 조향 속도, 명령 지연:

   ```bash
   ros2 launch mitt_bringup sim.launch.py vehicle:=1 gz_args:="-r -s" x:=3.5 y:=1.3
   python3 docs/build/records/vehicle1/tools/steer_step_test.py --out twin.csv --trials 21
   python3 docs/build/records/vehicle1/tools/steer_step_analyze.py twin.csv
   ```

6. vehicle 1에 펌웨어 올리기. ROS를 불러오지 않은 새 터미널에서 한다:

   ```bash
   cd firmware/mitt_dbw
   pio run -e vehicle1_drive -t upload
   ```

   이 빌드는 조향각을 카메라에서 받는다. 차를 움직이기 전에 `scripts/steer_cam.py`가 돌고 있어야 한다.

7. 지도 만들기와 저장(vehicle 1, 노트북은 차 위):

   ```bash
   export MITT_VEHICLE=1 && source ros2_ws/setup_env.sh
   ros2 launch mitt_bringup sensor_mapping.launch.py vehicle:=1 rviz:=true
   scripts/save_map.sh test_course        # 다른 터미널, mapping이 켜진 상태에서
   ```

8. 저장한 지도에서 자율주행:

   ```bash
   scripts/drive.sh map:=$PWD/config/maps/test_course_20261219_202702_clean.yaml
   ```

   한 사람이 E-stop 앞에 선다. RViz의 2D Pose Estimate로 차가 놓인 위치와 방향을 찍으면 DBW가 arm되고, 2D Goal Pose로 목적지를 준다. 한 장으로 모은 설명은 [.github/README.md](../../../.github/README.md)에 있다.

What is set outside the repository (udev rules, exported variables, firmware build options):

- twin 쪽: 없음. `gz_ros2_control`은 저장소 밖에서 clone한다(commit을 environment.md 6절과 CI가 고정).
- 실차 쪽:
  - `sudo scripts/setup_sensor_laptop.sh`: udev 규칙(`/dev/mitt_lidar`, `/dev/mitt_camera`)과 그룹. `scripts/setup_dbw_laptop.sh`: micro-ROS agent를 `~/uros_ws`에 build.
  - `export MITT_VEHICLE=1`(domain 11).
  - firmware build 옵션은 `platformio.ini`의 `vehicle1_drive`에 있다.
  - `steer_kp`, `steer_ki`는 `drive.launch.py`가 시작할 때 `ros2 param set`으로 Teensy의 RAM에 넣는다(EEPROM에 저장하지 않음). `drive_m_per_tick` 0.01866은 EEPROM에 저장했다.
  - 조향 카메라의 직진 기준각 −4.72°는 `scripts/steer_cam.py`의 기본값이다. 카메라나 마커를 다시 달면 다시 잡아야 한다.

What a reader outside the track got stuck on when they followed this:

Simulation track이 Software의 `mitt_hardware/README.md`를 새 clone에서 차 없이 따라 했다(2026-12-19, [readme-run-2026-12-19.md](../../build/records/vehicle1/readme-run-2026-12-19.md)).

- `colcon test --return-code-on-test-failure`가 exit status 1로 끝난다. 실패는 전부 linter인데 README에 그 말이 없어 빌드가 깨진 것으로 읽힌다.
- micro-ROS agent(`~/uros_ws`)를 `scripts/setup_dbw_laptop.sh`로 먼저 설치해야 한다는 순서가 단계 목록에 드러나지 않는다.
- 새 clone에는 `gz_ros2_control`이 없다. twin을 띄우려면 `docs/course/environment.md` 6절대로 따로 받아야 한다.
- 실차 단계(6–8)를 track 밖의 사람이 처음부터 따라 해 본 기록은 없다.

## AI assistance

- **Simulation & Validation (김동규):** Claude Code(Anthropic)를 사용했다. functional test 코드, CI 단계, twin 실행·기록·그림 스크립트, 조향 step test 스크립트, gate 기록과 이 보고서의 Simulation 부분 초안을 작성하는 데 썼다. `real.launch.py`의 exit status 수정 commit도 같은 도구로 작성했다. 실행 결과와 숫자는 이 PC에서 돌려 얻은 것이다.
- **Electrical & Firmware (구자현):** Claude Code(Anthropic)를 사용했다. 회로 배선, 펌웨어 작성, 이 보고서의 Electrical 부분 초안에 썼다. 12/21에는 gate 기록(override, 지연 절차)과 bring-up 표의 문장, 측정 스크립트(`docs/build/records/vehicle1/tools/failsafe_setup.sh`, `failsafe_test.py`, `latency_test.py`, `camera_latency_test.py`)와 `mitt_hardware` 수정(`encoder_jump_stop`, `faults_only_in_autonomous`)을 작성하는 데 썼다. 기록에 들어간 결과와 사실은 담당자가 직접 확인한 것이다. 하드웨어 제작·설치와 실차 시험·측정은 직접 했다.
- **Chassis & Measurement (윤지상):** Claude Code(Anthropic)를 사용했다. OpenSCAD 부품(홀센서 브래킷, LiDAR 캡, 카메라 마운트)과 upstream 부품에 넘길 `-D` 값, `build.sh`, 실측 기록과 이 보고서의 Chassis 부분 초안을 작성하는 데 썼다. 치수는 직접 쟀고, 출력물은 직접 뽑아 끼워 봤다. Onshape 부품(holder1, holder2, cam-lidar-mount)은 직접 설계했다.
- **Software & Autonomy (김민준):** Codex(OpenAI)를 사용했다. 구현, 테스트, 문서 작성을 보조하는 데 썼다. 담당자가 확인했다(12/20). 문장은 담당자가 자기 branch `sw/software-autonomy`의 `docs/experiment-log.md`와 `mitt_hardware/README.md`에 적은 선언을 팀장이 옮겼다("Codex로 구현·테스트·문서 작성을 보조했다. … 실차 보정값을 임의로 생성하지 않았다"). PR #8의 개인 보고서에는 이 항목이 없다.
