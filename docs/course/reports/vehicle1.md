# Vehicle 1 — Final Report

> **초안 (2026-12-19).** Simulation & Validation 부분과 저장소에서 확인되는 사실만 채웠다.
> `<…>`로 둔 곳은 담당 track이 **각자 branch를 만들어 PR로** 채운다. 제출 전에 이 상자를 지운다.

| | |
|---|---|
| Team | 한슬라 (Team 1) |
| Members and tracks | 구자현 — Electrical & Firmware, 윤지상 — Chassis & Measurement, 김동규 — Simulation & Validation (팀장), 김민준 — Software & Autonomy |
| Fork | https://github.com/dongguekim-rgb/mrider |
| Fork commit this report describes | `<제출 시점의 main commit>` |
| Firmware commit on the vehicle | `<차에 올린 firmware의 commit>` |
| Bring-up stage passed | `<0–5>`, on `<date>` |

## 1. Approach

`<팀이 만들려던 것을 track별로, 그리고 그 뒤 달라진 것>`

**Simulation & Validation.** 처음 목표는 teams.md의 다섯 가지였다: functional test와 launch test, CI에서의 build와 test, sim과 real의 10% 일치, `mitt_bench`, 실제 시험 공간과 같은 world. 실제로 한 것은 앞의 둘과 세 번째의 twin 쪽 절반이다. `mitt_bench`는 Electrical이 작성했고, 시험 공간 world는 만들지 않았다.

**Chassis & Measurement.** 처음 목표는 차체 치수와 최소 회전 반경을 재서 `vehicle1.yaml`에 넣고, 조향 각도 센서, 구동 엔코더, 카메라, LiDAR를 차에 다는 것이었다. 측정값 4개와 센서 장착 부품은 했다. 달라진 것은 세 가지다. 카메라와 LiDAR는 2020 마스트 대신 앞 본네트에 달았다. upstream의 엔코더 링과 킹핀 캡은 우리 프린터에 맞춰 치수를 바꿨다. 조향 한계는 직접 재지 못해 회전 반경에서 계산했다. verification gate V1–V3(조향 모터 stall 전류, 센서 축 travel, 축 지름)는 하지 않았다.

## 2. Implementation

### Electrical & Firmware

`<fork에 있는 것, 만든 사람, 설계 문서와 다른 점>`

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
| gate 기록 3개와 측정 스크립트 | `docs/build/records/vehicle1/` |

설계 문서와 다른 점:

- **launch test가 없다.** 추가한 테스트는 Gazebo를 띄우지 않는다. "launch 파일이 실제로 뜨는가"는 테스트하지 않고, 잘못된 인자를 거부하는지만 본다. twin 기동은 손으로 확인했다.
- **CI는 linter를 강제하지 않는다.** upstream의 launch 파일이 flake8과 pep257에서 이미 실패하기 때문에 linter 단계를 `continue-on-error`로 두었다.
- **시험 공간 world와 30 m loop closure gate는 하지 않았다.** twin은 `depot.sdf`에서만 돌렸다.
- `mitt_bench`는 Simulation의 산출물로 적혀 있으나 구자현이 작성했다.

### Software & Autonomy

`<fork에 있는 것, 만든 사람, 설계 문서와 다른 점>`

## 3. Results

| Gate | Target | Measured | Trials | Procedure and conditions | Raw data |
|---|---|---|---|---|---|
| `colcon build && colcon test` | clean, non-linter tests | build 성공(10개 패키지). 315개 중 실패 63, 전부 linter(flake8, pep257). **기능 테스트 실패 0** | 로컬 1 | `colcon build && colcon test`, PR #6과 upstream을 merge한 main, Humble, Gazebo Harmonic | [gate-colcon-build-test.md](../../build/records/vehicle1/gate-colcon-build-test.md) |
| `/mitt/dbw/status` rate | ≥ 50 Hz | `<>` | | | [gate-dbw-status-rate.md](../../build/records/vehicle1/gate-dbw-status-rate.md) |
| USB session dropouts | 0 over ≥ 30 min | `<>` | | | [gate-dbw-status-rate.md](../../build/records/vehicle1/gate-dbw-status-rate.md) |
| Joystick to wheel latency | ≤ 100 ms p95 | `<>` | | | [gate-joystick-latency.md](../../build/records/vehicle1/gate-joystick-latency.md) |
| Same launch, sim and hardware | plugin only | **미측정.** sim 쪽은 실행해 기록, real 쪽은 launch 파일을 읽어 비교 | sim 1 | `ros2 node list`, `ros2 control list_controllers` | [gate-same-launch-sim-hardware.md](../../build/records/vehicle1/gate-same-launch-sim-hardware.md) |
| Twin vs vehicle | within 10% | wheelbase 0%. **조향 범위, 조향 속도, 명령 지연은 실차 값이 없어 비교 못 함**(각도기 없음, 조향 각도 센서의 자력 문제). twin: ±22.5°, 1.00 rad/s, 지연 median 20 ms | twin n = 42 | 조향 step test, headless twin | [gate-twin-vs-vehicle.md](../../build/records/vehicle1/gate-twin-vs-vehicle.md) |
| Odometry drift, 20 m straight | ≤ 2% | `<>` | | | [gate-odometry.md](../../build/records/vehicle1/gate-odometry.md) |
| Heading after 20 m figure-8 | ≤ 5° | `<>` | | | [gate-odometry.md](../../build/records/vehicle1/gate-odometry.md) |
| SLAM loop | ≥ 30 m, walls within 10 cm | `<>` | | | [gate-slam-loop.md](../../build/records/vehicle1/gate-slam-loop.md) |

시연 기록: [run-log.md](../../build/records/vehicle1/run-log.md)

Merge ladder, as it happened:

| Merge | Date | Shown | Not shown, and why |
|---|---|---|---|
| 1 — Electrical + Chassis | 11/23 | **저장소 기록 기준:** vehicle 1 측정값 4개(wheelbase, track, wheel radius, 최소 회전 반경)를 11/23에 commit(윤지상, upstream PR #4로 11/26 merge). 【현장에서 보여 준 것: 구자현·윤지상 확인】 | firmware는 다음 날(11/24) 저장소에 처음 올라왔고, 11/26의 `firmware/mitt_dbw/TODO.md`는 "코드는 다 썼고 빌드도 되지만 차에서 한 번도 돌려 보지 않았다"고 적고 있다. 조향 오차 1°, loop 200 Hz 등 Merge 1 항목의 실차 측정 기록은 저장소에 없다. 【이유: 구자현 확인】 |
| 2 — Simulation + Software | 11/30 | vehicle 1 twin이 측정 치수로 기동(컨트롤러 2개 active). Nav2가 2.21 m로 계획해 goal 2개 도착(2회 중 2회). functional test 40개. CI에서 build와 test 통과 | sim과 real 비교: 조향 범위·조향 속도·명령 지연은 실차 값이 없었다 |
| 3 — the ADR-SW4 gate | 12/07 | **저장소 기록 기준:** `mitt_hardware`가 합성 DBW로 동작(11/30 테스트 56개 통과, 12/08 63개 통과, 명령 주기 100 Hz). 공식 bringup 테스트 44개 통과. 【현장에서 보여 준 것: 김민준·구자현 확인】 | 팀 실험 기록(`docs/experiment-log.md`, PR #2 branch)은 12/08 기준 "실제 Teensy·구동·정지 시험은 NOT RUN", 12/10 기준 "실제 flash는 미확인"이라고 적고 있다. `/mitt/dbw/status` 100 Hz 관측은 Merge 3 뒤인 12/09다(`ros2_ws/setup_env.sh`). 【이유: 김민준·구자현 확인】 |
| 4 — full integration | 12/14 | **저장소 기록 기준:** 당일 vehicle 1용 drive firmware 설정과 실차 Nav2를 전진 전용·0.30 m/s로 제한하는 설정을 commit(김민준, `932a7d1`). 【현장에서 보여 준 것: teleop / 지도 / Nav2 goal 중 무엇까지 했는지 확인】 | `mitt_hardware/config/vehicles.yaml`이 vehicle 1을 `firmware_drive_verified: false`, `meters_per_tick: 0.0`으로 두고 있고, README는 이 설정이면 plugin이 초기화 단계에서 멈춘다고 적고 있다. 저장된 지도와 바닥 주행 기록은 저장소에 없다. 조향 각도 센서의 자력이 약한 문제가 있다. 【이유: 김민준·구자현 확인】 |

## 4. Failure analysis

### twin이 22.5°까지 조향하는데, 측정한 회전 반경은 2.10 m였다

- **Observed:** `vehicle:=1` twin의 조향 관절이 주행 중 22.5°까지 꺾였다. 조향한 38.6초 중 13.2초(34%)가 14.2°를 넘었다. wheelbase 0.533 m에서 22.5°는 반경 1.29 m이고, 실차에서 측정한 최소 회전 반경은 2.10 m다.
- **Subsystem:** 차 모델의 조향 한계(`steer_limit_deg`). `mitt_dimensions.yaml`의 추정값 22.5°가 그대로 쓰였고 `vehicle1.yaml`에 측정값이 없다. 측정한 `min_turning_radius`는 Nav2 planner에만 들어가고 조향 관절에는 들어가지 않는다.
- **Evidence:** `docs/build/evidence/merge2-sim-2026-11-28/twin_v1_steering.png`와 README 5절. 조향 step test에서 twin의 lock이 ±22.5°(n = 42, 편차 0): `docs/build/records/vehicle1/gate-twin-vs-vehicle.md`. calibration.md 1.5의 검증(`wheelbase / tan(steer limit)`과 비교)에서 0.81 m 차이.
- **Change:** 11/28에 Chassis에 조향 한계 실측을 요청했다. 각도기로 직접 잰 값은 부정확했고, 조향 각도 센서는 자력이 약해 값을 믿을 수 없었다. 그래서 Chassis가 측정한 회전 반경에서 계산했다(조향각 = atan(wheelbase / 회전 반경)): 좌 약 14.3°(2.10 m), 우 약 15.3°(1.96 m). 핸들에 붙인 ArUco 마커로 읽은 값(약 ±16°)과 1~2° 안에서 맞는다([chassis-measurements.md](../../build/records/vehicle1/chassis-measurements.md) 2절). 계산값이라 `vehicle1.yaml`의 `steer_limit_deg`에는 넣지 않았다.
- **Outcome:** **고치지 못했다.** twin은 지금도 ±22.5°, 반경 1.29 m로 돈다. twin에서 성공한 goal이 실차에서도 성공한다고 볼 수 없다. 실차의 조향 한계는 계산값(14.3°, 15.3°)과 핸들 각도(±16°)만 있고, 바퀴에서 직접 잰 값은 없다.

### 거부된 `real.launch.py`가 exit status 0으로 끝난다

- **Observed:** `ROS_DOMAIN_ID=0`에서 `ros2 launch mitt_bringup real.launch.py vehicle:=1`을 실행하면 `NOT STARTING THE VEHICLE`을 출력하고 `echo $?`가 0이다. `sim.launch.py`와 `nav2.launch.py`는 같은 상황에서 1이다.
- **Subsystem:** `mitt_bringup/launch/real.launch.py`의 `_refuse()`. `LogInfo` + `Shutdown`으로 끝낸다.
- **Evidence:** `test_launch_refusal.py::test_real_refusal_exits_nonzero`가 xfail. 11/28 로컬에서 수정 전 0, 수정 후 1을 확인.
- **Change:** `_refuse()`가 `RuntimeError`를 내도록 바꾼 commit `3f75a20`을 upstream에 PR로 보냈다(jrkwon/mrider #6). 세 팀이 함께 쓰는 파일이라 fork의 main에서는 고치지 않았다.
- **Outcome:** **고쳐지지 않았다.** PR은 merge되지 않고 닫혔고 upstream 코드는 그대로다. 테스트는 xfail로 남아 있다. `<PR #6이 real.launch.py를 고쳤다면 그 결과>`

### 추정값 twin이 움직이지 않았는데 `Goal succeeded`가 찍혔다

- **Observed:** `vehicle:=0` twin을 x = 4.90 m에 세운 뒤 3.2 m 떨어진 goal을 주자, 로봇이 움직이지 않은 채 `Reached the goal!`과 `Goal succeeded`가 찍혔다. 조향각과 `/cmd_vel`이 0이었다.
- **Subsystem:** 확인하지 못했다. Nav2(planner 또는 controller)의 범위다.
- **Evidence:** 11/28의 한 차례 실행. 그 실행의 로그는 저장소에 넣지 않았다. 같은 시나리오에서 x = 2.63 m에 세운 두 번은 `Starting point in lethal space!`로 거부됐고, 두 위치 모두 선반 기둥이 footprint 안에 들어오는 자리였다.
- **Change:** 없음. 정지 위치를 x = 4.22 m로 옮기자 두 goal 모두 주행해서 도착했다.
- **Outcome:** **원인을 찾지 못했다.** 재현을 시도하지 않았다. "Goal succeeded"만으로는 차가 goal에 갔다고 볼 수 없다는 것이 남는다. 실차 시연에서는 로그가 아니라 차의 위치로 판정해야 한다.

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

### `<실차에서 난 failure: Electrical, Software가 추가>`

- **Observed:**
- **Subsystem:**
- **Evidence:**
- **Change:**
- **Outcome:**

### Failures we did not fix

- 위 세 가지 모두.
- sim과 real 비교의 세 항목(조향 범위, 조향 속도 한계, 명령 지연)을 실차에서 재지 못했다. 조향 범위는 회전 반경에서 계산한 값(좌 14.3°, 우 15.3°)만 있다. 조향 속도와 명령 지연은 조향 각도 센서의 자력이 약해 재지 못했다.
- `colcon test`가 linter 63건 때문에 깨끗하지 않다.
- `<>`

## 5. Reproduction

1. Clone https://github.com/dongguekim-rgb/mrider at `<commit>`.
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

6. `<실차: firmware 빌드와 업로드, real.launch.py vehicle:=1 use_sim_time:=false, 저장한 지도와 차를 놓은 방법>`

What is set outside the repository (udev rules, exported variables, firmware build options):

- twin 쪽: 없음. `gz_ros2_control`은 저장소 밖에서 clone한다(commit을 environment.md 6절과 CI가 고정).
- `<실차: udev 규칙, MITT_VEHICLE=1, firmware build 옵션, ros2 param set으로 넣은 값>`

What a reader outside the track got stuck on when they followed this:

Simulation track이 Software의 `mitt_hardware/README.md`를 새 clone에서 차 없이 따라 했다(2026-12-19, [readme-run-2026-12-19.md](../../build/records/vehicle1/readme-run-2026-12-19.md)).

- `colcon test --return-code-on-test-failure`가 exit status 1로 끝난다. 실패는 전부 linter인데 README에 그 말이 없어 빌드가 깨진 것으로 읽힌다.
- micro-ROS agent(`~/uros_ws`)를 `scripts/setup_dbw_laptop.sh`로 먼저 설치해야 한다는 순서가 단계 목록에 드러나지 않는다.
- 새 clone에는 `gz_ros2_control`이 없다. twin을 띄우려면 `docs/course/environment.md` 6절대로 따로 받아야 한다.
- `<실차 단계를 따라 한 사람이 막힌 곳>`

## AI assistance

- **Simulation & Validation (김동규):** Claude Code(Anthropic)를 사용했다. functional test 코드, CI 단계, twin 실행·기록·그림 스크립트, 조향 step test 스크립트, gate 기록과 이 보고서의 Simulation 부분 초안을 작성하는 데 썼다. `real.launch.py`의 exit status 수정 commit도 같은 도구로 작성했다. 실행 결과와 숫자는 이 PC에서 돌려 얻은 것이다.
- **Chassis & Measurement (윤지상):** Claude Code(Anthropic)를 사용했다. OpenSCAD 부품(홀센서 브래킷, LiDAR 캡, 카메라 마운트)과 upstream 부품에 넘길 `-D` 값, `build.sh`, 실측 기록과 이 보고서의 Chassis 부분 초안을 작성하는 데 썼다. 치수는 직접 쟀고, 출력물은 직접 뽑아 끼워 봤다. Onshape 부품(holder1, holder2, cam-lidar-mount)은 직접 설계했다.
- `<Electrical, Software: 사용한 도구와 용도. 없으면 none>`
