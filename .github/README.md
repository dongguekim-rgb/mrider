# MRider vehicle 1 — 한슬라 팀

> 이 저장소는 [`jrkwon/mrider`](https://github.com/jrkwon/mrider)의 **팀 fork**입니다.
> 원본 프로젝트 설명은 루트의 [README.md](../README.md)와 [문서 사이트](https://jrkwon.github.io/mrider/)에 있습니다.
> 이 페이지는 **vehicle 1로 지도를 만들고 자율주행을 돌리는 방법**을 한곳에 모은 것입니다.

| | |
|---|---|
| 차량 | **vehicle 1** · ROS domain **11** |
| 팀 | 구자현 (Electrical & Firmware) · 윤지상 (Chassis & Measurement) · 김동규 (Simulation & Validation, 팀장) · 김민준 (Software & Autonomy) |
| 최종 보고서 | [docs/course/reports/vehicle1.md](../docs/course/reports/vehicle1.md) |
| 측정 기록 | [docs/build/records/vehicle1/](../docs/build/records/vehicle1/) |

---

## 한눈에 보기

```bash
# 0. 처음 한 번: 노트북 준비와 빌드
sudo scripts/setup_sensor_laptop.sh          # LiDAR·카메라 드라이버, udev, 그룹 (다시 로그인)
scripts/setup_dbw_laptop.sh                  # micro-ROS agent (~/uros_ws)
cd ros2_ws && colcon build --symlink-install && cd ..

# 1. firmware (ROS를 source하지 않은 새 터미널, 바퀴를 띄운 상태)
cd firmware/mitt_dbw && pio run -e vehicle1_drive -t upload && cd ../..

# 2. 지도 만들기 → 3. 지도 저장
ros2 launch mitt_bringup sensor_mapping.launch.py vehicle:=1 rviz:=true
scripts/save_map.sh test_course

# 4. 저장한 지도로 자율주행 (RViz에서 2D Pose Estimate → 2D Goal Pose)
scripts/drive.sh map:=$PWD/config/maps/test_course_20261219_202702_clean.yaml
```

ROS를 쓰는 **모든 터미널**에서 먼저 실행합니다. (`drive.sh`, `save_map.sh`는 스스로 합니다.)

```bash
export MITT_VEHICLE=1
source ros2_ws/setup_env.sh        # ROS_DOMAIN_ID=11, ROS_LOCALHOST_ONLY=0
echo "$ROS_DOMAIN_ID"              # 11
```

---

## 1. Firmware

차에 올리는 것은 **`vehicle1_drive`** 빌드입니다(2026-12-19 flash, HEX SHA-256 `177ff771…`).

| 빌드 | 쓰는 곳 |
|---|---|
| `vehicle1_drive` | 바닥 주행. 물리 E-stop이 구동 전원을 끊고, 노트북이 `/mitt_dbw/arm`으로 구동을 허용하며, **조향 루프가 카메라 각도를 씁니다** |
| `vehicle1` | 바퀴를 띄운 시험 전용. RC·E-stop 감지를 확인하지 않습니다 |

빌드 옵션의 뜻은 [`firmware/mitt_dbw/platformio.ini`](../firmware/mitt_dbw/platformio.ini)의 주석에 있습니다.

## 2. 카메라 조향 (조향 센서 대신)

조향축의 각도 센서(AS5600)가 자력이 약하고 토크가 걸리면 축 위에서 미끄러져서, **핸들에 붙인 ArUco 마커를 카메라로 읽어 조향각으로 씁니다.**

```
USB 카메라 → scripts/steer_cam.py → /mitt/dbw/steer_camera (rad, + = 왼쪽) → Teensy 조향 루프
```

- 마커: `DICT_4X4_50`, id 1. 직진 기준각 `--centre-deg -4.72`(2026-12-20 재설정)
- 마커가 잠깐 가려지면 마지막 각도를 유지하고, **500 ms 넘게 각도가 오지 않으면 firmware가 조향 오류로 멈춥니다**
- `scripts/drive.sh`는 이 노드를 자동으로 띄웁니다(`camera_steer:=true`). 다른 방법으로 차를 움직일 때는 따로 실행합니다

```bash
python3 scripts/steer_cam.py        # 조향 카메라 노드
scripts/steer_view.sh               # 터미널에서 조향각·모드·fault 보기 (듣기만 함)
scripts/steer_calib.sh              # 조향 영점 (DBW 부팅마다, ESTOP 상태에서)
```

## 3. 지도 만들기

LiDAR와 차체 좌표로 지도를 만듭니다. 구동 컨트롤러는 띄우지 않습니다([`mitt_hardware/README.md`](../ros2_ws/src/mitt_hardware/README.md)).

```bash
ros2 launch mitt_bringup sensor_mapping.launch.py vehicle:=1 rviz:=true
```

- 차는 천천히 몰고, **이미 지나간 길로 돌아와서 루프를 닫습니다.** 조이스틱 주행은 [`mitt_control/launch/joy_dbw.launch.py`](../ros2_ws/src/mitt_control/launch/joy_dbw.launch.py)입니다(F710: LB를 누른 채 왼쪽 스틱 속도, 오른쪽 스틱 조향).
- 차체와 LiDAR 거치대에서 돌아온 반사는 걸러서 `/mapping/scan`으로 씁니다([`vehicle1_scan_mask.yaml`](../ros2_ws/src/mitt_localization/config/vehicle1_scan_mask.yaml)).

다 돌았으면, 매핑이 켜져 있는 상태에서 저장합니다.

```bash
scripts/save_map.sh test_course
```

`config/maps/test_course_<날짜>_<시각>.pgm/.yaml`(원본)과 `_clean`(작은 잡음을 지운 것)이 생깁니다.

**저장된 지도**

| 파일 | 내용 |
|---|---|
| [`config/maps/test_course_20261219_202702_clean.yaml`](../config/maps/test_course_20261219_202702_clean.yaml) | 12/19 지도, 잡음 제거본 |
| [`config/maps/test_course_20261219_202702.yaml`](../config/maps/test_course_20261219_202702.yaml) | 12/19 지도, 원본 (409 × 233셀, 0.05 m/셀) |
| [`config/maps/test_course.yaml`](../config/maps/test_course.yaml) | 이전 지도 |

## 4. 자율주행

```bash
scripts/drive.sh map:=$PWD/config/maps/test_course_20261219_202702_clean.yaml
```

`map:=`을 빼면 `config/maps/`에서 **수정 시각이 가장 최근인** `.yaml`을 씁니다. 새로 clone하면 모든 파일의 시각이 같아지므로 **지도를 명시하는 것을 권합니다.**

`drive.sh`가 순서대로 띄우는 것([`drive.launch.py`](../ros2_ws/src/mitt_bringup/launch/drive.launch.py)):

| 시각 | 띄우는 것 |
|---:|---|
| 0 s | micro-ROS agent, 조향 카메라 노드, Teensy에 조향 게인 설정(기본 `steer_kp 1.0`, `steer_ki 1.5`) |
| +2 s | ros2_control + `mitt_hardware`, LiDAR, twist_mux |
| +12 s | AMCL + EKF (저장한 지도) |
| +20 s | Nav2 |
| +28 s | RViz |

그다음 손으로 합니다.

1. **한 사람이 E-stop 앞에 섭니다.**
2. RViz **2D Pose Estimate**: 지도 위에서 차가 서 있는 위치와 방향. 이것이 DBW를 arm합니다(`scripts/arm_on_pose.py`).
3. RViz **2D Goal Pose**: 목적지.

Nav2 설정(vehicle 1, 실차): 전진·후진 경로(`REEDS_SHEPP`, `allow_reversing: true`), 목표 속도 0.30 m/s, 최소 회전 반경 2.21 m(측정 2.10 m의 5% 위).

시작하기 전에 이미 떠 있는 agent나 `steer_cam.py`를 끕니다. 두 agent가 한 Teensy를 잡으면 충돌합니다.

## 5. 보정값

| 항목 | 값 | 출처 |
|---|---|---|
| wheelbase / track / wheel radius | 0.533 / 0.435 / 0.101 m | [`vehicle1.yaml`](../ros2_ws/src/mitt_description/config/vehicles/vehicle1.yaml) (줄자) |
| 최소 회전 반경 | 2.10 m | 같은 파일 |
| LiDAR 위치 x / y / z, yaw | 0.56 / 0.00 / 0.40 m, 180° | 같은 파일 |
| 거리 환산 | 0.01866 m/tick (15 m를 밀어 804 tick) | [`config/calibration/odom.yaml`](../config/calibration/odom.yaml) |
| 조향 영점 (카메라) | 마커 roll −4.72° | `scripts/steer_cam.py` |

## 6. Simulation (차 없이)

```bash
ros2 launch mitt_bringup sim.launch.py vehicle:=1 gz_args:="-r -s"
ros2 launch mitt_navigation slam.launch.py
ros2 launch mitt_navigation nav2.launch.py vehicle:=1
```

**실차 지도로 만든 world에서 돌리기.** `test_course.sdf`는 12/19에 저장한 지도의 벽을 그대로 세운 world다(연구실 바닥, 로비 아님). world와 지도의 좌표가 같아서 저장한 지도를 그대로 불러 쓴다.

```bash
ros2 launch mitt_bringup sim.launch.py vehicle:=1 world:=test_course.sdf x:=0.7 y:=-1.0 gz_args:="-r -s"
ros2 launch mitt_navigation localization.launch.py map:=$PWD/config/maps/test_course_20261219_202702_clean.yaml
ros2 launch mitt_navigation nav2.launch.py vehicle:=1
# 위 셋과 goal 2개(전진, 후진)를 한 번에:
bash docs/build/evidence/test-course-twin-2026-12-20/tools/run_test_course.sh /tmp/tc
# 지도를 새로 만들었으면 world도 다시 만든다:
scripts/map_to_world.py config/maps/<지도>.yaml ros2_ws/src/mitt_sim/worlds/test_course.sdf
```

기록: [test-course-twin-2026-12-20](../docs/build/evidence/test-course-twin-2026-12-20/README.md)

`gz_ros2_control`은 [`docs/course/environment.md`](../docs/course/environment.md) 6절대로 `ros2_ws/src`에 따로 받습니다.

## 7. 테스트

```bash
cd ros2_ws && source setup_env.sh
colcon test && colcon test-result --all
```

기능 테스트는 모두 통과하고, 남은 실패는 linter(flake8, pep257)입니다. CI(`.github/workflows/workspace.yml`)는 기능 테스트를 통과 조건으로 둡니다. 결과: [`gate-colcon-build-test.md`](../docs/build/records/vehicle1/gate-colcon-build-test.md).

## 8. 알려진 문제

| 문제 | 상태 |
|---|---|
| 조향 각도 센서(AS5600) 자력 부족, 축 위 미끄러짐 | 카메라 조향으로 우회. Nav2와 함께 켜면 카메라 각도가 약 10 Hz로 떨어짐 |
| 구동 encoder Hall A가 자석을 감지하지 못함 | B 채널만 사용. 방향은 측정하지 못함 |
| MUX를 거치면 모터 드라이버 오류 | Teensy를 MDDS30에 직결. **RC override 사용 불가** |
| IMU 미검출 | EKF는 휠 odometry만 사용(`imu:=false`) |

자세한 내용은 보고서의 [Failure analysis](../docs/course/reports/vehicle1.md#4-failure-analysis)에 있습니다.
