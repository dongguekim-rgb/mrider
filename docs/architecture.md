# 공식 실차 스택과 팀 하드웨어 연결 구조

**2026-12-08 업데이트.** 현재 인계 대상은 교수님이 제공한 `mitt_*` 제어·위치 추정·Navigation 스택과
팀이 추가한 `mitt_hardware/MittSystem`이다. 새 노트북은 [설치·빌드 설명서](new-pc-setup.md),
Merge 3 미완료 항목과 F710 확인 순서는 [현장 체크리스트](merge3-2026-12-07.md), 실제 명령과 합격 조건은
[실차 시험 설명서](real-world-test-guide.md)를 따른다.

## 명령과 측정값의 흐름

```mermaid
flowchart TB
    NAV["Nav2 /cmd_vel"] --> MUX["twist_mux"]
    PAD["F710 X모드 /joy"] --> JOY["teleop_twist_joy /cmd_vel_joy"]
    JOY --> MUX
    MUX -->|"Twist: 속도·yaw rate"| CTRL["Ackermann controller"]
    CTRL -->|"joint command 4개"| HW["팀 mitt_hardware/MittSystem"]
    HW -->|"/mitt/dbw/command"| AGENT["micro-ROS agent"]
    AGENT -->|"serial 명령"| TEENSY["Teensy: 권한·servo·timeout"]
    TEENSY -->|"실측 상태·IMU"| AGENT
    AGENT -->|"/mitt/dbw/status"| HW
    HW -->|"joint state 10개"| CTRL
    CTRL -->|"wheel odometry"| EKF["EKF: odom → base_link"]
    AGENT -->|"/imu/data"| EKF
    LIDAR["RPLiDAR /scan"] --> LOC["SLAM 또는 AMCL: map → odom"]
    EKF --> LOC
    LIDAR --> COST["Nav2 costmap"]
    LOC --> NAV
    COST --> NAV
    CAMERA["카메라 Image·CameraInfo"] --> RECORD["관찰·보정·기록"]
```

`twist_mux`는 Nav2 `/cmd_vel`과 joystick `/cmd_vel_joy` 중 하나를 선택하여
`/ackermann_steering_controller/reference_unstamped`로 전달한다. `Twist.angular.z`는 yaw rate이며
DBW 조향각과 단위가 다르다. Ackermann controller가 joint 명령을 만들고, 팀 플러그인이
바퀴 회전·좌우 조향과 DBW의 속도 m/s·조향 rad를 변환한다.

플러그인은 실제 encoder tick과 조향 feedback을 사용한다. 모의 정답 위치나 명령 echo로 측정을 대신하지 않는다.
`twist_mux`의 우선순위와 플러그인의 정지 latch는 소프트웨어 기능이다.
실제 권한·RC 전환·command timeout·독립 E-stop은 Teensy와 전기 안전장치에서 별도 검증한다.
자세한 계약은 [Teensy 연결 안내](teensy-ros2-integration.md)와
[하드웨어 패키지 설명](../ros2_ws/src/mitt_hardware/README.md)에 있다.

## 위치 추정·TF·센서 책임

| 대상 | 현재 발행자 또는 입력 | 확인할 경계 |
|---|---|---|
| `/ackermann_steering_controller/odometry` | joint feedback을 읽는 Ackermann controller | tick 거리 보정과 실측 조향이 먼저 확정되어야 함 |
| `/odometry/filtered`, `odom → base_link` | wheel odometry와 `/imu/data`를 융합하는 `mitt_localization` EKF | controller의 `enable_odom_tf=false`; 중복 TF 금지 |
| `map → odom` | 지도 작성은 SLAM, 저장 지도 위치 추정은 AMCL | SLAM과 AMCL 중 하나만 실행 |
| 차체·센서·바퀴 TF | URDF와 joint state를 사용하는 `robot_state_publisher` | 설치 위치와 실측 관절 상태를 반영 |
| `/scan`, `laser_link` | `sensors.launch.py`의 `sllidar_ros2` | SLAM·AMCL·Nav2 costmap에 사용 |
| `/camera/image_raw`, `/camera/camera_info` | `usb_cam`과 실제 보정 정보 | 영상 관찰·보정·기록용; 현재 공식 costmap의 장애물 입력은 `/scan` 하나 |

`mitt_hardware` 자체는 odometry Topic이나 TF를 발행하지 않는다. 별도 bicycle odometry node 과제와
현재 controller odometry 경로는 구분하며, 같은 encoder 정보를 독립 센서처럼 이중 융합하지 않는다.
`slam.launch.py`와 `localization.launch.py`는 기본으로 EKF도 시작하므로 기존 EKF 유지 시에만 `ekf:=false`를 사용한다.
실차에서는 `use_sim_time:=false`를 사용한다.

차량 1 LiDAR는 **앞바퀴 조향축 부근 본네트 장착 예정**이나 정확한 xyz/rpy는 미실측이다.
현재 URDF에는 기존 마스트 배치가 남아 있다. 후륜축 지면 기준의 실제 센서 위치·방향과
차체/운전자 가림을 측정하여 TF에 반영한 뒤 mapping을 진행한다.
전륜축 x=0.533 m만으로 센서 원점을 정할 수 없다. [장착 확인 항목](rplidar-a2-setup.md)을 따른다.

## 파일별 책임과 실행 범위

| 위치 | 출처·역할 |
|---|---|
| `mitt_bringup/launch/real.launch.py`, `sim.launch.py` | 교수 제공 + 팀 센서 통합. 장치·plugin·시간 설정을 구분하여 공통 controller와 mux를 시작 |
| `mitt_bringup/launch/sensors.launch.py`, `ros2_ws/sensors.repos` | 팀 main의 A2·카메라 단독 bringup과 고정 드라이버 버전. real launch에서도 같은 센서 정의를 사용 |
| `mitt_control/` | 교수 제공. Ackermann controller 설정, mux, teleop |
| `mitt_localization/`, `mitt_navigation/` | 교수 제공. EKF, SLAM/AMCL, Nav2 |
| `mitt_msgs/` | 교수 제공. `DbwCommand`·`DbwStatus` 공통 메시지 |
| `mitt_description/` | 교수 제공 모델·schema와 차량별 측정 overlay. 차량 1 수치는 `config/vehicles/vehicle1.yaml` |
| `mitt_sim/` | 교수 제공 공식 Gazebo twin 자산 |
| `mitt_hardware/` | 팀 신규 패키지. 실제 DBW와 ros2_control joint 연결·검증 |
| `firmware/` | Teensy firmware. 통신·측정·권한·servo·고장 처리의 실제 동작은 E 담당과 확인 |

공식 sim과 real은 controller·mux·차량 설정을 공유하고 hardware와 센서 연결을 바꾼다.
`sim.launch.py`는 Gazebo, `real.launch.py`는 팀 plugin·agent·실센서를 사용한다.
실차 bringup만으로 EKF·SLAM·Nav2가 모두 시작되는 것은 아니며 단계별로 추가한다.
공식 twin 준비와 실행은 [교수님 원본 설명서](run-the-twin.md)에 있다.

기존 팀 `mrider_autonomy`와 `mrider_navigation_sim` 코드는 과거 실험 재현을 위해 보존한다.
새 실차 설치의 선택 빌드 9개 패키지(공식·팀 8개 + `sllidar_ros2`)에는 포함하지 않는다. 이전 인지 그림도 2D 실험 기록이며
공식 실차 구조도로 사용하지 않는다. 과거 성공·실패·영상과 XML은 [실험 기록](experiment-log.md)과
`docs/build/evidence/`에 보존한다.

## 남아 있는 실차 확인

11/30 합성 DBW 시험 **56개 통과**와 이번 업데이트 검증은 [실험 기록](experiment-log.md)에 구분한다. 모두 실제 Teensy·차량 시험과 별도다.
현재 실제 설정의 `calibration_verified=false`는 보정 미확정을 나타내며 근거 없이 바꾸지 않는다.
새 노트북 설치·빌드·시험, 실제 DBW 왕복, tick 거리·조향 기준, 물리 정지·권한 전환을 확인해야 한다.
초기 plugin의 0.5 m/s·전진 제한과 공식 Nav2의 0.6 m/s·후진 요청 범위도 아직 맞춰야 한다.
[Merge 3 할 일](merge3-2026-12-07.md)에서 당일 확인 결과를 기록하고,
F710 소프트웨어 경로·deadman·RC takeover, SLAM·Nav2의 추가 통과 조건은 [실차 시험 설명서](real-world-test-guide.md)를 따른다.

원본 설계 근거는 [Software](design/software.md), [DBW](design/dbw.md), [Safety](design/safety.md)이며
이 팀 설명서가 공통 메시지·Topic·launch argument를 변경하지 않는다.

E팀 `origin/electrical/firmware`의 `f89ed8e`에는 `firmware/mitt_dbw` 구현이 있으나 이 W/S 브랜치에는 합치지 않았다.
보정값과 실제 flash 버전은 E팀과 확인한다. 그 브랜치의 임시 `cmd_vel_to_dbw`는 controller/plugin을 우회하므로
`MittSystem`과 동시에 실행하지 않는다. F710의 기본 turbo 1.0 m/s는 현재 plugin 0.5 m/s 제한과 다르므로
제한된 bench 명령에서는 RB turbo를 끈다. 일반 yaw scale은 turbo yaw에 적용되지 않는 것도 확인해야 한다. 선형·각속도 축을 독립 제한하는 것만으로 모든 스틱 조합의
회전 반경을 보장하지 않으며, 작은 전진 속도에서 큰 yaw-rate 요청은 plugin이 거부할 수 있다.
