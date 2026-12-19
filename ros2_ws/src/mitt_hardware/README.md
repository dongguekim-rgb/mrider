# 실차 ros2_control 플러그인과 오도메트리

차량 1에서 LiDAR로 지도를 만들 때는 `sensor_mapping.launch.py`를 사용한다. 휠 엔코더와 IMU로 주행 중 위치를 추정할 때는 `mapping.launch.py`를 사용한다. 두 launch 모두 `slam_toolbox`가 `/map`과 `map → odom` TF를 발행한다. `odom → base_link`에는 발행자가 하나만 있어야 하므로 모드를 바꾸기 전에 실행 중인 매핑 launch를 종료한다.

| launch | 위치 추정 입력 | `odom → base_link` 발행자 | 오도메트리 출력 |
| --- | --- | --- | --- |
| `sensor_mapping.launch.py` | 차량 1의 거치대 반사를 제외한 `/mapping/scan`, URDF의 LiDAR 장착 위치·방향 | `laser_odometry` | 스캔 정합에 성공하면 해당 스캔 시각의 TF를 발행한다. |
| `mapping.launch.py` | `/ackermann_steering_controller/odometry`, `/imu/data` | `robot_localization`의 EKF | 컨트롤러가 휠 오도메트리를, EKF가 `/odometry/filtered`를 각각 `nav_msgs/msg/Odometry`로 발행한다. |

## LiDAR로 지도 만들기

빌드한 저장소의 루트에서 차량 1을 사용할 각 터미널에 아래 환경을 적용한다. 차량 1의 ROS 도메인은 11이다.

```bash
MITT_VEHICLE=1 source ros2_ws/setup_env.sh
```

LiDAR 드라이버를 처음 띄울 때는 첫 번째 터미널에서 아래 명령을 실행한다. 이미 `/scan`이 들어오면 이 단계는 건너뛴다.

```bash
ros2 launch mitt_bringup sensors.launch.py rviz:=false
```

두 번째 터미널에서 매핑을 시작한다. 이 구성은 LiDAR와 차체 좌표만으로 동작하며 구동 컨트롤러를 시작하지 않는다.

```bash
ros2 launch mitt_bringup sensor_mapping.launch.py vehicle:=1 rviz:=true
```

차량을 이동할 때 RViz에서 스캔이 지도와 계속 겹치는지 확인한다. 별도 터미널에서 `ros2 run tf2_ros tf2_echo odom base_link`로 위치와 방향이 갱신되는지 볼 수 있다.

차량 1의 두 매핑 launch는 원본 `/scan`에서 후방 노트북 거치대 반사를 걸러 `/mapping/scan`을 만든다. 거치대를 옮기면 LiDAR의 0°가 정후방인 `laser_link` 기준으로 각도와 반사 거리를 다시 측정한다. [거치대 필터 설정](../mitt_localization/config/vehicle1_scan_mask.yaml)

## 실차 플러그인과 EKF

`mitt_hardware/MittSystem`은 앞바퀴 조향각과 뒷바퀴 회전 속도 명령을 `/mitt/dbw/command`로 보내고, Teensy의 `/mitt/dbw/status`에서 실측 조향각·속도·엔코더 틱을 받아 관절 상태로 변환한다. Ackermann 컨트롤러는 이 피드백으로 휠 오도메트리를 계산한다. 실내 EKF는 여기서 얻은 속도와 IMU의 헤딩·회전율을 융합한다. [플러그인 구현](src/mitt_system.cpp) · [실내 EKF 설정](../mitt_localization/config/ekf_indoor.yaml)

차량 1 설정에는 실제로 기록된 주행용 펌웨어의 SHA-256, 조향각 기준(`center`, `left`, `right`), 전진 시 엔코더 틱당 이동거리(`meters_per_tick`)의 확인이 남아 있다. 현재 설정에서는 플러그인이 초기화 단계에서 중단된다. `DbwStatus`에는 펌웨어 식별자가 없으므로 실제로 기록한 이미지와 빌드 옵션을 따로 확인해야 한다. [차량별 설정](config/vehicles.yaml)

펌웨어와 보정값 검증 후 `mapping.launch.py vehicle:=1`으로 실차 bringup과 매핑을 함께 실행할 수 있다. 이때 컨트롤러를 활성화하는 과정에서 중립 DBW 명령이 발행된다. 현차 검증은 `/imu/data`의 실제 샘플, 직진·선회에 따른 휠 오도메트리 변화, `/odometry/filtered`와 TF의 연속성을 확인하는 순서로 진행한다.

패키지 테스트는 가상 DBW 피드백으로 플러그인과 컨트롤러의 명령·응답을 확인하고, 합성 스캔으로 LiDAR 위치 추정을 검사한다. [컨트롤러 왕복 테스트](test/test_controller_round_trip.py) · [스캔 정합 테스트](../mitt_localization/test/test_scan_matching.py)
