# RPLiDAR A2M4-R2 — 방향 A 센서 준비·검증

실차 연결 절차 갱신: 2026-12-03. **팀 사용 모델은 RPLiDAR A2M4-R2**(사용자가 본체 라벨 확인)다.
firmware·adapter·serial 및 실제 연결 호환성은 별도 확인한다.
아래는 ROS2 Humble용 준비 절차이며 이번에 장치 연결·빌드·scan 수신을 실행한 것은 아니다.
카메라 모델, 장치 serial/adapter, 실측 장착 위치·자세는 별도 확정해야 한다.
학습 없는 공식 Nav2 경로에서 `/scan`을 사용하며 센서 모델에 따른 통신·탐지 범위를 검증한다.
새 노트북은 [설치 설명서](new-pc-setup.md)를 먼저 따른다. **공식 실차 frame은 `laser_link`**다.
기존 2D 시뮬레이터의 `laser` frame과 구분한다.

<a id="vehicle1-bonnet-mount"></a>
## 차량 1 장착 계획 — 앞바퀴 조향축 부근 본네트

**2026-12-03 사용자 전달:** A2M4-R2는 차량 앞바퀴 조향축 부근의 본네트에 설치한다.
장착 위치의 설명은 확정됐지만, LiDAR 측정 원점의 정확한 `x/y/z`와 `roll/pitch/yaw`는 아직 실측하지 않았다.
본네트에 차체 고정하는 장착으로 해석한다. 앞바퀴 부근에 있다는 이유로 LiDAR를 회전하는 조향 joint에 연결하지 않는다.

현재 공식 [sensor xacro](../ros2_ws/src/mitt_description/urdf/mitt_sensors.xacro)는
`base_link → mast_link → laser_link`를 사용한다. 차량 1의 현재 값으로 합성하면
`base_link → laser_link`는 **(0.23985, 0, 0.59) m, rpy=(0,0,0)**다.
이것은 기존 마스트 모델의 계산값이며 **새 본네트 장착에 적용한 값이 아니다.**
`frame_id:=laser_link`를 맞추는 것만으로 위치 보정이 되지 않는다.

측정 기준은 [base xacro](../ros2_ws/src/mitt_description/urdf/mitt_base.xacro)의
**후륜 축 중앙을 지면에 투영한 `base_link`**, +X 전방·+Y 좌측·+Z 위쪽이다.

| 실측 항목 | 기록 방법 |
|---|---|
| x | 후륜 축 기준점에서 LiDAR 측정 원점까지의 전후 거리. 앞 차축은 x=0.533 m지만 센서가 그 선에 정확히 놓였다는 뜻은 아님 |
| y | 차량 중앙선에서 측정 원점까지의 좌우 거리. 중앙 장착이라고 확인하기 전 0으로 간주하지 않음 |
| z | 지면에서 측정 원점까지의 높이. 본네트 표면이나 센서 바닥 높이와 구분 |
| roll/pitch/yaw | scan plane 기울기와 센서 전방 방향. 본네트 경사가 센서 기울기와 같은지 실제 bracket을 확인 |
| 장착 상태 | bracket 고정·본네트 닫힘 상태, 사진·측정 방법·오차, 장비/운전자 탑승 조건 |

**소프트웨어 반영은 미완료다.** 현재 치수 schema에는 독립된 LiDAR xyz/rpy key가 없다.
`vehicle1.yaml`에 미지원 key나 임의 수치를 넣지 않는다. `mast_height`만 바꾸면 x는 그대로이고 카메라 위치도 함께 바뀌므로
본네트 장착 보정이 되지 않는다. 측정 후 팀리드와 공통 sensor pose 설정 방식을 합의하고,
같은 실측 pose가 공식 sim/real URDF에 적용되도록 반영·재빌드한다. topic/frame 이름은 유지한다.
기존 robot_state_publisher와 같은 `laser_link`를 발행하는 별도 static TF를 추가해서 덮어쓰지 않는다.

### 본네트 장착 검증

1. **구동 차단·센서 단독:** Fixed Frame=`laser_link`에서 전방·좌우·후방의 표적을 이동시키며 차체, 운전자, 카메라 bracket·배선에 가려지는 각도와 거리를 기록한다. 360° 회전 센서라도 차량 주변 전체가 관측된다는 뜻은 아니다.
2. **scan 높이·기울기:** 지면·본네트 자체가 장애물로 들어오는지, 실제 장애물이 scan plane을 통과하는지 확인한다. 평평한 수직 벽 표적을 여러 방향에 놓고 거리·좌우 방향을 검증한다.
3. **실측 pose 반영 후:** `ros2 run tf2_ros tf2_echo base_link laser_link`의 xyz/rpy와 원자료를 비교하고, RViz의 차체와 벽 표적이 실제 배치와 맞는지 본다. TF는 하나의 경로로 발행돼야 한다.
4. **기록:** `/scan`, `/tf`, `/tf_static`을 bag에 남긴다. 정지 검사 후 검증된 수동 주행에서 지도 벽의 중첩과 회전 중 정합도 확인한다.

새 위치의 TF가 실측과 일치하기 전에는 SLAM/AMCL/Nav2 실차 시험의 선행 조건이 충족되지 않는다.
센서 단독 수신 검사와 DBW 통신 검사는 분리해 진행할 수 있다.
**후방 관측을 확인하기 전 자율 후진을 허용하지 않는다.** scan 누락·차체 가림을 빈 공간으로 간주하지 않는다.
현재 공식 costmap은 scan만 사용하므로 전방 카메라가 이 사각지대를 자동 보완한다고 판단하지 않는다.

## 공식 ADR과 팀 선택

[MRider sensors §2.2](https://jrkwon.github.io/mrider/design/sensors/#22-adr-lidar-recommendation-for-min-and-full-tiers)의
최소 tier G4/full tier S3 권장과 팀의 A2 선택을 구분한다.
이전 S2의 1000000 baud·DenseBoost·30m·IP65 정보를 A2에 적용하지 않는다.
탐지 거리·주기·환경 조건은 세부 모델의 공식 사양과 실측으로 확정하며, 이를 확인하기 전 실차 운용 범위를 정하지 않는다.

## A2M4-R2 설정 근거와 남은 확인

[제조사 A2M4 데이터시트](https://bucket-download.slamtec.com/004eb70efdaba0d30a559d7efc60b4bc6bc257fc/LD204_SLAMTEC_rplidar_datasheet_A2M4_v1.0_en.pdf)의
검색 색인에 표시된 UART 사양은 **115200 baud**다. 이번 조회에서 PDF 본문 다운로드는 HTTP 403으로 실패했다.
R2 별도 변경 사양은 확인하지 못했으므로 이 값은 A2M4 자료 기준이며, 연결 성공/장치 정보/scan 수신으로 실기 확인한다.

[고정한 공식 드라이버 버전](https://github.com/Slamtec/sllidar_ros2/tree/34300099fadfc772965962dec837bf436706188f/launch)에는
A2M4 전용 launch가 없다. 다른 모델의 launch를 A2M4 전용으로 간주하지 않고 아래처럼 공식 노드를 직접 실행한다.
[노드 소스](https://github.com/Slamtec/sllidar_ros2/blob/34300099fadfc772965962dec837bf436706188f/src/sllidar_node.cpp)에서
`serial_baudrate`, `frame_id`, `inverted`, `angle_compensate` 파라미터와 빈 `scan_mode`의 typical scan 선택 분기를 확인했다.
`scan_mode`를 지정하지 않아 장치/SDK의 typical 모드를 선택하도록 한다. 특정 모드 이름을 강제하지 않는다.
이것은 소스에 근거한 **실기 검증용 예제**이며 A2M4-R2와 이 SDK 조합의 호환성 합격을 의미하지 않는다.
드라이버가 출력하는 scan frequency 설정값도 실측 주기가 아니므로 `/scan` 수신 주기를 별도 측정한다.

## 1. 공식 실차 경로의 단독 검사 — rplidar_ros

[공식 real.launch.py](../ros2_ws/src/mitt_bringup/launch/real.launch.py)는 `rplidar_ros`를 사용한다.
새 노트북 설치에서 `ros-humble-rplidar-ros`를 준비한 뒤, **차량 bringup을 시작하지 않은 상태**에서 센서만 확인한다.
아래에서 실행 파일 이름을 조회하는 이유는 설치 버전에 따라 `rplidar_node` 또는 `rplidar_composition`이기 때문이다.
실행 파일이 없으면 다른 모델 launch로 우회하지 말고 package 설치를 확인한다.

```bash
source ~/.config/mrider/vehicle1.bash
ros2 pkg prefix rplidar_ros
ros2 pkg executables rplidar_ros
read -r -p '위 목록의 실행 파일 이름(rplidar_node 또는 rplidar_composition): ' A2_EXECUTABLE
ros2 run rplidar_ros "$A2_EXECUTABLE" --ros-args \
  -p serial_port:="$LIDAR_PORT" -p serial_baudrate:=115200 \
  -p frame_id:=laser_link -p inverted:=false -p angle_compensate:=true
```

다른 공통 환경 터미널에서 각각 실행한다. `hz`는 Ctrl+C로 종료한 뒤 다음 명령으로 이동한다.

```bash
source ~/.config/mrider/vehicle1.bash
ros2 topic info /scan --verbose
ros2 topic hz /scan
ros2 topic echo /scan --once
rviz2
```

RViz Fixed Frame을 **`laser_link`**, LaserScan topic을 `/scan`으로 설정한다.
모델/firmware 조회·유효 scan 수신·아래 합격 기록을 확인한다. 공식 launch의 A1 주석이나 같은 baud는
A2M4-R2 실기 합격을 의미하지 않는다. 이 driver로 연결되지 않으면 실패 로그를 보존하고 다음 대안과 비교한다.
통합 때에는 단독 driver를 종료한 뒤 real launch의 driver 하나만 사용하거나,
단독 driver를 유지하고 **`lidar:=false`**로 중복을 방지한다.

## 2. 대안 드라이버 설치·빌드 — sllidar_ros2

Ubuntu 22.04/ROS2 Humble이 준비된 별도 터미널을 사용한다. ROS1 workspace와 분리한다.
아래 workspace는 센서 검사 전용이며 차량 제어·micro-ROS agent를 시작하지 않는다.
기존 같은 이름의 checkout이 있으면 덮어쓰지 말고 로컬 변경·버전을 먼저 확인한다.

```bash
source /opt/ros/humble/setup.bash
sudo apt-get install git python3-colcon-common-extensions python3-rosdep ros-humble-rviz2
export A2_WS="$HOME/mrider-a2-ws"
mkdir -p "$A2_WS/src"
git clone https://github.com/Slamtec/sllidar_ros2.git "$A2_WS/src/sllidar_ros2"
git -C "$A2_WS/src/sllidar_ros2" checkout 34300099fadfc772965962dec837bf436706188f
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
cd "$A2_WS"
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install
colcon test --packages-select sllidar_ros2
colcon test-result --verbose
source install/setup.bash
ros2 pkg prefix sllidar_ros2
```

통과: build 성공, 의존성 충족, package 경로 확인. 테스트가 없으면 0개를 장치 합격으로 해석하지 않는다.
이 커밋은 조회한 소스 버전이며 이 팀의 Humble 실기 검증 버전은 아직 아니다.

### 대안 센서 단독 실행

장치 모델·adapter·전원을 확인하고 `/dev/serial/by-id/`에서 A2의 장치를 식별한다.
Teensy 장치와 혼동하지 않는다. serial 장치 읽기/쓰기 권한과 안정적인 경로를 준비한다.
필요 시 장치별 udev/dialout 설정을 적용하고 재로그인 후 확인한다. 포트 이름을 추측하여 고정하지 않는다.

```bash
source ~/.config/mrider/vehicle1.bash
source "$HOME/mrider-a2-ws/install/local_setup.bash"
ls -l /dev/serial/by-id/
# 사용자 확인 본체 모델: A2M4-R2; A2M4 자료 기준 115200 baud
read -r -p 'A2M4-R2 serial device path: ' A2_PORT
test -c "$A2_PORT" && test -r "$A2_PORT" && test -w "$A2_PORT" || exit 1
ros2 run sllidar_ros2 sllidar_node --ros-args \
  -p channel_type:=serial -p serial_port:="$A2_PORT" \
  -p serial_baudrate:=115200 -p frame_id:=laser_link \
  -p inverted:=false -p angle_compensate:=true
```

다른 동일 환경 터미널에서 다음 명령을 각각 실행하고 연속 관찰은 Ctrl+C로 종료한다.

```bash
ros2 topic info /scan --verbose
ros2 topic hz /scan
ros2 topic echo /scan --once
rviz2
```

단독 관찰 시 RViz Fixed Frame은 `laser_link`, LaserScan은 `/scan`이다.
차량 통합 시 공식 URDF의 `base_link → laser_link` TF를 사용하고 실제 장착 위치·자세를 검증한다.
실차 bringup은 `lidar:=false`로 실행하여 `rplidar_ros`를 중복 실행하지 않는다.
임의의 영점 static TF를 실측 calibration으로 간주하지 않는다. driver 중복 실행·중복 TF도 금지한다.

## 실기 합격 기록

- 모델·serial·firmware·adapter·드라이버 커밋·선택 scan mode·baud와 시작 로그 보존.
- 실제 `angle_increment`, `scan_time`, `time_increment`, `range_min/max`, 유효 점 수·누락률·최대 지연 기록.
- 알려진 벽 거리·전방/좌우 표적을 RViz와 대조하고 scan frame·방향·단위를 확인.
- 낮은 물체·의자 다리·검은 무광·유리·실내/실외 햇빛 조건의 탐지 누락을 기록.
- 차량 1의 본네트 장착에서 차체·운전자·bracket·배선에 가려지는 sector를 실측. 공식 사이트의 마스트 배치와 구분하고, 그 배치의 후방 가시성을 현재 차량에 그대로 적용하지 않음.
- 구동 차단 상태에서 USB 단절·재연결 시험. scan 중단 이후 Nav2 costmap과 최종 명령·실제 정지를 후속 통합에서 검증한다.
  기존 커스텀 센서 게이트가 공식 real launch에도 자동으로 들어 있다고 가정하지 않는다.
  현재 plugin은 DBW status를 감시하며 `/scan`을 직접 감시하지 않는다.
- [M4 검증표](real-world-test-guide.md#sensor-calibration)의 CameraInfo·TF·overlay 및 bag 재생 검사 수행.

범위·주기·누락률·지연·거리 오차 합격값은 실제 장착과 시험 장소를 기준으로 사전 확정한다.
미정 기준이나 미측정 항목은 [실환경 양식](real-world-validation-template.md)에 NOT RUN으로 남긴다.
A2를 연결했다는 사실만으로 SLAM·장애물 정지·Nav2 통합 완료를 선언하지 않는다.

## 이번 문서 정정 검증

2026-11-16: Markdown 20개, 로컬 링크 150개, Bash 예제 57개의 구문 및 코드 블록 구분자 검사를 통과했다.
A2M4 데이터시트 검색 색인의 통신 설정 및 공식 고정 버전 노드 소스의 파라미터/scan 선택 분기를 대조했다.
PDF 본문은 403으로 확인하지 못했으며 R2 전용 사양·SDK 실기 호환성은 확인 과제로 남겼다.
ROS2 빌드·장치 연결·scan 수신·실차 시험은 NOT RUN이다.

## 기존 커스텀 센서 launch와의 구분

`mrider_autonomy/sensors.launch.py`는 이전 커스텀 시험용이며 기본 frame이 `laser`다.
새 실차 설치의 8개 패키지에는 포함되지 않으므로 현재 공식 경로에서는 위 driver 단독 검사와
`mitt_bringup/real.launch.py`를 사용한다. 서로 다른 frame/overlay를 섞어 실행하지 않는다.
