# ROS 2 실차 연결·주행·검증 설명서

**2026-12-08 업데이트 · Ubuntu 22.04 네이티브 · ROS 2 Humble · vehicle 1 / domain 11.**
[새 노트북 설치·빌드](new-pc-setup.md)를 완료한 뒤 이 문서를 따른다. 12/07 이후 미완료 증거 확인은 [Merge 3 체크리스트](merge3-2026-12-07.md)에 있다. 공식 `mitt_*` 스택과
[mitt_hardware](../ros2_ws/src/mitt_hardware/README.md)를 연결하는 절차다.
기존 `mrider_navigation_sim`의 모의 command·arm/start 서비스는 이 실차 절차에 사용하지 않는다.

플러그인의 모의 DBW 시험 **56개는 2026-11-30에 통과**했지만, 실제 Teensy·센서·모터·E-stop·실차 주행은
아직 **NOT RUN**이다. 실제 설정은 `calibration_verified: false`이며 조향 기준과 `meters_per_tick`이 미확정이다.
이 표시는 현재 인계받아 확인한 실기 증거가 없다는 뜻이다. 현장에서 따로 수행한 회차는 bag·flash 버전·측정표를 받아 갱신한다.
E팀 `electrical/firmware`에는 `firmware/mitt_dbw` 소스가 있으나 현재 W/S 브랜치에는 미통합이다.
정확한 버전과 임시 DBW 우회 노드의 구분은 [Teensy 연결 계약](teensy-ros2-integration.md)에 있다.
설치만 마쳤다고 구동 단계로 넘어가지 않는다. vehicle 1의 축거·윤거·바퀴 반경·최소 회전반경은
[실측 기록](build/vehicle1-measurements-2026-11-23.md)에 반영되어 있다.

현재 공식 costmap의 장애물 입력은 **`/scan` 하나**다. 카메라는 영상·CameraInfo 발행과 관찰·기록에 사용하며,
카메라 분할이나 카메라 안전 게이트가 공식 실차 launch에서 자동으로 실행되는 것은 아니다.
LiDAR 평면 아래의 낮은 물체, 반사·투명 물체, 실제 장착 사각지대는 별도 실험으로 확인한다.

**차량 1 LiDAR 장착 계획은 앞바퀴 조향축 부근 본네트다(2026-12-03 사용자 확인).**
현재 URDF의 마스트 배치는 이 위치를 반영하지 않는다. 실측 xyz/rpy를 적용하고
[본네트 장착·차체 가림 검사](rplidar-a2-setup.md#vehicle1-bonnet-mount)를 통과하기 전 SLAM/AMCL/Nav2 시험을 진행하지 않는다.
360° 센서라는 사양만으로 후방 관측이 확보됐다고 판단하지 않는다.

| 단계 | 방법 | 합격 증거 |
|---|---|---|
| A 소프트웨어 | 공식 패키지와 mitt_hardware colcon build/test | 새 노트북의 XML·소스 버전·실제 시험 개수, 과거 56개와 구분 |
| B 센서 단독 | A2M4-R2 scan, camera 보정, wheel/IMU·TF·bag | 거리/각도·시각·유효률·보정 및 사각지대 |
| C 통신 | 구동 차단 상태 Teensy agent·mitt_msgs·status 확인 | firmware/메시지 버전·QoS·주기·stale/USB 단절 |
| D 벤치 | M2 servo, F710 → 공식 controller/plugin, M3 권한·독립 정지·reset/hang | 측정각/응답·limits·deadman 해제 정지·gamepad 명령 중 RC takeover·neutral 복구 |
| E 수동 지상 | 공식 Stage 0~5, 독립 정지 담당자 | RC/E-stop·정지거리·재허가·안전 계층 |
| F 자율 저속 | 선행 합격 후 제한 구역, 장애물/입력 상실 검사 | 횡오차·목표 오차·실제 정지거리·개입·충돌/누락 |

시험 전 속도·조향·footprint·최소 회전반경·감속/정지 거리와 최대 지연을 실측 근거로 승인한다.
`simulation.yaml`의 수치는 승인된 실차 값이 아니다. fail/recovery를 명령값만으로 판정하지 않는다.
정지 요청과 실제 정지의 차이는 독립 계측으로 확인한다.
reset 시험을 firmware hang 합격으로 대체하지 않으며 hardware E-stop은 소프트웨어 정지와 구분한다.
권한 상실 후 자동 재출발을 막는 plugin의 fault latch는 소프트웨어 시험을 통과했으며,
같은 계약이 MCU·RC·driver를 포함한 실차에서도 지켜지는지 별도로 검증해야 한다.

세부 기준은 아래 M2/M3/M4 검사표, [A2 센서 검사](rplidar-a2-setup.md), [현재 입출력 구조](architecture.md)를 사용한다.
모든 회차는 [실환경 기록 양식](real-world-validation-template.md)에 PASS/FAIL/NOT RUN과 증거를 기록한다.

## 1. 매 터미널 공통 환경과 역할

아래는 새 노트북 설명서에서 만든 공통 환경 파일과 `~/uros_ws`, `~/mrider-team/ros2_ws/install-real` 경로를 사용한다.
**각 새 터미널에서 먼저** 다음 블록을 실행한다. 공통 파일의 순서는 Humble → `setup_env.sh`(vehicle 1)
→ `uros_ws/install/local_setup.bash` → **`install-real/setup.bash` 마지막** → 장치 변수다.
`setup_env.sh`가 기본 `install`을 읽을 수 있으므로 이후 다른 build의 setup을 덧붙이지 않는다.

```bash
source ~/.config/mrider/vehicle1.bash
printenv ROS_DISTRO ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION
ros2 pkg prefix mitt_hardware
ros2 pkg prefix micro_ros_agent
printf 'DBW=%s\nLiDAR=%s\nCamera=%s\n' "$DBW_PORT" "$LIDAR_PORT" "$CAMERA_DEVICE"
```

**통과:** Humble / domain 11 / localhost 1 / `rmw_fastrtps_cpp`, 의도한 두 workspace의 package 경로다.
Teensy firmware도 vehicle 1의 domain 11로 빌드되어 있어야 한다. agent의 환경 변수만 바꿔서는
다른 domain으로 빌드된 firmware가 이동하지 않는다. 실차 노드는 `use_sim_time:=false`로 실행하며 `/clock`을 기다리지 않는다.

| 터미널 | 역할 | 함께 실행하면 안 되는 것 |
|---|---|---|
| A | micro-ROS agent 단독 확인, 이후 유지 | 동일 USB 장치를 연 두 번째 agent |
| B | 공식 `real.launch.py` | 두 번째 controller manager/센서 driver, E팀 임시 `cmd_vel_to_dbw` |
| C | 상태·주기·TF 조회, 기록 | 실차 domain의 bag replay·모의 DBW publisher |
| D | EKF 또는 SLAM 또는 AMCL 단계 | 중복 EKF, SLAM과 AMCL 동시 실행 |
| E | RViz·조건 충족 후 Nav2 | 검증 전 goal·미확인 명령 자동 발행 |

표의 터미널은 역할 구분이다. 오래 실행되는 `hz`, `tf2_echo`, `bag record`는 별도 탭에서 실행하고 Ctrl+C로 해당 명령만 끝낸다.

## 2. 구동 차단 상태의 통신·센서 확인

먼저 실제 배선·전원·정지 장치를 담당자와 확인한다. 이 단계는 구동 출력을 차단한 bench 상태이며,
E-stop이 logic 전원까지 끄는 구성인지도 확인한다. 노트북에서 물리 권한을 임의로 변경하지 않는다.
장치 고정 이름·권한 설정은 [새 노트북 설명서](new-pc-setup.md)를 따른다.

터미널 A에서 **agent 하나만** 시작한다. 이미 실행 중이면 다시 시작하지 않는다.

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev "$DBW_PORT" -b 115200
```

터미널 C에서:

```bash
ros2 topic info /mitt/dbw/status --verbose
ros2 topic echo /mitt/dbw/status --once --qos-reliability best_effort
ros2 topic hz /mitt/dbw/status
# 위 hz 종료 후, 별도 측정
ros2 topic hz /imu/data
```

**통과:** status 타입은 `mitt_msgs/msg/DbwStatus`, stamp는 0/부팅 상대시간이 아닌 노트북 기준 시각,
각도 rad·속도 m/s·tick·mode·fault 의미가 firmware와 일치한다. 목표 주기는 status ≥50 Hz, IMU ≥100 Hz다.
평균 Hz뿐 아니라 bag에서 최대 공백과 측정 시각의 나이를 확인한다. 플러그인 기본값은 status timeout 0.2 s,
미래 stamp 허용 0.05 s다. 명령을 보내기 전 `FAULT_SETPOINT_STALE`이 나타날 수 있으며 이를 숨기거나
자동 권한 전환용 publisher를 임의로 추가하지 않는다. plugin activation의 중립 handshake와 firmware 동작을 함께 확인한다.
Humble의 `ros2 topic hz`는 여기서 QoS 선택 옵션을 받지 않는다. 표시값은 CLI의 수신률이므로
`topic info --verbose`와 기록된 메시지를 함께 확인해 발행 주기·수신 손실을 구별한다.

새 노트북 설명서의 **`sllidar_ros2`/`sensors.launch.py` 단독 검사**와 아래 카메라 검사를 통과한 뒤 통합한다.
현재 팀 main에서 받은 sensors launch는 초기 A2의 legacy scan 경로를 지원하는 `sllidar_ros2`를 사용한다.
`~/.config/mrider/vehicle1.bash`와 마지막 `install-real` overlay를 사용하며, 기본 `install/`을 source하는
`scripts/sensors.sh`를 이 네이티브 실차 절차에 섞지 않는다. 자세한 설치·고정 버전은 [LiDAR 설명서](rplidar-a2-setup.md)를 따른다.
센서 driver를 앞 단계에서 따로 실행했다면 해당 프로세스를 정리한 뒤 bringup에서 시작하거나,
그 driver를 유지할 경우 아래 `lidar:=false`/`camera:=false`로 중복 실행을 막는다.
센서 모델·baud·영상 형식·보정 파일은 실제 장치에 맞게 확인한다. 현재 launch의 LiDAR는 115200 baud,
빈 `scan_mode`(장치 기본 모드), `laser_link`이고 카메라는 MJPEG→RGB, 1280×720·30 fps, `camera_optical_link` 설정이다.
12/07 팀 센서 PR에는 A2·카메라 수신 결과가 있지만, 새 노트북에 연결한 개별 장치·장착·보정은 별도로 검증한다.

### 카메라 영상·CameraInfo 단독 검사와 내부 보정

구동 차단 상태에서 bringup의 카메라와 다른 영상 앱을 종료한다. 새 노트북 설명서의 `v4l2-ctl` 결과로
MJPEG 1280×720·30 fps를 지원하는 capture 장치인지 먼저 확인한다. 지원할 때만 아래를 실행한다.
미지원이면 장치에 맞는 driver/mode를 별도로 검증하고 통합 시 `camera:=false`로 중복을 피한다.

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args -r __node:=camera_front \
  -p video_device:="$CAMERA_DEVICE" -p pixel_format:=mjpeg2rgb \
  -p image_width:=1280 -p image_height:=720 -p framerate:=30.0 \
  -p camera_name:=camera_front -p frame_id:=camera_optical_link -p use_sim_time:=false \
  -r image_raw:=/camera/image_raw -r camera_info:=/camera/camera_info \
  -r set_camera_info:=/camera/set_camera_info
```

공식 [usb_cam 실행 방법](https://github.com/ros-drivers/usb_cam/blob/main/README.md)과
[camera.launch.py](https://github.com/ros-drivers/usb_cam/blob/main/launch/camera.launch.py)를 확인했다.
배포 버전에 따라 예제 launch의 설정·namespace가 다를 수 있으므로 여기서는 `real.launch.py`와 동일한 executable과
영상 Topic·frame·parameter를 직접 지정한다. `camera_launch.py`라는 파일이나 미확인 `params_file:=` 인자를 가정하지 않는다.

다른 터미널에서 검사한다. `hz`와 영상 뷰어는 각각 별도 탭에서 실행한다.

```bash
ros2 topic info /camera/image_raw --verbose
ros2 topic echo /camera/image_raw --once --field header
ros2 topic echo /camera/camera_info --once
ros2 topic hz /camera/image_raw
```

```bash
ros2 run rqt_image_view rqt_image_view
```

뷰어에서 `/camera/image_raw`를 선택한다. **통과:** 실제 장면·색·방향이 맞고, 영상 크기 1280×720,
`camera_optical_link`, 최근 stamp와 지속 수신을 확인한다. 목표 30 fps와 측정 Hz·최대 공백을 기록한다.
CameraInfo의 `k[0]`이 0이거나 보정 파일이 없으면 영상 연결만 확인된 것이며 보정은 미완료다.
단독 driver는 차량 TF를 발행하지 않으므로 TF 연결 검증은 이후 공식 bringup에서 수행한다.

보정은 [공식 bench 카메라 절차](build/06-bench-test.md)와
[Humble cameracalibrator 옵션](https://github.com/ros-perception/image_pipeline/blob/humble/camera_calibration/src/camera_calibration/nodes/cameracalibrator.py)을 따른다.
렌즈·초점·해상도를 실제 사용할 조건으로 고정한다. 평평한 체커보드의 **내부 교차점 개수**와
실측 한 칸 크기(m)를 아래에 입력한다. 예제 치수를 실물에 확인 없이 사용하지 않는다.

```bash
read -r -p '체커보드 내부 교차점 가로x세로: ' BOARD_CORNERS
read -r -p '실측 한 칸 크기(m): ' SQUARE_SIZE_M
ros2 service list -t
ros2 run camera_calibration cameracalibrator \
  --size "$BOARD_CORNERS" --square "$SQUARE_SIZE_M" --camera_name camera_front \
  --no-service-check --ros-args -r image:=/camera/image_raw \
  -r camera/set_camera_info:=/camera/set_camera_info
```

보드를 화면 구석·가까운/먼 위치·다양한 기울기로 움직여 X/Y/size/skew 수집 범위를 확보한 뒤 **CALIBRATE → SAVE**한다.
`--no-service-check`는 mono 시험에서 사용하지 않는 stereo 서비스 대기를 생략하기 위한 옵션이며 보정 품질 검사를 생략하지 않는다.
이 절차는 SAVE 파일로 인계한다. COMMIT을 사용할 경우에는 먼저 실제 `/camera/set_camera_info`의
`sensor_msgs/srv/SetCameraInfo` 존재와 저장 경로를 확인한다. 공식 bringup은 이 서비스를 위와 같이 remap하지 않으므로
단독 검사 때의 서비스 주소를 bringup에서도 동일하다고 가정하지 않는다.

Humble의 [보정 저장 구현](https://github.com/ros-perception/image_pipeline/blob/humble/camera_calibration/src/camera_calibration/calibrator.py)은
SAVE 시 `/tmp/calibrationdata.tar.gz`에 mono 결과 `ost.yaml`과 관측 영상을 담는다. SAVE 이후 새 회차 폴더에 보관한다.

```bash
calibration_dir="$HOME/mrider-calibration/camera-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$calibration_dir"
cp /tmp/calibrationdata.tar.gz "$calibration_dir/"
tar -xOf "$calibration_dir/calibrationdata.tar.gz" ost.yaml > "$calibration_dir/camera_front.yaml"
cat "$calibration_dir/camera_front.yaml"
```

**통과:** YAML의 camera_name·image_width/height·내부행렬·왜곡계수와 보정 조건을 기록하고,
보정 후 체커보드 직선과 전체 화면 정렬을 확인한다. 강의 목표 재투영 오차 약 0.3 px 미만의 측정 근거도 남긴다.
GUI의 `linear error`는 직선성 지표이므로 재투영 RMS로 바꿔 적지 않는다. 설치된 도구가 RMS를 출력하지 않으면
저장 영상·교차점으로 별도 평가하기 전 해당 수치 검증은 NOT RUN이다.
유효한 YAML을 확인한 다음 새 노트북 설명서의 장치 변수 저장 단계에서 `CAMERA_INFO_URL`에
`file:///절대경로/camera_front.yaml`을 입력한다. 카메라를 종료하고 위 driver에 `-p camera_info_url:="$CAMERA_INFO_URL"`을
추가해 다시 실행한 뒤 실제 CameraInfo의 0이 아닌 K·해상도·frame을 재확인한다.
단독 driver를 종료한 후에만 공식 bringup의 `camera:=true`로 인계한다. 실제 장치 시험은 아직 NOT RUN이다.

## 3. 보정 확정 후 ros2_control 연결

다음 항목이 준비되기 전에는 아래 bringup의 hardware 활성화 성공을 기대하지 않는다.

- `steering_reference`의 `center/left/right` 기준과 command/status의 단위·부호를 firmware 담당자와 일치시킨다.
- 실측 직선 거리와 tick 증가량으로 `meters_per_tick`을 구하고 반복 측정 기록을 남긴다.
- [공식 bench 절차](build/06-bench-test.md)의 E-stop·RC override·firmware timeout·조향 한계를 확인한다.
- 근거가 준비된 뒤에만 `mitt_hardware/config/vehicles.yaml`의 해당 차량 보정을 확정하고 다시 build/source한다.
  테스트의 가상 0.001 m/tick을 실차 보정값으로 복사하지 않는다.

터미널 B에서 실행한다. 터미널 A의 agent를 유지하므로 `agent:=false`다.
카메라 보정 파일은 실제 노트북에 저장한 파일이어야 한다. 보정 전이라면 `camera_info_url`을 생략할 수 있지만,
이 경우 CameraInfo 보정 검증은 통과가 아니다.

```bash
ros2 launch mitt_bringup real.launch.py vehicle:=1 agent:=false \
  dbw_port:="$DBW_PORT" lidar_port:="$LIDAR_PORT" \
  camera_device:="$CAMERA_DEVICE" camera_info_url:="$CAMERA_INFO_URL"
```

독립 agent가 없을 때만 `agent:=true`로 launch가 agent를 소유하게 한다.
`real.launch.py`는 robot_state_publisher·controller manager·twist_mux·센서·두 controller를 시작하며,
**EKF·SLAM·Nav2는 시작하지 않는다.** 물리 구동 권한은 별도의 firmware/RC 계약을 따른다.

터미널 C에서 아래를 조회한다.

```bash
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 control list_controllers
ros2 topic info /mitt/dbw/command --verbose
ros2 topic echo /mitt/dbw/status --once --qos-reliability best_effort
ros2 topic echo /scan --once --field header
ros2 topic echo /camera/camera_info --once
ros2 param get /robot_state_publisher use_sim_time
ros2 param get /twist_mux use_sim_time
ros2 run tf2_ros tf2_echo base_link laser_link
```

**통과:** `MittSystem` active, command 4개/state 10개 사용 가능, joint-state broadcaster와 Ackermann controller active,
DBW command 발행자는 plugin 한 곳이다. scan·camera·IMU의 frame/stamp가 실제 TF·시간과 맞고,
센서 driver·정적 TF의 중복 발행이 없어야 한다. command ≥50 Hz 및 status ≥50 Hz를 별도 기록한다.
권한이 ESTOP/MANUAL_RC일 때 software에서 이동을 요청해도 자율 구동이 허용돼서는 안 된다.

Humble 2.54.2에서는 hardware 오류 후에도 controller 이름 옆에 `active`가 남을 수 있다.
**controller 목록만 보지 말고 hardware 상태·interface 사용 가능 여부·최종 명령·실측 상태를 함께 확인한다.**

## 4. 제한된 bench 명령·F710 검증과 수동 지상 시험

**Merge 3는 F710 gamepad가 공식 controller와 `MittSystem`을 거치는 검증을 요구한다.**
아래 짧은 CLI 요청은 단위·부호 확인용이고 F710 시연을 대체하지 않는다. 순정 리모컨이나 RC만으로도 대체할 수 없다.
기준은 [Week 13](course/weeks/w13.md)과 [공식 F710 검사](build/07-manual-drive.md#f710-setup-checklist)다.

아래 소프트웨어 명령은 **보정과 독립 정지 장치가 검증되고 구동륜을 안전하게 띄운 bench에서 담당자가 허용했을 때만** 사용한다.
주행 공간이나 사람을 향해 시험하지 않는다. Nav2와 joystick publisher는 종료해 입력이 섞이지 않게 한다.
firmware의 AUTONOMOUS 권한은 공식 수동 절차로 부여하며, 노트북 명령이 권한을 자동으로 바꾸지 않는다.

명령 경로는 `/cmd_vel_joy`의 `geometry_msgs/msg/Twist` → mux → 공식 Ackermann controller다.
`angular.z`는 조향각이 아니라 **yaw rate(rad/s)**다. 아래 값은 0.1 m/s, 0 또는 ±0.02 rad/s이며
현재 wheelbase에서 등가 조향 약 0 또는 ±0.1062 rad다. 실차 반응이 이 계산과 같은지는 실제 측정으로 검증한다.

**각 블록을 한 회차씩 실행하고 반드시 정지 확인 후 다음 회차로 진행한다.** `timeout`의 124는 여기서는
1초 제한에 의한 종료이며, 통과 판정은 아니다. CLI 발견·시작 시간도 1초 안에 포함되므로 메시지가 전달되지 않으면
자동 반복하거나 시간을 늘리지 말고 기록과 연결을 확인한다.

```bash
# 직진: 최대 1초 동안 20 Hz 요청, 이어서 중립 요청
timeout --signal=INT 1s ros2 topic pub -r 20 /cmd_vel_joy geometry_msgs/msg/Twist \
  '{linear: {x: 0.1}, angular: {z: 0.0}}'
ros2 topic pub --once /cmd_vel_joy geometry_msgs/msg/Twist '{}'
```

```bash
# 좌회전: 앞 회차의 실제 정지 확인 후 별도로 실행
timeout --signal=INT 1s ros2 topic pub -r 20 /cmd_vel_joy geometry_msgs/msg/Twist \
  '{linear: {x: 0.1}, angular: {z: 0.02}}'
ros2 topic pub --once /cmd_vel_joy geometry_msgs/msg/Twist '{}'
```

```bash
# 우회전: 앞 회차의 실제 정지 확인 후 별도로 실행
timeout --signal=INT 1s ros2 topic pub -r 20 /cmd_vel_joy geometry_msgs/msg/Twist \
  '{linear: {x: 0.1}, angular: {z: -0.02}}'
ros2 topic pub --once /cmd_vel_joy geometry_msgs/msg/Twist '{}'
```

**통과:** DBW 속도·조향의 단위/부호, 실제 바퀴 회전 방향·측정 조향, 종료 후 실제 정지를 모두 기록한다.
위 예상 명령값과 측정값을 동일한 것으로 간주하지 않는다. release/timeout 이후 정지 지연·정지 거리의 허용값은
실차 운용 조건에 맞춰 사전에 정한다. source가 사라지면 mux/controller의 0.5초 timeout이 있으므로 순간 정지가 보장되는 절차가 아니다.
불일치나 예상치 못한 움직임이 있으면 물리 정지 장치로 끝내고 원인 확인 전 다음 시험을 하지 않는다.

### F710 X 모드·동글·입력 mapping 확인

F710 뒷면을 **X 모드**로 두고 해당 패드의 전용 2.4 GHz 동글·배터리·페어링을 확인한다.
패드와 동글을 한 쌍으로 표시하고, D 모드의 다른 축 순서를 정상 mapping으로 착각하지 않는다.

버튼·축 확인은 **구동 차단 상태에서 `joy_node`만** 실행한다. 기존 teleop publisher는 종료하고,
다른 입력 변환 노드가 없는지 확인한다. 이 노드는 `/joy` 관측만 발행한다.

```bash
ros2 run joy joy_node --ros-args -p device_id:=0 -p use_sim_time:=false
```

다른 터미널에서 `ros2 topic echo /joy`로 버튼·축·중립 복귀를 확인한다. 패드가 여러 개이면 실제 `device_id`를 식별한다.
**통과:** LB=`buttons[4]`, RB=`buttons[5]`, 전후=`axes[1]`, 좌우=`axes[3]`을 한 개씩 확인한다.
실제 index가 다르면 기록하고 최신 launch 인자로 바꾼다. 누른 버튼과 움직인 축이 일치하고 놓았을 때 중립이어야 한다.
관측 중 `/cmd_vel_joy`에 이동 명령을 만드는 teleop 노드가 없어야 한다. 확인 후 단독 joy_node를 종료한다.

### 공식 teleop 경로의 제한된 bench 검증

실제 주행 입력을 만드는 것은 아래 launch다. 예전 공식 문서의 `ros2 run mitt_control teleop_joy`라는 실행 파일은 현재 패키지에 없다.
아래의 운용 범위·곡률 처리 합의와 bench 검증을 완료한 뒤에만 사용한다. **단순 버튼 확인을 위해 이 launch를 실행하지 않는다.**

```bash
# 차량에 맞는 운용 범위·곡률 처리 검증 완료 후에만 실행
ros2 launch mitt_control teleop.launch.py use_sim_time:=false joy_dev:=0 \
  enable_button:=4 enable_turbo_button:=-1 axis_linear:=1 axis_angular:=3 \
  scale_linear:=0.5 scale_linear_turbo:=0.5 scale_angular:=0.1
```

2026-12-07 upstream 변경으로 버튼·축·scale을 launch 인자로 지정한다. `--show-args`와 실행 노드 parameter를 확인하고
실제 변경값을 기록한다. enable 버튼은 필수이며 끄는 인자는 없다. **위 bench 예제는 RB turbo를 비활성화**한다
(`enable_turbo_button:=-1`). LB가 이 예제의 유일한 enable이다.
upstream 기본값에서는 RB도 LB와 독립 enable이며, LB만 놓고 RB를 누르면 계속 명령한다.
또한 `scale_angular:=0.1`은 일반 yaw-rate에만 적용된다. 설치한 `teleop_twist_joy`의
`scale_angular_turbo.yaw` 기본값은 **1.0 rad/s**이며 현재 공식 launch에는 이 값을 바꾸는 인자가 없다.
따라서 선형 turbo만 0.5로 낮춰도 모든 turbo 요청이 제한된 것은 아니다. 실차 bench에서 RB를 다시 켜지 않는다.
승인된 bench 한계가 더 낮으면 `scale_linear`와 `scale_angular`를 낮추고 검증한다.
yaw scale 감소 자체는 조향각 제한 기능이 아니다.
후진 입력은 여전히 발생할 수 있으며 plugin은 전진 전용이다. 속도와 yaw를 각각 줄이는 것만으로도
`v→0`에서 요구 곡률 `ω/v`가 커지는 문제는 해결되지 않는다.
**차량에 맞는 조이스틱 운용 범위·곡률 처리의 합의와 검증 전에는 자유롭게 스틱을 움직이는 실차 시험을 하지 않는다.**

제한된 bench에서 아래 항목을 각각 기록한다. 중립 확인·독립 정지·보정 검증을 마친 뒤에만 구동 권한을 부여한다.

| 확인 | 관측과 통과 증거 |
|---|---|
| 실제 입력 경로 | `/joy`와 `/cmd_vel_joy`의 index·전진/좌회전 양수, mux 출력·controller·DBW 측정값이 같은 회차에 대응 |
| publisher | `/mitt/dbw/command`는 `MittSystem` 하나. CLI·모의 DBW·E팀 `cmd_vel_to_dbw`가 동시 발행하지 않음 |
| deadman 해제 | bench profile의 RB 비활성 확인 후 LB 해제. 입력·실제 바퀴 정지 시간/거리와 mux/controller timeout을 측정. 기본 profile에서는 RB도 enable임을 구분 |
| RC takeover | **F710이 요청을 보내는 동안** 물리 RC가 양 축의 제어권을 가져옴. 이후 plugin fault latch·재허가 동작 기록 |
| 입력/USB 상실·재연결 | 패드/동글 상실·중립 복귀·재연결을 구분해 실제 정지와 자동 재출발 유무 확인 |
| 운용 범위 | 전진 저속·허용 곡률·일반/turbo 제한의 원자료. 후진·저속 고곡률 처리 미확인은 미완료로 남김 |

`/cmd_vel_joy`가 보이는 것만으로 전체 F710→차량 경로가 안전하게 검증됐다고 판정하지 않는다.
단순 zero 요청 뒤에도 Nav2가 mux 우선권을 얻을 수 있으므로 이 bench에서는 Nav2와 다른 입력을 종료한다.

초기 지상 수동 주행과 지도 작성은 [M3/Stage 0~5](build/07-manual-drive.md)를 통과한 **물리 RC 수동 경로**로 진행할 수 있다.
이때 plugin은 측정 feedback을 받아 odometry를 제공하지만 자율 명령을 보내지 않는다.
이전 AUTONOMOUS에서 MANUAL_RC로 권한이 바뀌었다면 plugin은 fault를 유지할 수 있으므로,
정지 상태에서 원인을 확인하고 bringup을 다시 구성한 뒤 manual mapping을 시작한다.

## 5. 위치 추정·지도 작성

먼저 수동 지상 시험의 거리·조향·정지 검증을 통과한다. encoder·IMU가 없거나 불확실한 상태를
Ground Truth pose, 가짜 odometry 또는 중복 static TF로 대체하지 않는다.
차량 1의 본네트 LiDAR 실측 pose가 `base_link → laser_link`에 적용되고, 차체 가림·벽 표적 검사를 통과했는지도 확인한다.
기존 마스트 추정 TF로 실차 지도를 작성한 결과를 새 장착 위치의 합격 증거로 사용하지 않는다.

현재 EKF 입력은 `/ackermann_steering_controller/odometry`와 `/imu/data`다.
TF 발행자는 `odom→base_link`: EKF, `map→odom`: SLAM 또는 AMCL 중 하나,
`base_link→센서/바퀴`: robot_state_publisher다. 플러그인은 별도 pose나 TF를 발행하지 않는다.

지도 없이 EKF만 먼저 검증할 때 터미널 D에서:

```bash
ros2 launch mitt_localization ekf.launch.py use_sim_time:=false
```

다른 조회 터미널에서:

```bash
ros2 topic echo /ackermann_steering_controller/odometry --once
ros2 topic echo /odometry/filtered --once
ros2 run tf2_ros tf2_echo odom base_link
```

**통과:** 정지 시 추정 속도가 실제 정지와 맞고, 실측 직선 거리·좌우 방향과 odometry/TF 변화가 일치한다.
허용 거리 오차는 사전에 기록하며 단순히 TF가 보인다는 이유로 통과하지 않는다.

위 단독 EKF를 종료한 뒤 SLAM을 시작한다. SLAM launch는 EKF도 포함한다.
기존 EKF를 유지하는 경우에만 같은 명령에 `ekf:=false`를 추가한다.

```bash
ros2 launch mitt_navigation slam.launch.py use_sim_time:=false
```

RViz를 별도 터미널에서 열고 Fixed Frame=`map`, Map=`/map`, LaserScan=`/scan`, TF와 RobotModel을 설정한다.
Camera/Image display는 `/camera/image_raw`로 관찰한다. 실제 건물을 천천히 수동 주행하며 처음 위치로 돌아오는 loop를 포함한다.
현재 공식 SLAM의 `max_laser_range`는 12 m 설정이다. 실센서의 신뢰 거리·반사·실내 조건을 측정하고 적용 범위를 기록한다.

```bash
rviz2 --ros-args -p use_sim_time:=false
```

**통과:** 벽이 겹쳐 두 겹으로 생기지 않고, scan이 벽과 정렬되며, loop 복귀 오차와 위치 drift를 독립 측정으로 기록한다.
`failed to compute odom pose`가 반복되면 scan 시각의 TF/시간/IMU·odometry 입력을 확인한다.
시각화가 늦게 뜬다고 동일 launch를 추가로 띄우지 않는다.

차량을 완전히 정지시키고 개인 측정 지도 폴더에 저장한다.

```bash
mkdir -p ~/mrider-maps/vehicle1
ros2 run nav2_map_server map_saver_cli \
  -f "$HOME/mrider-maps/vehicle1/site_01" --ros-args -p use_sim_time:=false
ls -l ~/mrider-maps/vehicle1/site_01.*
```

**통과:** YAML과 영상 파일이 모두 존재하며, YAML의 image 경로·해상도·원점과 실제 RViz 지도가 맞는다.
저장 결과와 작성 bag·소스·보정값을 함께 보관한다. 저장소의 `depot.yaml`은 모의 환경 지도이며 실차 건물 지도 대신 사용하지 않는다.

## 6. 저장 지도 위치 추정과 조건부 Nav2 주행

먼저 SLAM launch 전체를 Ctrl+C로 종료한다. 그 launch가 포함한 EKF도 종료된다.
단독 EKF가 따로 남아 있지 않은지 `ros2 node list`로 확인한 뒤 저장 지도를 로드한다.

```bash
ros2 launch mitt_navigation localization.launch.py use_sim_time:=false \
  map:="$HOME/mrider-maps/vehicle1/site_01.yaml"
```

이 launch는 AMCL과 EKF를 시작한다. 별도 EKF를 유지하는 경우에만 `ekf:=false`를 지정한다.
RViz의 **2D Pose Estimate**로 지도에서 관측한 실제 위치·방향을 입력하고 scan 정렬을 확인한다.
이는 운영자의 초기 위치 추정이며, 실시간 Ground Truth pose를 계속 주입하는 구성이 아니다.

**통과:** `/amcl_pose`와 `map→odom→base_link`가 존재하고, 실제 수동 이동에서 pose가 지도에 맞는다.
AMCL은 초기 pose가 없으면 `map→odom`을 제공하지 않을 수 있으므로 이 상태에서 Nav2 goal부터 보내지 않는다.
SLAM과 AMCL은 같은 `map→odom`을 발행하므로 동시에 실행하지 않는다.

### Nav2 실행 전 추가 통과 조건

현재 공유 Nav2는 **0.6 m/s 목표, 후진 허용 RPP·REEDS_SHEPP**를 사용하지만 plugin의 초기 bench 제한은
**0.5 m/s·전진 전용**이다. 그대로 연결한 경로가 hardware 검사를 거부할 수 있다.
실차에서 검증한 속도·후진·제동·후방 사각지대·기계 조향 범위를 팀과 합의하고, 상위 요청과 hardware 한계를 일치시킨 뒤 진행한다.
공유 `nav2_params.yaml`을 개인 실험 편의상 고치거나, 검증 없이 plugin 제한을 올려 오류를 지우지 않는다.
필요한 공통 설정 변경은 팀 규칙에 따른다. **현재 이 통과 조건은 미완료다.**

조건 충족 후 터미널 E에서:

```bash
ros2 launch mitt_navigation nav2.launch.py vehicle:=1 use_sim_time:=false
```

다른 조회 터미널에서:

```bash
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 param get /planner_server GridBased.minimum_turning_radius
ros2 param get /controller_server FollowPath.desired_linear_vel
ros2 param get /controller_server FollowPath.allow_reversing
ros2 action list -t
ros2 topic info /cmd_vel --verbose
```

**통과:** 차량 1 geometry가 적용되고 planner radius는 현재 실측 기준 2.21 m다. `WRONG VEHICLE` 경고가 없어야 한다.
launch가 보낸 설정과 실제 parameter가 합의한 운용 범위에 맞아야 한다. 이 launch의 필수 검사는 vehicle·domain·측정 회전 반경이며,
모든 실차 안전 검증을 대신하지 않는다.

RViz에서 현재 위치·지도·costmap을 확인한 뒤 짧고 여유 공간이 충분한 직선 goal부터 요청한다.
빈 RViz로 시작했다면 **Panels → Add New Panel → `nav2_rviz_plugins/Navigation 2`**를 추가하고,
도구 추가에서 **`nav2_rviz_plugins/GoalTool`**을 선택한다. 목표를 요청하기 전에 Navigation 2 패널에서
서버 연결과 목표 취소 기능을 확인한다. 일반 RViz의 `2D Goal Pose`만 추가된 상태와 구별한다.
직선 도착·실제 정지 → 넓은 좌회전 → 넓은 우회전 → 독립 정지 검증 순서로 진행한다.
좌표를 모르는 상태에서 예제 `(1,0)` 같은 값을 그대로 보내지 않는다.
현재 공식 goal tolerance 기본값은 위치/방향 각각 **0.6 m / 0.6 rad**이며, 이전 팀 2D 시험의 0.2 m / 0.25 rad와 다르다.
Nav2 결과 SUCCESS와 독립 측정 목표 오차·정지·개입 횟수를 함께 기록한다.

**주행 중단:** 정상 중단은 RViz의 Nav2 cancel 기능으로 목표 취소를 요청하고 실제 정지를 확인한다.
긴급 상황에서는 ROS 화면이나 서비스 응답을 기다리지 않고 검증된 물리 E-stop/RC 인계 절차를 사용한다.
조이스틱 zero 한 번은 mux timeout 뒤 Nav2 입력에 다시 우선권을 줄 수 있으므로 영구 정지 명령이 아니다.

## 7. 기록·종료·고장 후 복구

먼저 출력 경로가 새 회차인지 확인하고 bag을 기록한다. 아래는 관측·명령·TF를 함께 보존하는 예다.
raw 영상은 저장량이 크므로 노트북 디스크 여유와 실제 기록 속도를 확인하고 짧은 검증 회차부터 시작한다.

```bash
mkdir -p ~/mrider-records
record_dir="$HOME/mrider-records/vehicle1-$(date +%Y%m%d-%H%M%S)"
ros2 bag record -o "$record_dir" \
  /scan /camera/image_raw /camera/camera_info /imu/data \
  /mitt/dbw/command /mitt/dbw/status /joint_states \
  /ackermann_steering_controller/odometry /odometry/filtered \
  /tf /tf_static /map /amcl_pose /joy /cmd_vel /cmd_vel_joy \
  /ackermann_steering_controller/reference_unstamped
```

해당 단계에서 없는 Topic은 기록되지 않는다. 필수 Topic 누락은 N/A로 숨기지 말고 단계별로 판정한다.
bag 종료 후 `ros2 bag info "$record_dir"`로 타입·메시지 수·기간을 확인하고, `/tf_static`·CameraInfo·실측 status가 실제로 포함됐는지 본다.
sensor BEST_EFFORT와 static TF TRANSIENT_LOCAL 등 발행 QoS를 `ros2 topic info --verbose`로 확인하고 수신 누락을 점검한다.
정지 지연·최대 status 공백·명령과 실측 각도 오차는 같은 시간축으로 분석한다.

기록한 bag에는 실제 `/mitt/dbw/command`가 들어 있으므로 **실차 domain 11에서 replay하지 않는다.**
재생은 차량·agent·hardware plugin이 없는 별도 domain에서 관측 Topic만 선택하고 `--clock` 및 시각화의
`use_sim_time:=true`를 맞춘다. 기록된 `/tf`와 새 EKF/SLAM이 같은 변환을 중복 발행하지 않게 분리한다.

정상 종료는 목표 취소·실제 정지 확인 → 물리 권한 해제 → teleop/Nav2/SLAM 또는 AMCL 종료 → bringup 종료 → agent 종료 순서다.
launch 종료가 실제 정지를 보장한다고 가정하지 않는다. 기록 담당자는 마지막 정지 상태와 종료 시각을 남긴다.

USB/status 오류 시에는 MCU의 자체 정지, plugin의 중립 요청·fault latch와 hardware ERROR를 각각 확인한다.
USB가 끊기면 호스트의 중립 요청이 MCU에 전달된다고 보장할 수 없다.
**plugin은 Nav2 goal을 자동 취소하지 않는다.** 운영자는 남은 goal을 취소하고 teleop 등 이동 입력을 종료한 뒤,
실제 정지·물리 권한 해제·원인 해결을 확인하고 hardware/bringup을 수동 재구성한다.
복구 후 이전 목표나 입력이 남아 곧바로 주행하지 않는지도 별도로 시험한다.

| 증상 | 먼저 확인할 것 | 다음 단계 |
|---|---|---|
| `mitt_hardware` 또는 agent package 없음 | package prefix·install-real/uros overlay | 설치 설명서의 빌드와 source 순서부터 확인 |
| `calibration ... unverified` | 실제 보정·firmware 기준·설정 install 반영 | 근거 없이 true로 바꾸지 않음 |
| status 없음 | USB 장치 소유권·agent 1개·firmware domain11·메시지 버전 | 구동 차단 상태에서 연결 확인 |
| 오래된/미래 stamp | micro-ROS session 동기·노트북 시계·실제 최대 지연 | timeout을 늘리기 전에 원인 측정 |
| controller active인데 구동 불가 | hardware component state·14개 interface·status fault/mode | unconfigured이면 단순 메시지 재송신으로 복구되지 않음 |
| 조향/속도/후진 명령 거부 | `v,ω`와 `δ=atan(Lω/v)`, 실제 한계 | 불가능한 명령을 반복하거나 clamp로 숨기지 않음 |
| SLAM odom pose 실패 | EKF 1개·odom/IMU·scan 시각 TF·use_sim_time false | 가짜 pose/static TF 추가 금지 |
| RViz map 없음 | SLAM인지 AMCL인지, 초기 pose, map→odom | 중복 launch 대신 입력 단계부터 진단 |
| 정지 후 입력이 돌아와도 재출발 안 함 | 의도된 hardware fault latch | 실제 정지·원인 해소 후 controller/bringup을 수동 재구성 |

같은 장애를 해결하려고 전체 ROS 프로세스를 일괄 종료하거나 launch를 반복 중복 실행하지 않는다.
이번 회차가 시작한 프로세스만 정리하고 실패 기록도 보관한다. 주요 원인·수정·재검증은 [실험 기록](experiment-log.md)에 추가한다.

이 절차의 명령·Topic·기본값은 현재 checkout의
[real launch](../ros2_ws/src/mitt_bringup/launch/real.launch.py),
[controller 설정](../ros2_ws/src/mitt_control/config/mitt_controllers.yaml),
[mux 설정](../ros2_ws/src/mitt_control/config/twist_mux.yaml),
[EKF 설정](../ros2_ws/src/mitt_localization/config/ekf_indoor.yaml),
[SLAM launch](../ros2_ws/src/mitt_navigation/launch/slam.launch.py),
[AMCL launch](../ros2_ws/src/mitt_navigation/launch/localization.launch.py),
[Nav2 설정](../ros2_ws/src/mitt_navigation/config/nav2_params.yaml)을 대조했다.
새 노트북 설치와 아래 실차 시험 자체는 이 문서 작성 환경에서 수행하지 않았다.

## M2·M3·M4 실환경 검사

2026-11-28에 별도 검사표를 이 절로 통합했다. 아래 실센서·firmware·실차 항목은 **NOT RUN**이다.
강의 기준과 실측 합격을 구분하며, 모의 시험 PASS로 대체하지 않는다.

<a id="sensor-calibration"></a>

## M4 — 센서 보정과 관측부터

출처: [M4 Perception](https://jrkwon.github.io/mrider/learn/m4-perception/#lecture).
단안 카메라의 풍부한 영상 정보와 LiDAR의 직접 거리 관측을 함께 검증하는 것이 기본이다.
현재 센서 주행은 학습 모델을 사용하지 않는다. 영상에 물체가 보이는 것과 자동 장애물 판정은 별개다.

| 시험 | 방법 | 기준·증거 |
|---|---|---|
| 센서 계약 | 실제 scan 각도 간격·유효 거리, 영상 해상도/FOV·주기 측정 | 모델·장착·버전, 측정표. scan 약 10Hz는 전형값이며 모델별 기준 확정 |
| 주기 | IMU와 DBW 상태의 주기·최대 지연 기록 | 강의 기준 IMU ≥100Hz, DBW 상태 ≥50Hz. 평균 주기만으로 timeout 통과 처리하지 않음 |
| 카메라 | global shutter 확인, 체커보드 내부 보정·왜곡 보정 | 강의 목표 재투영 오차 약 0.3px 미만. 실제 오차·보정 해상도·CameraInfo 저장 |
| LiDAR 외부 보정 | 수직 평면 벽의 실측 거리·yaw 및 좌우 부호 비교 | +X 전방, 미러링 없음. 오차 허용치는 측정 장비와 운용 범위에 맞춰 사전 확정 |
| 차량 1 본네트 장착 | 후륜 축 지면 기준 xyz/rpy, scan 높이·기울기, 전후좌우 표적과 탑승 상태별 차체 가림 확인 | [장착 기록](rplidar-a2-setup.md#vehicle1-bonnet-mount). URDF 실측 반영과 후방 가시성 확인 전 자율 후진 금지 |
| 공동 표적 투영 | scan 취득 시각 TF와 CameraInfo로 영상에 점 투영 | 올바른 optical frame에서 z>0, 영상 내부·유효 range만 사용. 보정값을 임의 픽셀 offset으로 덮지 않음 |
| 사각지대 | 낮은 책, 거리별 의자 다리, 검은 무광, 유리/광택, 소등 장면 | 각 센서의 관측/누락과 이유를 표로 기록. 사람을 충돌 시험 표적으로 사용하지 않음 |
| 보정 오류 주입 | replay 전용 TF에 yaw +5°를 주어 정지·회전 구간 비교 | 정상/오류 overlay와 정합 오차 저장. 실제 차량 URDF를 바꾸거나 중복 TF 발행하지 않음 |

공식 IMU는 Teensy 측에서 발행하는 BNO085 계열 설계다. 노트북용 IMU 드라이버를 중복 실행하지 않는다.
실제 차량 구성이 다르면 인터페이스 소유자와 변경 근거를 기록한다.

팀 구현 계약으로 영상·scan의 상대 시각 오차 상한을 정한다. 지연·TF 부재·CameraInfo 불일치·NaN/Inf는
유효 관측과 구별하여 상태로 내보낸다. overlay는 보정 검증이며 자동 장애물 인식의 합격 증거가 아니다.
정적 extrinsic만으로 이동 중 비동기 센서의 오차가 해결되지 않으므로 회전·이동 bag에서도 검증한다.

### 기록·재생 인계물

ROS2 bag에 `/scan`, `/camera/image_raw`, 실제 CameraInfo 토픽, `/imu/data`, `/mitt/dbw/status`,
`/tf`, `/tf_static`을 기록한다. CameraInfo 추가는 overlay 재현을 위한 팀 요구사항이다.
토픽 이름·형식·QoS·메시지 수·시각 구간, 코드/보정 파일 해시를 함께 저장한다.
재생 시작 전에 static TF와 CameraInfo가 실제 수신되는지 확인하고, 누락 시 해당 시험은 NOT RUN이다.

bag replay는 차량과 분리한 ROS_DOMAIN_ID에서 `use_sim_time`과 단일 `/clock`을 맞추고 DBW 출력은 비활성화한다.
M4의 loop 재생은 시각화용이다. 시계 역행 시 cache를 지우고 정지하는 동작을 검증하기 전 제어 폐루프에 적용하지 않는다.
기존 팀 2D 시뮬레이션의 카메라 분할 노드는 overlay를 발행하지만 이 문서의 공식 실차 bringup에는 포함되지 않는다.
실제 센서 bag을 위한 완결된 replay·구동 차단 launch는 아직 검증하지 않았다.
실카메라 보정·시각 계약을 우선 검증한다. 기존 팀 2D 인지 설명서는 문서 정리 대상으로 옮겼으며, 해당 코드가 공식 실차 perception으로 연결됐다는 뜻은 아니다.

## M2 — 경로 추종과 조향 servo의 경계

출처: [M2 DBW/Steering](https://jrkwon.github.io/mrider/learn/m2-dbw-steering/).
Nav2의 목표를 Teensy가 실제 바퀴 조향각으로 추종해야 한다. 모터 드라이버에 전달되는 effort와 rad 단위 setpoint를 구분한다.

| 시험 | 방법 | 강의 목표·팀 기록 |
|---|---|---|
| 센서/영점 | load-side 절대 센서 전체 travel, 중간점, 재부팅 확인 | single-turn shaft ≤340°, wrap 없음, 선형 보정 잔차 약 0.5° 미만. k가 degree/count이면 rad 변환 명시 |
| 추종 | 측정각과 목표각의 step/sweep 기록 | 정상상태 오차 ≤1°, ±20° sweep RMS ≤1.5°, 10° step 90% 도달 ≤400ms, overshoot ≤15% |
| 세 주기 | host·MCU·driver pulse 각각 계측 | setpoint ≥50Hz, 루프 ≥200Hz. 실제 PWM frame rate는 측정 후 고정 |
| 실패/복구 | sensor fault·limit·stall·전원 손실을 담당자 벤치 절차로 검사 | 명령 echo 금지, fault/측정각/전류/권한 기록. 실차 범위를 넘는 step은 인가하지 않음 |

단계 1에서 ≤1°와 지속 진동 없는 동작을 확보하지 못하면 무한 조정하지 않고 공식 E4 대안 검토로 넘긴다.
부하·노면에서의 재시험은 별도다. 소프트웨어 saturation만으로 조향 기계 한계 검증을 대체하지 않는다.

## M3 — 권한과 고장별 정지 동작

출처: [M3 Teleop/Safety](https://jrkwon.github.io/mrider/learn/m3-teleop-safety/).
권한 순서는 E-stop → motor relay MUX → hardware RC signal MUX → serial RC → laptop autonomy다.
상위 하드웨어 계층을 소프트웨어 명령 선택기로 대체하지 않는다.

| 고장 | 기대 동작·검증 증거 |
|---|---|
| command stale | 500ms watchdog 기준, ESTOP 상태·실측 정지 확인. 유효성 없는 heartbeat 재발행 금지 |
| USB 단절 | MCU의 자체 timeout·실제 정지를 확인. 호스트는 stale status를 감지해 plugin 중립 요청·fault latch·hardware ERROR를 발생시키는지 별도로 확인. 끊어진 USB로 중립 전달을 보장하지 않음. plugin은 Nav2 goal을 자동 취소하지 않으므로 운영자가 목표를 취소하고 fault 복구 전에 이전 목표가 남아 있지 않은지 확인 |
| reset | pulse 중단과 driver signal-loss timeout을 계측 |
| firmware hang | reset 시험과 별도. 마지막 pulse가 유지될 수 있으므로 완료된 루프만 watchdog을 갱신하고 실제 hang에서 reset·정지 확인 |
| hardware E-stop | traction 전원 차단·relay coil 해제·조향 freewheel 확인. 소프트웨어 timeout의 조향 centering과 구분 |
| 복구 | driver 재부팅 전 양 채널 neutral과 RC stick 중앙 확인. 해제만으로 자율 재출발하지 않음 |

RC 상실·logic brownout·조향 한계·각도 센서 단절도 공식 failsafe matrix와 대조한다.
실패 유도는 전류 제한 및 독립 정지 담당자를 갖춘 공식 벤치 절차로만 수행한다.
M3 Stage 0~5 순서를 지키며, reset/hang 결과를 서로의 합격 증거로 재사용하지 않는다.
자율 권한은 Stage 5 이후 허용한다. 초기 지상 시험의 보행 속도 제한·동행 운전자 조건을 유지하고 실제 coast-down 거리를 측정한다.
