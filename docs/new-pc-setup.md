# 새 노트북 설치 설명서 — Ubuntu 22.04 · ROS 2 Humble · 실차

**기준일: 2026-12-08.** Ubuntu 22.04 LTS에서 Docker 없이 공식 `mitt_*` 스택과 팀 `mitt_hardware`를 설치한다.
차량은 **vehicle 1 / ROS domain 11**, LiDAR는 **RPLiDAR A2M4-R2**, MCU는 Teensy다.
카메라 모델·보정 파일·USB serial은 실제 장치에서 확인한다. 학습 모델·CUDA는 이 경로의 필수 조건이 아니다.

**장착 정보 갱신(12/03):** LiDAR는 **앞바퀴 조향축 부근 본네트**에 설치한다.
현재 URDF에는 기존 마스트 위치가 남아 있으므로, [장착 측정·TF·가림 검증](rplidar-a2-setup.md#vehicle1-bonnet-mount)을 완료해야 한다.
노트북 설치와 센서 단독 확인은 진행할 수 있지만, 새 장착 TF를 반영하기 전 SLAM/AMCL/Nav2 실차 시험으로 넘어가지 않는다.

이 문서는 **설치 → 소스 전달 → 빌드 → 차량 없는 시험 → 장치 준비**까지다.
이후 통신·bench·수동 주행·지도 작성·자율주행은 [실차 연결·주행·검증 설명서](real-world-test-guide.md)를 순서대로 따른다.
각 단계의 통과 조건을 확인하고 다음 단계로 이동한다. 이전 단계가 실패했는데 오래된 install을 source해 계속하지 않는다.

| 현재 확인한 것 | 아직 실제 차량에서 확인할 것 |
|---|---|
| Humble 컨테이너에서 hardware 시험 56개 통과(2026-11-30) | 이 새 노트북의 설치·빌드·시험 재실행 |
| 축거 0.533 m, 윤거 0.435 m, 바퀴 반경 0.101 m, 최소 회전반경 2.10 m | DBW 조향 이후 회전반경, footprint·센서 장착 위치 재확인 |
| 공식 controller와 plugin의 모의 DBW 연결 | 실제 firmware·시간 동기·명령/상태 ≥50 Hz·독립 정지 |
| 보정 누락 시 plugin 초기화 거부 | 조향 기준·`meters_per_tick` 확정 후 보정 승인 |
| plugin 초기 제한 0.5 m/s·전진 | Nav2 기본 0.6 m/s·후진 요청과 검증된 운용 범위 일치 |

설치 성공은 주행 허가가 아니다. 현재 `calibration_verified: false`를 오류 회피용으로 바꾸지 않는다.
실차 시험은 아직 **NOT RUN**이다. [hardware 구현·시험 근거](../ros2_ws/src/mitt_hardware/README.md)를 함께 읽는다.

## 1. OS와 ROS 2 설치

ROS 1, Conda, 기존 Docker workspace를 source하지 않은 새 터미널에서 확인한다.

```bash
cat /etc/os-release
uname -m
locale
```

**통과:** Ubuntu `22.04` / `jammy`, 지원 아키텍처 `x86_64` 또는 `aarch64`, UTF-8 locale.
Mint/Ubuntu 20.04에는 아래 Jammy 패키지를 설치하지 않는다. `source`는 설치 명령이 아니다.

```bash
sudo apt update
sudo apt install -y locales software-properties-common curl ca-certificates
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
sudo add-apt-repository universe

# 공식 ros2-apt-source 1.3.0 Jammy 파일과 SHA256을 함께 고정
curl --fail --location --retry 3 \
  https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.jammy_all.deb \
  -o /tmp/mrider-ros2-apt-source.deb
printf '%s  %s\n' \
  110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76 \
  /tmp/mrider-ros2-apt-source.deb | sha256sum --check
# 위 검사 OK를 확인한 뒤 설치
sudo dpkg -i /tmp/mrider-ros2-apt-source.deb
sudo apt update
sudo apt upgrade
sudo apt install -y ros-humble-desktop ros-dev-tools
source /opt/ros/humble/setup.bash
printenv ROS_DISTRO
ros2 pkg prefix rclcpp
```

**통과:** SHA256 OK, apt 오류 없음, `ROS_DISTRO=humble`, `rclcpp` 경로 `/opt/ros/humble`.
OS 업데이트가 재부팅을 요구하면 먼저 재부팅한다. 특히 새 22.04의 systemd/udev 업데이트를 건너뛰지 않는다.
출처: [ROS Humble 공식 절차](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html),
[공식 apt 저장소 설정 원문](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/_Apt-Repositories.rst),
[ros2-apt-source 1.3.0](https://github.com/ros-infrastructure/ros-apt-source/releases/tag/1.3.0).

## 2. 현재 소스를 새 노트북으로 전달

**팀 main의 12/07 센서 변경과 교수님 main의 F710 변경을 합친 12/08 전달본**을 사용한다.
`mitt_hardware`를 포함한 전체 소스의 정확한 버전은 전달본 `manifest.json`의 `base_commit`과 파일별 SHA256을 기준으로 한다.
원격 branch 이름만 같다는 이유로 전달본과 같은 소스라고 가정하지 않는다.

- `mrider-real-laptop-2026-12-08-sync.tar.gz`
- `mrider-real-laptop-2026-12-08-sync.tar.gz.sha256`

두 파일을 새 노트북의 `~/Downloads`에 복사한다. 전달본은 Git bundle, tracked 변경 patch,
새 파일, SHA256 manifest와 복원 스크립트로 구성된다. 다른 PC의 build/install cache는 가져오지 않는다.

```bash
sudo apt install -y git python3
cd ~/Downloads
sha256sum --check mrider-real-laptop-2026-12-08-sync.tar.gz.sha256
# OK일 때만 아래 압축 해제와 복원 진행
tar -xzf mrider-real-laptop-2026-12-08-sync.tar.gz
bash mrider-real-laptop-2026-12-08-sync/restore.sh "$HOME/mrider-team"
git -C ~/mrider-team branch --show-current
git -C ~/mrider-team rev-parse HEAD
git -C ~/mrider-team remote -v
git -C ~/mrider-team status --short
```

**통과:** 복원기가 `SOURCE VERIFIED`를 출력하고 branch는 `sw/software-autonomy`다.
Git HEAD·manifest·archive SHA256을 함께 기록한다. 복원기는 기존 `~/mrider-team`을 덮어쓰지 않는다.

### 이미 12/06 전달본을 설치한 노트북

이번 변경에는 센서 driver와 launch 코드가 포함되므로 **문서만 교체하는 갱신이 아니다.**
Ubuntu/Humble과 agent가 정상 설치돼 있으면 §1·4를 반복할 필요는 없지만, 센서 소스 설치·실차 workspace 재빌드·시험은 필요하다.

1. `git status --short`, 보정 YAML, `~/.config/mrider/`의 환경·장치 설정과 기존 시험 기록을 먼저 별도로 보관한다.
2. 새 전달본을 **별도 폴더**에 복원해 manifest를 검증하고 기존 소스와 비교한다.

   ```bash
   cd ~/Downloads
   bash mrider-real-laptop-2026-12-08-sync/restore.sh "$HOME/mrider-team-20261208-review"
   diff -u ~/mrider-team/ros2_ws/src/mitt_hardware/config/vehicles.yaml \
     ~/mrider-team-20261208-review/ros2_ws/src/mitt_hardware/config/vehicles.yaml
   diff -u ~/mrider-team/ros2_ws/src/mitt_description/config/vehicles/vehicle1.yaml \
     ~/mrider-team-20261208-review/ros2_ws/src/mitt_description/config/vehicles/vehicle1.yaml
   ```

3. `diff`의 차이를 검토하고 증거가 있는 현장 보정·설정은 유지한다. 새 전달본의 `false/0.0/unconfirmed`로 덮어쓰거나,
   반대로 미검증 값을 새 소스에 자동 복사하지 않는다. 팀리드와 검토한 뒤 기존 checkout에 변경을 병합하거나 새 checkout을 배치한다.
4. 이 문서의 나머지 명령은 `~/mrider-team`을 배치 경로로 사용한다. 새 경로를 계속 사용할 경우 모든 `cd/source`와 공통 환경 파일을 함께 바꾼다.
   **빌드한 workspace를 나중에 이동하지 않는다.** 기존 build/install을 새 소스에 복사하지 않고 §3·5·6을 실행한다.
5. 환경 파일의 driver 경로와 실장 장치 경로를 확인한다. `rplidar_ros`의 옛 단독 실행 명령은 새 `sensors.launch.py` 명령으로 바꾼다.


remote는 `origin=https://github.com/dongguekim-rgb/mrider.git`, `upstream=https://github.com/jrkwon/mrider.git`이다.
교수님 main을 받는 것과 로컬 hardware 구현을 전달하는 것은 별개다. 개인 Lab 저장소를 사용하지 않는다.

```bash
# 사용자 지정 Git identity: 이 checkout에만 적용
git -C ~/mrider-team config user.name junkybox
git -C ~/mrider-team config user.email tim020@naver.com
mkdir -p ~/mrider-deployment-records
git -C ~/mrider-team rev-parse HEAD > ~/mrider-deployment-records/source-head.txt
git -C ~/mrider-team status --short > ~/mrider-deployment-records/source-status.txt
```

향후 검증된 변경이 원격에 올라가면 해당 **커밋을 확인한 clone**으로 이 단계를 대체할 수 있다.
전달본 복원과 clone을 같은 디렉터리에 연달아 실행하지 않는다.

## 3. 실차 패키지 의존성 설치

```bash
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
sudo apt install -y build-essential cmake git python3-colcon-common-extensions \
  python3-rosdep python3-vcstool python3-pytest python3-yaml v4l-utils \
  ros-humble-controller-manager ros-humble-hardware-interface \
  ros-humble-ackermann-steering-controller ros-humble-joint-state-broadcaster \
  ros-humble-robot-localization ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-twist-mux ros-humble-joy ros-humble-teleop-twist-joy \
  ros-humble-usb-cam ros-humble-camera-calibration \
  ros-humble-rqt-image-view ros-humble-tf2-tools
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
dpkg-query -W 'ros-humble-*' > ~/mrider-deployment-records/ros-debs.tsv
```

**통과:** apt/rosdep 오류 없음. `rosdep init`은 최초 한 번, `rosdep update`는 일반 사용자로 실행한다.
새 apt 버전과 기존 시험 환경은 다를 수 있으므로 패키지 버전을 기록하고 시험을 다시 실행한다.
**현재 실차 LiDAR driver는 `sllidar_ros2`다.** 초기형 A2 firmware 1.20에서 apt `rplidar_ros` 2.1.4가 종료되는 문제가
12/07 팀 센서 시험에서 확인돼, [팀 센서 변경](https://github.com/dongguekim-rgb/mrider/pull/4)이 source build로 전환했다.
기존 `rplidar_ros`가 설치돼 있어도 이 경로에서는 실행하지 않는다.

소스 핀은 [sensors.repos](../ros2_ws/sensors.repos)의 `34300099fadfc772965962dec837bf436706188f`다.
아래 helper는 기존 driver의 로컬 변경·다른 origin·다른 revision을 발견하면 덮어쓰지 않고 중단한다.
그 뒤 팀 setup script가 usb_cam/RViz, dialout/video 그룹과 고정 장치 이름을 준비한다.
**네이티브 로그인 사용자**로 sudo를 통해 실행한다. Docker root shell에 적용하는 명령이 아니다.

```bash
cd ~/mrider-team
bash tools/ros2/clone_sllidar_ros2.sh
sudo scripts/setup_sensor_laptop.sh
git -C ros2_ws/src/sllidar_ros2 rev-parse HEAD
# 그룹 적용을 위해 로그아웃 후 다시 로그인
```

**통과:** pin과 HEAD 일치, 설치 오류 없음. `/dev/mitt_lidar`는 CP2102 `10c4:ea60`,
`/dev/mitt_camera`는 카메라 `32e6:9221`의 capture node에 대한 팀 규칙이다.
다른 USB adapter/카메라나 여러 CP2102가 있으면 이 별칭을 그대로 신뢰하지 말고 §8에서 실제 장치를 대조한다.
setup script가 보여주는 기본 `colcon build` 안내 대신 이 문서 §5의 `install-real` 빌드를 사용한다.

## 4. micro-ROS agent 설치 — `~/uros_ws`

Teensy firmware를 노트북에서 자동 flash하지 않는다. 이 단계는 **호스트 agent** 설치다.
새 터미널에서 시작하며 기존 `~/uros_ws`가 있으면 덮어쓰지 말고 버전부터 확인한다.

```bash
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
mkdir -p ~/uros_ws/src
cd ~/uros_ws
git clone --branch humble https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
git -C src/micro_ros_setup checkout --detach 99757720fdf33031a41288d8b69c7c0356f2db64
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install --packages-select micro_ros_setup --parallel-workers 2
source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
git -C src/uros/micro-ROS-Agent checkout --detach c93ee764e0d2ef4907aeb29233c68cb5f4b56976
git -C src/uros/micro_ros_msgs checkout --detach c9062eb3860d16c1bff1423923de3b0956fd4734
ros2 run micro_ros_setup build_agent.sh --parallel-workers 2
source install/local_setup.bash
ros2 pkg prefix micro_ros_agent
ros2 pkg executables micro_ros_agent
vcs export --exact src > ~/mrider-deployment-records/micro-ros-exact.repos
```

**통과:** build 성공, `micro_ros_agent micro_ros_agent` 실행 파일과 `~/uros_ws` 아래 package 경로 확인.
firmware와 Humble·`mitt_msgs`·domain 11·serial 115200·시간 동기/QoS가 맞는지는 실제 연결 때 따로 확인한다.
설치 버전 근거: [micro_ros_setup](https://github.com/micro-ROS/micro_ros_setup/tree/99757720fdf33031a41288d8b69c7c0356f2db64),
[Agent](https://github.com/micro-ROS/micro-ROS-Agent/tree/c93ee764e0d2ef4907aeb29233c68cb5f4b56976),
[micro_ros_msgs](https://github.com/micro-ROS/micro_ros_msgs/tree/c9062eb3860d16c1bff1423923de3b0956fd4734).
이 소스 핀은 설치 레시피의 기준이며 팀 Teensy와의 연결 합격 기록은 아니다.

## 5. 팀 실차 workspace 빌드

기존 Docker의 `/work`, `/root`용 build/install을 복사하지 않는다. 네이티브 전용
**`build-real / install-real / log-real`**을 사용한다. 이 단계에는 Gazebo나 커스텀 시뮬레이터가 필요 없다.
공식 `mitt_bringup`이 `mitt_sim`의 설치 자산에 의존하므로 `mitt_sim`도 선택하되,
실차에서 실행하지 않는 `ros_gz_sim`, `ros_gz_bridge` 의존성만 명시적으로 제외한다.

```bash
source /opt/ros/humble/setup.bash
source ~/uros_ws/install/local_setup.bash
export PYTHONNOUSERSITE=1
cd ~/mrider-team/ros2_ws
rosdep install --from-paths \
  src/mitt_msgs src/mitt_description src/mitt_control src/mitt_localization \
  src/mitt_navigation src/mitt_hardware src/mitt_sim src/mitt_bringup src/sllidar_ros2 \
  --ignore-src --rosdistro humble -r -y --skip-keys 'ros_gz_sim ros_gz_bridge'
colcon --log-base log-real build \
  --build-base build-real --install-base install-real --symlink-install \
  --packages-select mitt_msgs mitt_description mitt_control mitt_localization \
  mitt_navigation mitt_hardware mitt_sim mitt_bringup sllidar_ros2 \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=ON
source install-real/setup.bash
ros2 pkg prefix mitt_hardware
ros2 pkg prefix mitt_bringup
ros2 pkg prefix sllidar_ros2
ros2 pkg prefix micro_ros_agent
cd ~/mrider-team
python3 scripts/check_vehicle_dims.py
dpkg-query -W > ~/mrider-deployment-records/apt-packages-final.tsv
```

**통과:** 선택한 9개 패키지의 build 성공, hardware/bringup/sllidar prefix가 `install-real` 아래다.
`vehicle 1: 4 measured`와 Nav2 radius **2.21 m**를 확인한다.
2.21 m는 2.10 m × 1.05를 cm 단위로 올림한 계획 반경이며 새 실측 결과가 아니다.
`catkin_make` / `catkin build`는 ROS 1 용이므로 이 workspace에서 사용하지 않는다.

## 6. 차량 없는 시험

실차 domain 11과 분리된 **domain 173·localhost**에서 실행한다. agent·센서·모터는 필요 없다.

```bash
source /opt/ros/humble/setup.bash
source ~/uros_ws/install/local_setup.bash
source ~/mrider-team/ros2_ws/install-real/setup.bash
export PYTHONNOUSERSITE=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=173
export ROS_LOCALHOST_ONLY=1
export MRIDER_HARDWARE_REPORT_DIR="$HOME/mrider-deployment-records/hardware-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$MRIDER_HARDWARE_REPORT_DIR"
cd ~/mrider-team/ros2_ws
colcon --log-base log-real test --build-base build-real --install-base install-real \
  --packages-select mitt_hardware --executor sequential --event-handlers console_direct+ \
  --ctest-args -j1 --output-on-failure
colcon test-result --test-result-base build-real/mitt_hardware --verbose
colcon --log-base log-real test --build-base build-real --install-base install-real \
  --packages-select mitt_bringup --executor sequential \
  --ctest-args -R 'test_vehicle_geometry|test_launch_refusal' \
  --event-handlers console_direct+
colcon test-result --test-result-base build-real/mitt_bringup --verbose
cd ~/mrider-team
python3 -m pytest tools/ros2/test_clone_sllidar_ros2.py -q
```

**과거 기준:** 11/30 시험은 28 core + 27 ROS plugin + 1 공식 controller 연결 = **56 passed, 0 failures**였다.
12/08 격리 Humble 시험은 hardware 63 PASS, bringup 44 PASS·미측정 차량2/3/88 skip3·기존 real launch 종료 코드 xfail1, helper 7 PASS였다.
새 노트북에서는 실제 출력·XML·보고서로 시험 수와 실패·skip 이유를 다시 기록한다.
다른 의존 패키지의 test wrapper 수를 hardware 시험 수에 더하지 않는다.
센서 driver build가 성공해도 실제 USB 입력 검증은 §8에서 별도로 수행한다.
실패하면 logs/버전/소스 hash를 비교하며, 시험 통과만으로 센서·firmware·실차가 검증됐다고 판단하지 않는다.

## 7. 매 터미널 공통 환경

아래는 한 번만 생성한다. 기존 파일이 있다면 먼저 내용을 보존/비교한다. `.bashrc`에 ROS 1과 여러 overlay를 무작정 추가하지 않는다.

```bash
mkdir -p ~/.config/mrider
cat > ~/.config/mrider/vehicle1.bash <<'EOF'
source /opt/ros/humble/setup.bash
MITT_VEHICLE=1 source "$HOME/mrider-team/ros2_ws/setup_env.sh"
source "$HOME/uros_ws/install/local_setup.bash"
source "$HOME/mrider-team/ros2_ws/install-real/setup.bash"
if [ -f "$HOME/.config/mrider/devices.bash" ]; then
  source "$HOME/.config/mrider/devices.bash"
fi
EOF
source ~/.config/mrider/vehicle1.bash
printenv ROS_DISTRO ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION
ros2 pkg prefix mitt_hardware
ros2 pkg prefix micro_ros_agent
```

**통과:** humble / 11 / 1 / rmw_fastrtps_cpp, 각각 올바른 workspace의 prefix.
`setup_env.sh`는 기본 `install`을 자동 source할 수 있으므로 **`install-real`을 마지막 overlay로** 읽는다.
차량 없는 domain 173 시험을 마친 터미널도 이 파일을 source한 뒤 domain 11을 확인한다.
원격 시각화 PC를 붙이기 위한 DDS 네트워크 개방은 이 노트북 단독 절차의 범위가 아니다.

## 8. USB 권한·포트·카메라 준비

```bash
sudo usermod -aG dialout,video "$USER"
# 로그아웃 후 다시 로그인하고 새 터미널에서 확인
id -nG
ls -l /dev/serial/by-id/
ls -l /dev/v4l/by-id/
v4l2-ctl --list-devices
```

**통과:** 현재 로그인 그룹에 dialout/video가 있고 장치를 각각 식별했다.
Teensy와 LiDAR를 `/dev/ttyACM0` 같은 번호만 보고 추측하지 않는다. 같은 USB 장치를 두 driver가 열지 않는다.
`chmod 777`이나 root로 ROS 실행은 권한 설정의 대안이 아니다.

실제 연결 경로를 입력하고 확인한다. 카메라는 metadata node가 아닌 영상 capture node를 선택한다.

```bash
read -r -p 'Teensy /dev/serial/by-id/...: ' DBW_PORT
read -r -p 'A2 /dev/serial/by-id/...: ' LIDAR_PORT
read -r -p 'Camera /dev/v4l/by-id/... capture node: ' CAMERA_DEVICE
for device in "$DBW_PORT" "$LIDAR_PORT" "$CAMERA_DEVICE"; do
  if [ ! -c "$device" ] || [ ! -r "$device" ] || [ ! -w "$device" ]; then
    printf 'FAIL: 장치/권한 확인 필요: %s\n' "$device"
  else
    printf 'OK: %s\n' "$device"
  fi
done
udevadm info --query=property --name="$DBW_PORT"
udevadm info --query=property --name="$LIDAR_PORT"
v4l2-ctl --device "$CAMERA_DEVICE" --list-formats-ext
```

**모두 OK일 때만** 다음으로 저장한다. serial이 없는 adapter는 담당자와 물리 USB 경로 또는 실제 속성 기반
udev 규칙을 확정한다. 다른 장치의 serial을 복사해 `/dev/mitt_dbw` 별칭을 만들지 않는다.

```bash
# 보정 파일이 준비된 경우 file:///절대경로/camera.yaml 입력, 아직 없으면 빈 값
read -r -p 'CameraInfo URL (미보정이면 Enter): ' CAMERA_INFO_URL
printf 'export DBW_PORT=%q\nexport LIDAR_PORT=%q\nexport CAMERA_DEVICE=%q\nexport CAMERA_INFO_URL=%q\n' \
  "$DBW_PORT" "$LIDAR_PORT" "$CAMERA_DEVICE" "$CAMERA_INFO_URL" > ~/.config/mrider/devices.bash
source ~/.config/mrider/vehicle1.bash
```

장치 경로와 공통 환경을 확인한 뒤 **차량 bringup 없이** 두 센서와 RViz를 함께 확인한다.
`install-real` 경로에서는 기본 `install/`을 요구하는 `scripts/sensors.sh` 대신 아래 명령을 사용한다.

```bash
source ~/.config/mrider/vehicle1.bash
ros2 pkg prefix sllidar_ros2
ros2 launch mitt_bringup sensors.launch.py \
  lidar_port:="$LIDAR_PORT" camera_device:="$CAMERA_DEVICE" \
  camera_info_url:="$CAMERA_INFO_URL"
```

LiDAR만 볼 때는 `camera:=false`, 카메라만 볼 때는 `lidar:=false`, 화면 없이 확인할 때는 `rviz:=false`를 추가한다.
이 launch는 Teensy·`mitt_hardware`·차량 controller를 실행하지 않는다.
팀 12/07 기록의 `/scan` 11.5 Hz, 영상 30 fps는 비교 기준이며 새 노트북의 측정값을 대신하지 않는다.
실제 `ros2 topic hz /scan`, `ros2 topic hz /camera/image_raw`와 stamp/frame·유실을 확인한다.
카메라 `exit -6` 이후 자동 재시작 사례가 있으므로 영상 복귀만으로 연속 운용을 합격시키지 말고 최초 종료 로그를 남긴다.

공식 camera launch는 **1280×720 / 30 fps / MJPEG→RGB**다. 해당 mode가 장치에서 지원되는지 확인한다.
미지원이면 지원 mode로 별도 driver를 구성하고 공식 bringup은 `camera:=false`로 실행한다.
영상이 나온다는 사실과 CameraInfo 보정 완료는 다르다. 단독 실행·보정은 아래 표의 문서를 따른다.

| 항목 | 단독 검증과 다음 단계 |
|---|---|
| LiDAR | [A2 단독 driver·baud·거리·frame 검사](rplidar-a2-setup.md). 현재 경로는 `sllidar_ros2`, 115200, `laser_link`. 확인 후 단독 sensor launch를 끄거나 real launch의 `lidar:=false`로 중복 방지 |
| 카메라 | [실차 설명서의 단독 검사](real-world-test-guide.md), [공식 CameraInfo 보정](build/06-bench-test.md#67-camera-intrinsics), [M4 검사표](real-world-test-guide.md#sensor-calibration). 장치 mode·frame·시각·실측 보정 |
| Teensy | [DBW 통합 계약](teensy-ros2-integration.md). 실제 firmware 버전·domain·message·timestamp·mode·fault·주기 |
| 차량 보정 | [hardware 보정 설명](../ros2_ws/src/mitt_hardware/README.md), [Calibration](design/calibration.md). 증거 없이 `calibration_verified` 변경 금지 |

현재 공식 Nav2 costmap은 `/scan`을 사용한다. 카메라를 설치했다고 영상 분할·카메라 장애물 회피가 자동 활성화되지 않는다.

## 9. 실차 실행과 문제 해결

이제 [실차 연결·주행·검증 설명서](real-world-test-guide.md)의 **통신 → 보정 → bench → 수동 주행 → SLAM → AMCL → 조건부 Nav2** 순서를 따른다.
그 문서의 조건을 충족하기 전에는 goal이나 주행 명령을 발행하지 않는다.

| 증상 | 확인·조치 |
|---|---|
| Humble setup 없음, `ros2` 없음 | OS/apt 설치부터 완료. `source`나 rosdep만으로 ROS가 설치되지 않음 |
| CMake가 `/work` 또는 `/root` 경로를 찾음 | 다른 PC/container cache 혼용. 소스는 보존하고 이 문서의 새 build-real/install-real 경로로 빌드 |
| `micro_ros_agent` 없음 | §4 build와 공통 overlay 순서 확인 |
| hardware package 없음 | 전달본 복원/manifest, §5 빌드와 `ros2 pkg prefix` 확인 |
| 보정 미확인 오류 | 의도된 거부. 실제 조향 기준·tick 보정·bench 근거 준비 |
| `/scan` 미수신 또는 `bad_array_new_length` | sllidar pin/build/prefix 확인. 옛 `rplidar_ros`가 실행 중인지, 장치 권한·중복 driver·115200 baud·전원·실제 A2/adapter 정보 확인 |
| `failed to compute odom pose` | encoder/IMU 입력과 EKF `odom→base_link`, scan 시각/TF 검사. fake TF/pose를 추가하지 않음 |
| Nav2가 시작되지 않음 | vehicle 1 / domain 11 / 측정 반경, map·TF·AMCL 확인 |
| command 거부 또는 fault 유지 | 하드웨어/firmware 상태와 운용 범위 불일치 확인. 정상 status 복귀만으로 재출발하지 않음 |

소스 manifest·apt 버전·firmware hash·장치 serial·보정 원자료·build/test XML·bag·실측 정지 결과를 함께 보관한다.
팀 기록에는 [실환경 검증 양식](real-world-validation-template.md)을 사용한다.
공식 시뮬레이션은 [교수님 twin 설명서](run-the-twin.md), 기존 platinum Docker의 경로 구분은
[컨테이너 설명서](existing-humble-container.md)를 따른다. 이 실차 설치만으로 Gazebo까지 설치되었다고 보지 않는다.
현장 잔여 검증은 [Merge 3 체크리스트](merge3-2026-12-07.md)의 12/08 갱신 내용과 공식 F710 검사를 따른다.
