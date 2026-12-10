# 실차 통합 설명서 — 새 노트북 설치부터 주행·검증까지

**2026-12-10 업데이트 · Ubuntu 22.04 네이티브 · ROS 2 Humble · vehicle 1 / domain 11.**
**이 문서 하나를 위에서 아래로 진행한다.** 설치·빌드·장치 준비·현장 인계·주행·검증 명령을 모두 모았다. 링크는 원문과 상세 근거이며 다른 설명서를 먼저 완료할 필요는 없다. 공식 `mitt_*` 스택과
[mitt_hardware](../ros2_ws/src/mitt_hardware/README.md)를 연결하는 절차다.
기존 `mrider_navigation_sim`의 모의 command·arm/start 서비스는 이 실차 절차에 사용하지 않는다.

12/08 격리 Humble 환경에서 9개 패키지 빌드, hardware·합성 F710 63개, bringup 44개, clone helper 7개가 통과했다. bringup에는 skip 3·기존 xfail 1이 따로 있다. 이는 새 노트북·실차 시험 결과가 아니다.
12/10에는 팀 main `fe5c6ee`의 firmware·`mitt_bench`·DDS 환경 변경을 통합했다.
사용자는 `/mitt/dbw/status`에서 조향값을 확인했다고 보고했지만 **현재 flash된 빌드는 미확인**이다.
실제 정지·권한·주행 검증의 bag·측정표는 아직 인계되지 않았다. 조향 기준과 `meters_per_tick`도 미확정이다.

**현재 차량 1의 기본 firmware 빌드는 벤치 전용이다.** `platformio.ini`의 `vehicle1`에는 RC·E-stop 감지 우회,
명령 방향으로 encoder 부호 추정, 부팅 자동 영점·임시 조향 scale·약한 자석 허용 설정이 있다.
중립 command도 AUTO 전환을 유발할 수 있으므로 실제 flash 확인 전에는 **agent·센서·상태 조회·기록까지만** 진행한다.
`real.launch.py`, teleop, Nav2, 직접 DBW publisher를 시작하지 않는다. 설정은
`firmware_drive_verified: false`, `firmware_build_sha256: unconfirmed`, `calibration_verified: false`를 유지한다.
`DbwStatus`에는 build ID가 없으므로 정상 mode/fault 출력만으로 주행용 firmware임을 확인할 수 없다.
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

**읽는 방법:** 새 노트북은 1단계부터 진행한다. 이미 설치했다면 2–8단계의 통과 조건을 확인하고 필요한 단계만 다시 실행한다.
각 명령 블록의 오류와 **통과/중단 조건**을 확인한 뒤 다음 블록으로 넘어간다. 이 문서 전체를 쉘에 한 번에 붙여넣지 않는다.
`ros2 launch`, `bag record`, `topic hz`, `tf2_echo`는 계속 실행되는 명령이다. 지정한 별도 터미널에서 실행하고, 조회만 끝낼 때 Ctrl+C를 사용한다.

| 순서 | 내용 |
|---|---|
| [1. 현장 준비](#field-preparation) | 장비·사람·E/C 인계·현재 미확정 사항 |
| [2. OS·Humble](#install-os) → [3. 소스 전달](#source-transfer) → [4. 의존성·LiDAR driver](#dependencies) | 새 노트북 준비 |
| [5. agent](#install-agent) → [6. 실차 빌드](#build-real) → [7. 차량 없는 시험](#software-test) | 설치·코드 검증 |
| [8. 환경·USB·센서 단독](#devices) → [9. 기록 시작](#start-recording) | 현장 실행 준비 |
| [10. 실제 통신·센서 보정](#bench-inputs) → [11. 차량 보정·controller](#hardware-bringup) | 구동 차단·bench에서 확인 |
| [12. F710·지상 수동 주행](#manual-drive) | 바퀴를 띄운 시험 후 실제 정지·권한 검증 |
| [13. EKF·SLAM](#mapping) → [14. AMCL·Nav2](#navigation) | 선행 조건 합격 후 진행 |
| [15. 결과·종료·복구](#results) | 정량 판정·증거 보관·다른 팀원의 재현 |

M2/M3/M4는 **학습 모듈**, Merge 3/4는 **통합 일정**, Stage 0–5는 **물리 bring-up 단계**다.
이 문서의 1–15단계와 서로 다른 번호 체계다. 말미의 M2/M3/M4 표는 단계별 상세 검증 근거로 사용한다.

시험 전 속도·조향·footprint·최소 회전반경·감속/정지 거리와 최대 지연을 실측 근거로 승인한다.
`simulation.yaml`의 수치는 승인된 실차 값이 아니다. fail/recovery를 명령값만으로 판정하지 않는다.
정지 요청과 실제 정지의 차이는 독립 계측으로 확인한다.
reset 시험을 firmware hang 합격으로 대체하지 않으며 hardware E-stop은 소프트웨어 정지와 구분한다.
권한 상실 후 자동 재출발을 막는 plugin의 fault latch는 소프트웨어 시험을 통과했으며,
같은 계약이 MCU·RC·driver를 포함한 실차에서도 지켜지는지 별도로 검증해야 한다.

세부 기준은 아래 M2/M3/M4 검사표, [A2 센서 검사](rplidar-a2-setup.md), [현재 입출력 구조](architecture.md)를 사용한다.
모든 회차는 9·15단계 방식으로 PASS/FAIL/NOT RUN과 증거를 기록한다. 별도 체크리스트 MD를 만들지 않는다.

<a id="field-preparation"></a>
## 1. 현장 준비와 E/C 인계

노트북·충전기, 소스 전달본과 SHA256 파일, USB 데이터 케이블, F710·전용 동글·배터리, RC 조종기,
차량 지지대, 줄자·각도계, 기록용 카메라와 충분한 저장 공간을 준비한다.
첫 지상 주행은 **RC를 쥔 동행 운영자, E-stop 전담자, 노트북 담당자의 세 사람**을 확보한다. 노트북 담당자가 E-stop 담당을 겸하지 않는다.
W는 소스·통신·controller 연결을, S는 실측·bag·영상·판정을 맡는다. 배선·firmware·물리 구동 허가는 E/C 담당자와 확인한다.

회차마다 주행 조작자·독립 정지 담당자·기록 담당자를 지정하고 다음 근거를 함께 확인한다.

E/C의 Stage 0–4 결과를 받되 현장 기록이 없으면 완료로 간주하지 않는다.

| 물리 단계 | 확인할 증거 |
|---|---|
| Stage 0 | 모터 없이 센서·micro-ROS·status, 30분 이상 USB 세션 안정성 |
| Stage 1 | 분리된 조향 모터의 위치 추종·기계 한계·stall·전원/PWM 상실 정지, 지속 진동 없음 |
| Stage 2 | 양 채널과 RC, 소프트웨어 override와 MCU를 멈춘 상태의 하드웨어 RC MUX 인계 |
| Stage 3 | 릴레이 MUX·E-stop, 노트북이 꺼져 있어도 정지, 부팅·고장 시 STOCK 복귀 |
| Stage 4 | 실제 차량을 지지대에 올려 정지·권한 시험 반복, 조향 한계·tick·부하 중 logic 전원 확인 |

구체적인 배선·MCU 시험은 E/C 담당자가 수행하고 W/S는 결과와 호스트 관측을 대조한다.
ground 시험인 Stage 5는 12단계에서 별도로 수행한다.

| 담당 | 인계·확인할 내용 |
|---|---|
| E → W | 실제 flash된 firmware의 소스 commit·환경 이름·추가 build flag·바이너리 SHA-256·flash 기록, domain 11·115200 baud·공통 메시지 계약 |
| E+C → W | 조향 중앙·좌우 기준과 단위·부호, 기계 한계, 거리/tick 원자료와 `meters_per_tick` |
| E+C → 독립 정지 담당자 | 구동 차단·logic 전원 구성, E-stop·RC takeover·watchdog·USB 단절·reset/hang 시험 근거 |
| W·S → 기록 담당자 | 설치·빌드·시험 결과, 실제 적용 설정, 공식 twin과 실차 구성 대조, 회차별 로그 |

통신·센서 단독 확인 → 보정과 물리 정지 확인 → controller 연결 → wheels-off F710 검증 순서로 진행한다.
이는 Merge 3의 연결 검증이며, 선행 조건을 통과한 뒤의 수동 지상 주행·지도 작성·Nav2는 Merge 4 범위다.
실행 명령과 합격 조건은 아래 단계별 절차를 따르고, 미완료 항목은 원인·현재 측정값·다음 담당·확인 시점을 기록한다.

**현재 중단 조건:** flash 빌드 미확인·벤치 우회 설정 또는 조향 기준·거리/tick 미확정이면 11단계 hardware 실행 전까지, 본네트 LiDAR TF 미반영이면
13단계 SLAM 전까지 진행한다. F710의 저속 고곡률·후진 처리와 운용 범위가 미합의라면 자유로운 스틱 주행을 하지 않는다.
Nav2 0.6 m/s·후진과 plugin 0.5 m/s·전진 제한이 일치하지 않으면 14단계 goal을 보내지 않는다.
실측·공통 설정 수정이 필요한 항목은 명령을 복사하는 것만으로 해결되지 않는다. 담당자와 근거를 확보한 뒤 이어간다.

<a id="install-os"></a>
## 2. OS와 ROS 2 Humble 설치

ROS 1, Conda, 기존 Docker workspace를 source하지 않은 새 터미널에서 확인한다. 이미 Humble이 정상 설치되어 있으면 확인 명령과 통과 조건을 대조하고 apt 재설치는 생략한다.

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

<a id="source-transfer"></a>
## 3. 현재 소스를 새 노트북으로 전달

새 노트북은 **팀 저장소의 `sw/software-autonomy` 브랜치를 clone**한다. 이 브랜치에는 `mitt_hardware`와 이 통합 설명서가 함께 있다.
Git 접근이 안 되는 현장이나 원격 branch가 아래 최소 버전보다 오래되었을 때는 아래 최신 Git bundle을 사용한다. **clone과 전달본 복원 중 하나만 선택**하며,
같은 디렉터리에 두 경로를 연달아 실행하지 않는다. 다른 PC의 build/install cache는 가져오지 않는다.

### 새 노트북 — Git으로 받기

`~/mrider-team`이 아직 없는 새 노트북에서 실행한다. 이미 있으면 아래 기존 checkout 절을 따른다.

```bash
sudo apt install -y git python3
git clone --branch sw/software-autonomy --single-branch \
  https://github.com/dongguekim-rgb/mrider.git "$HOME/mrider-team"
git -C ~/mrider-team remote add upstream https://github.com/jrkwon/mrider.git
git -C ~/mrider-team branch --show-current
git -C ~/mrider-team rev-parse HEAD
git -C ~/mrider-team merge-base --is-ancestor \
  923184bae7aef2e5dfbdf9fd3fd0eedcf0f53b6c HEAD
test -f ~/mrider-team/ros2_ws/src/mitt_hardware/src/mitt_system.cpp
```

**통과:** clone 성공, branch=`sw/software-autonomy`, 기반 커밋의 ancestry 검사와 구현 파일 확인 모두 종료 코드 0이다.
`merge-base`와 `test`는 정상일 때 출력이 없다. 실패하면 다른 branch나 오래된 소스를 받은 것이므로 계속 진행하지 않는다.
이후 아래 오프라인·기존 checkout 절은 건너뛰고 **이 단계 말미의 공통 Git identity·소스 기록 명령**을 실행한 뒤 4단계로 간다.

### Git 접근이 없거나 원격 버전이 오래되었을 때 — 최신 소스 bundle

**12/08 전달본에는 firmware 대응 변경이 없고, 초기 12/10 `mrider-native-2026-12-10.bundle`에는 통합 mapping launch가 없다. 아래 `mapping` 전달본을 사용한다.**
준비 PC의 `/home3/mjk/mrider-delivery/2026-12-10/`에서 아래 두 파일을 새 노트북의 `~/Downloads`로 복사한다.
이 전달본은 커밋된 소스와 이 설명서를 포함한다. 다른 PC의 build/install이나 노트북 밖에 저장된 현장 보정·장치 환경 파일은 포함하지 않는다. 차량 geometry는 저장소의 실측값을 유지한다.

- `mrider-native-mapping-2026-12-10.bundle`
- `mrider-native-mapping-2026-12-10.bundle.sha256`

`~/mrider-team`이 없는 새 노트북에서만 clone한다. 이미 있는 경우 다음 절의 병합 절차를 사용한다.

```bash
sudo apt install -y git python3
cd ~/Downloads
sha256sum --check mrider-native-mapping-2026-12-10.bundle.sha256
# OK일 때만 다음 블록 진행
```

```bash
git clone --branch sw/software-autonomy \
  "$HOME/Downloads/mrider-native-mapping-2026-12-10.bundle" "$HOME/mrider-team"
git -C ~/mrider-team remote set-url origin https://github.com/dongguekim-rgb/mrider.git
git -C ~/mrider-team remote add upstream https://github.com/jrkwon/mrider.git
git -C ~/mrider-team bundle verify "$HOME/Downloads/mrider-native-mapping-2026-12-10.bundle"
git -C ~/mrider-team merge-base --is-ancestor \
  923184bae7aef2e5dfbdf9fd3fd0eedcf0f53b6c HEAD
git -C ~/mrider-team branch --show-current
git -C ~/mrider-team status --short
```

**통과:** SHA256·bundle 검증·기반 커밋 검사 모두 성공, branch=`sw/software-autonomy`, 작업 트리 깨끗함.
실패하면 계속 설치하지 않는다. 이 절 말미의 Git identity·소스 기록을 진행한 뒤 4단계부터 새로 빌드한다.

### 기존 checkout이 있는 노트북

Git으로 갱신할 때는 먼저 `git status --short`와 차량 보정·장치 설정을 확인한다.
로컬 변경을 보존·검토한 뒤 **작업 트리가 깨끗하고 현재 branch가 `sw/software-autonomy`일 때만** 다음을 실행한다.

```bash
git -C ~/mrider-team fetch origin sw/software-autonomy
git -C ~/mrider-team log --oneline HEAD..origin/sw/software-autonomy
git -C ~/mrider-team merge --ff-only origin/sw/software-autonomy
git -C ~/mrider-team rev-parse HEAD
git -C ~/mrider-team merge-base --is-ancestor \
  923184bae7aef2e5dfbdf9fd3fd0eedcf0f53b6c HEAD
```

`--ff-only`가 거부하면 분기된 변경을 검토하며 reset/force로 덮어쓰지 않는다.
최소 커밋 검사가 실패하면 원격 branch가 오래된 것이므로 다음 단계로 가지 말고 아래 최신 bundle 경로로 갱신한다.
이번 갱신은 코드·환경 설정·패키지 추가를 포함하므로 **6·7단계 재빌드·시험이 필요하다.**
코드·의존성·보정이 바뀌었다면 4·6·7단계의 필요한 설치·빌드·시험을 다시 수행한다.

오프라인 bundle로 갱신할 때도 기존 차량 보정·환경·기록을 먼저 보존한다. 깨끗한 작업 트리의
`sw/software-autonomy`에서 아래처럼 **검증한 bundle을 fetch하고 비교한 뒤** fast-forward한다.
분기되었으면 멈추고 로컬 변경을 검토한다. reset/force나 기존 폴더 덮어쓰기를 하지 않는다.

```bash
cd ~/Downloads
sha256sum --check mrider-native-mapping-2026-12-10.bundle.sha256
# 검증 성공을 확인한 뒤 실행
```

```bash
git -C ~/mrider-team fetch "$HOME/Downloads/mrider-native-mapping-2026-12-10.bundle" \
  refs/heads/sw/software-autonomy
git -C ~/mrider-team log --oneline HEAD..FETCH_HEAD
git -C ~/mrider-team diff HEAD FETCH_HEAD -- ros2_ws/src/mitt_hardware/config/vehicles.yaml
# 차이와 보정값을 검토한 뒤 실행
```

```bash
git -C ~/mrider-team merge --ff-only FETCH_HEAD
git -C ~/mrider-team merge-base --is-ancestor \
  923184bae7aef2e5dfbdf9fd3fd0eedcf0f53b6c HEAD
```

새 `false/0.0/unconfirmed`를 오류 회피 목적으로 변경하지 않는다. 기존 승인값도 flash 이미지 확인 없이 자동 이관하지 않는다.
설정 변경 후 다시 build/source하며 이전 PC의 cache는 복사하지 않는다. 빌드한 workspace를 나중에 이동하지 않는다.

### 공통 — Git identity와 소스 기록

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

clone은 Git HEAD와 변경 patch를, bundle 전달본은 이에 더해 bundle SHA256을 보관한다.
실차 보정 변경을 다른 PC의 미확정 기본값으로 덮어쓰지 않는다.

<a id="dependencies"></a>
## 4. 실차 의존성과 LiDAR driver 준비

```bash
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
mkdir -p ~/mrider-deployment-records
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
이 문서는 장치별 `/dev/serial/by-id` 경로와 8단계 권한 설정을 사용한다.
기존 udev 규칙을 덮어쓰는 `setup_sensor_laptop.sh`는 실행하지 않는다. 필요한 패키지는 위 apt 목록으로 설치한다.

```bash
cd ~/mrider-team
bash tools/ros2/clone_sllidar_ros2.sh
git -C ros2_ws/src/sllidar_ros2 rev-parse HEAD
```

**통과:** HEAD가 pin과 일치한다. 기존 driver의 변경·origin·revision 문제로 helper가 멈추면 원인을 확인한다.
`sllidar_ros2`는 전달본에 포함되지 않은 외부 소스이므로 각 새 PC에서 준비한다.

<a id="install-agent"></a>
## 5. micro-ROS agent 설치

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

<a id="build-real"></a>
## 6. 실차 workspace 빌드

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
  src/mitt_navigation src/mitt_hardware src/mitt_sim src/mitt_bringup src/sllidar_ros2 src/mitt_bench \
  --ignore-src --rosdistro humble -r -y --skip-keys 'ros_gz_sim ros_gz_bridge'
colcon --log-base log-real build \
  --build-base build-real --install-base install-real --symlink-install \
  --packages-select mitt_msgs mitt_description mitt_control mitt_localization \
  mitt_navigation mitt_hardware mitt_sim mitt_bringup sllidar_ros2 mitt_bench \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=ON
source install-real/setup.bash
ros2 pkg prefix mitt_hardware
ros2 pkg prefix mitt_bringup
ros2 pkg prefix sllidar_ros2
ros2 pkg prefix mitt_bench
ros2 pkg prefix micro_ros_agent
# 인자 목록만 확인한다. 프로세스나 장치 연결은 시작하지 않는다.
ros2 launch mitt_bringup mapping.launch.py --show-args
cd ~/mrider-team
python3 scripts/check_vehicle_dims.py
dpkg-query -W > ~/mrider-deployment-records/apt-packages-final.tsv
```

**통과:** 선택한 10개 패키지의 build 성공, hardware/bringup/sllidar/bench prefix가 `install-real` 아래다.
`vehicle 1: 4 measured`와 Nav2 radius **2.21 m**를 확인한다.
2.21 m는 2.10 m × 1.05를 cm 단위로 올림한 계획 반경이며 새 실측 결과가 아니다.
`catkin_make` / `catkin build`는 ROS 1 용이므로 이 workspace에서 사용하지 않는다.

<a id="software-test"></a>
## 7. 차량 없는 기능 시험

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
  --ctest-args -R 'test_vehicle_geometry|test_launch_refusal|test_mapping_launch' \
  --event-handlers console_direct+
colcon test-result --test-result-base build-real/mitt_bringup --verbose
colcon --log-base log-real test --build-base build-real --install-base install-real \
  --packages-select mitt_bench --executor sequential \
  --event-handlers console_direct+ --pytest-args test/test_analysis.py
colcon test-result --test-result-base build-real/mitt_bench --verbose
cd ~/mrider-team
python3 -m pytest tools/ros2/test_clone_sllidar_ros2.py tools/ros2/test_setup_env.py -q \
  --junitxml="$MRIDER_HARDWARE_REPORT_DIR/host-helpers.xml"
```

**과거 기준:** 11/30 시험은 28 core + 27 ROS plugin + 1 공식 controller 연결 = **56 passed, 0 failures**였다.
12/08 격리 Humble 시험은 hardware 63 PASS, bringup 44 PASS·미측정 차량2/3/88 skip3·기존 real launch 종료 코드 xfail1, helper 7 PASS였다.
12/10 현재 호스트에서 환경 13개·clone 보호 7개·bench 분석 22개, 총 **42개 PASS**를 확인했다.
새 firmware 확인 조건과 통합 mapping launch를 포함한 Humble 기능 시험, 새 노트북의 10개 패키지 빌드는 **NOT RUN**이다.
추가한 `test_mapping_launch`는 인자 전달·실차 시간·단일 EKF 구성과 잘못된 차량/domain에서 하위 프로세스가 시작되지 않는지 검사한다.
[이번 범위와 원본 XML](build/evidence/firmware-sync-2026-12-10/run-01/summary.json)을 참고하고,
새 노트북에서는 실제 출력·XML·보고서로 시험 수와 실패·skip 이유를 다시 기록한다.
다른 의존 패키지의 test wrapper 수를 hardware 시험 수에 더하지 않는다.
센서 driver build가 성공해도 실제 USB 입력 검증은 8단계에서 별도로 수행한다.
실패하면 logs/버전/소스 hash를 비교하며, 시험 통과만으로 센서·firmware·실차가 검증됐다고 판단하지 않는다.

<a id="devices"></a>
## 8. 공통 환경·장치 경로·센서 단독 확인

아래는 한 번만 생성한다. 기존 파일이 있다면 먼저 내용을 보존/비교한다. `.bashrc`에 ROS 1과 여러 overlay를 무작정 추가하지 않는다.

```bash
mkdir -p ~/.config/mrider
if [ -f ~/.config/mrider/vehicle1.bash ]; then
  cp -a ~/.config/mrider/vehicle1.bash ~/.config/mrider/vehicle1.bash.backup-$(date +%Y%m%d-%H%M%S)
fi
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

**통과:** humble / 11 / 0 / rmw_fastrtps_cpp, 각각 올바른 workspace의 prefix.
`setup_env.sh`는 기본 `install`을 자동 source할 수 있으므로 **`install-real`을 마지막 overlay로** 읽는다.
차량 없는 domain 173 시험을 마친 터미널도 이 파일을 source한 뒤 domain 11을 확인한다.
최신 `setup_env.sh`는 실차에서 `ROS_LOCALHOST_ONLY=0`을 설정한다. 팀의 micro-ROS agent 연동에서
localhost 제한 때문에 MCU publisher를 발견하지 못한 문제를 반영한 값이다.
`devices.bash` 등 이전 환경 파일이 이를 다시 `1`로 덮어쓰지 않는지 확인한다. 실차와 연결된 모든 터미널의 값을 맞춘다.
환경 변경 전의 ROS CLI daemon이 남아 있으면 `ros2 daemon stop` 후 같은 환경에서 조회를 재실행한다.
차량 없는 자동 시험은 7단계처럼 source를 마친 뒤 domain 173·localhost 1을 명시한다.

**이후 새 터미널마다** 먼저 다음을 실행한다. 재로그인 후에도 동일하다.

```bash
source ~/.config/mrider/vehicle1.bash
printenv ROS_DISTRO ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION
```

`humble / 11 / 0 / rmw_fastrtps_cpp`를 확인한다. 실차 노드는 `use_sim_time:=false`이며 `/clock`을 기다리지 않는다.
Teensy firmware 자체도 domain 11로 빌드되어 있어야 한다. agent 환경 변수만 바꿔서는 다른 domain의 MCU가 이동하지 않는다.

| 터미널 | 역할 | 함께 실행하면 안 되는 것 |
|---|---|---|
| A | micro-ROS agent 단독 확인, 이후 유지 | 동일 USB 장치를 연 두 번째 agent |
| B | 공식 `real.launch.py` | 두 번째 controller manager/센서 driver, E팀 임시 `cmd_vel_to_dbw` |
| C | 상태·주기·TF 조회 | 실차 domain의 bag replay·모의 DBW publisher |
| D | EKF 또는 SLAM 또는 AMCL 단계 | 중복 EKF, SLAM과 AMCL 동시 실행 |
| E | RViz·조건 충족 후 Nav2 | 검증 전 goal·미확인 명령 자동 발행 |
| R | 9단계 bag 기록, 필요 시 짧은 영상 기록용 추가 탭 | 기존 회차 덮어쓰기 |

표의 터미널은 역할 구분이다. 오래 실행되는 `hz`, `tf2_echo`, `bag record`는 별도 탭에서 실행하고 Ctrl+C로 해당 명령만 끝낸다.
이 표는 단계별 검증을 위한 분리 실행 기준이다. 13단계의 통합 mapping launch에서는 agent·real bringup·EKF·SLAM·RViz를 한 터미널에서 기동하며, 조회·기록 탭만 필요에 따라 추가한다.

### USB 권한·포트·카메라 준비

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
if [ -f ~/.config/mrider/devices.bash ]; then
  cp -a ~/.config/mrider/devices.bash ~/.config/mrider/devices.bash.backup-$(date +%Y%m%d-%H%M%S)
fi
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
영상이 나온다는 사실과 CameraInfo 보정 완료는 다르다. 단독 보정은 10단계에 있다.

**다음:** 9단계에서 기록을 시작하고 10단계에서 실제 DBW·카메라 보정·LiDAR 장착을 확인한다.
이 단독 센서 launch를 유지하면 이후 real bringup에 `lidar:=false camera:=false`를 주고,
종료했다면 real bringup이 두 driver를 시작하게 한다. 같은 장치에 두 driver를 실행하지 않는다.

현재 공식 Nav2 costmap은 `/scan`을 사용한다. 카메라를 설치했다고 영상 분할·카메라 장애물 회피가 자동 활성화되지 않는다.

<a id="start-recording"></a>
## 9. 회차 식별과 기록 시작

**전용 기록 터미널 R**에서 실행하고, 이 bag을 유지한 채 다른 터미널에서 10단계부터 진행한다.
처음에는 일부 Topic이 없어도 publisher가 나타나면 기록을 시작한다. 기록 자체는 구동 명령을 발행하지 않는다.
새 회차는 새 폴더를 사용한다. 변경된 보정·parameter는 적용 시각과 함께 다시 보존한다.

각 회차에는 `git rev-parse HEAD`와 `git status --short` 결과, 사용한 전달본의 SHA256,
실제 flash firmware의 commit·환경·flags·바이너리 해시·flash 기록, 보정·controller·vehicle 설정 사본과 해시를 함께 보관한다.
설정 파일뿐 아니라 `ros2 param dump /ackermann_steering_controller`로 실제 적용값도 남긴다.
아래 회차 폴더에 식별 정보와 bag을 함께 보관한다. 시작 배터리 전압·조작자·독립 정지 담당자·장소·하중도 기록한다.

먼저 출력 경로가 새 회차인지 확인하고 bag을 기록한다. 아래는 관측·명령·TF를 함께 보존하는 예다.
30분 통신 시험의 bag에는 raw 영상을 계속 넣지 않는다. 아래는 센서·제어·TF 기록이며,
카메라 raw 영상은 10단계의 짧은 별도 bag에 기록한다. 시작 전 `df -h "$HOME"`으로 디스크 여유를 확인한다.

```bash
source ~/.config/mrider/vehicle1.bash
mkdir -p ~/mrider-records
export MRIDER_SESSION_DIR
MRIDER_SESSION_DIR=$(mktemp -d "$HOME/mrider-records/vehicle1-$(date +%Y%m%d-%H%M%S)-XXXXXX")
printf '%s\n' "$MRIDER_SESSION_DIR" > ~/.config/mrider/current-session.path
git -C ~/mrider-team rev-parse HEAD > "$MRIDER_SESSION_DIR/source-head.txt"
git -C ~/mrider-team status --short > "$MRIDER_SESSION_DIR/source-status.txt"
git -C ~/mrider-team diff HEAD --binary > "$MRIDER_SESSION_DIR/source-changes.patch"
# bundle로 설치했다면 전달본의 SHA256도 보존한다.
if [ -f ~/Downloads/mrider-native-mapping-2026-12-10.bundle.sha256 ]; then
  cp ~/Downloads/mrider-native-mapping-2026-12-10.bundle.sha256 "$MRIDER_SESSION_DIR/"
fi
cp ~/mrider-team/ros2_ws/src/mitt_hardware/config/vehicles.yaml "$MRIDER_SESSION_DIR/"
cp ~/mrider-team/ros2_ws/src/mitt_description/config/vehicles/vehicle1.yaml "$MRIDER_SESSION_DIR/"
cp ~/mrider-team/ros2_ws/src/mitt_control/config/mitt_controllers.yaml "$MRIDER_SESSION_DIR/"
sha256sum "$MRIDER_SESSION_DIR/"*.yaml > "$MRIDER_SESSION_DIR/config-sha256.txt"
read -r -p '실제 flash firmware commit / 환경·flags / 바이너리 SHA256 (미확인이면 미확인): ' firmware_id
read -r -p '조작자 / 독립 정지 담당 / 장소 / 하중: ' run_context
read -r -p '시작 배터리 전압(V)과 측정 위치: ' battery_reading
printf 'vehicle=1\nfirmware=%s\ncontext=%s\nbattery=%s\n' \
  "$firmware_id" "$run_context" "$battery_reading" > "$MRIDER_SESSION_DIR/session.txt"
record_dir="$MRIDER_SESSION_DIR/bag"
ros2 bag record -o "$record_dir" \
  /scan /camera/camera_info /imu/data \
  /mitt/dbw/command /mitt/dbw/status /mitt/dbw/event /joint_states \
  /ackermann_steering_controller/odometry /odometry/filtered \
  /tf /tf_static /map /amcl_pose /joy /cmd_vel /cmd_vel_joy \
  /ackermann_steering_controller/reference_unstamped
```

해당 단계에서 없는 Topic은 기록되지 않는다. 필수 Topic 누락은 N/A로 숨기지 말고 단계별로 판정한다.
전달본 SHA256은 해당 파일의 식별값이다. 이후 Git으로 갱신했다면 현재 HEAD·diff 기록을 기준으로 하며 이전 전달본과 같은 소스라고 가정하지 않는다.
소스에 새로 추가한 Git 미추적 파일이 있으면 patch에 들어 있지 않으므로 해당 파일도 회차에 별도로 보존한다.
bag 종료 후 같은 터미널에서 `ros2 bag info "$record_dir"`로 타입·메시지 수·기간을 확인하고, `/tf_static`·CameraInfo·실측 status가 실제로 포함됐는지 본다.
sensor BEST_EFFORT와 static TF TRANSIENT_LOCAL 등 발행 QoS를 `ros2 topic info --verbose`로 확인하고 수신 누락을 점검한다.
정지 지연·최대 status 공백·명령과 실측 각도 오차는 같은 시간축으로 분석한다.


<a id="bench-inputs"></a>
## 10. 실제 Teensy 통신·카메라 보정·LiDAR 장착 확인

먼저 실제 배선·전원·정지 장치를 담당자와 확인한다. 이 단계는 구동 출력을 차단한 bench 상태이며,
E-stop이 logic 전원까지 끄는 구성인지도 확인한다. 노트북에서 물리 권한을 임의로 변경하지 않는다.
장치 경로·권한은 8단계에서 확인한 값을 사용한다.

터미널 A에서 **agent 하나만** 시작한다. 이미 실행 중이면 다시 시작하지 않는다.

```bash
source ~/.config/mrider/vehicle1.bash
MRIDER_SESSION_DIR=$(cat ~/.config/mrider/current-session.path)
ros2 run micro_ros_agent micro_ros_agent serial --dev "$DBW_PORT" -b 115200 2>&1 \
  | tee "$MRIDER_SESSION_DIR/agent.log"
```

agent의 세션 생성·단절·재연결 로그도 회차 폴더에 보관한다. 적어도 30분간 status bag과 함께 관측하고
세션 단절이 한 번이라도 있으면 원인을 해결한 뒤 다시 측정한다. 평균 Hz만으로 연속 통신 통과를 판정하지 않는다.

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
자동 권한 전환용 publisher를 임의로 추가하지 않는다. **flash 미확인 상태에서 stale을 없애려고 중립 명령을 보내지 않는다.**
주행용 firmware가 확인된 뒤에만 11단계에서 plugin activation의 중립 handshake와 권한 전환을 검사한다.
Humble의 `ros2 topic hz`는 여기서 QoS 선택 옵션을 받지 않는다. 표시값은 CLI의 수신률이므로
`topic info --verbose`와 기록된 메시지를 함께 확인해 발행 주기·수신 손실을 구별한다.

팀 main에 추가된 `mitt_bench` 중 **`dbw_link_monitor`는 상태를 구독만 한다.** agent 세션이 안정된 뒤
별도 터미널에서 다음과 같이 30분 기록을 만들 수 있다. 실제 이 시험은 현장에서 수행해야 한다.

```bash
source ~/.config/mrider/vehicle1.bash
MRIDER_SESSION_DIR=$(cat ~/.config/mrider/current-session.path)
ros2 run mitt_bench dbw_link_monitor --ros-args \
  -p duration_s:=1800.0 -p out_dir:="$MRIDER_SESSION_DIR"
```

출력 YAML의 완료 여부·status/IMU 수신률·단절·loop rate와 agent 로그·bag을 함께 검사한다.
도구의 250 ms gap 판정과 plugin의 200 ms status timeout은 다르므로 도구 PASS만으로 plugin 지연 조건을 대신하지 않는다.

| 도구 | 동작과 사용 범위 |
|---|---|
| `dbw_link_monitor` | status·IMU·event 관측, command 발행 없음. 현재 단계에 사용 가능 |
| `dbw_joy_check` | 기존 command를 관측하지만 별도 teleop/변환기 실행이 필요하다. 이름만 보고 미확인 차량에 전체 시험을 시작하지 않는다 |
| `dbw_sensor_check` | 영점·scale·EEPROM 저장 서비스를 호출한다. 단순 조회가 아니며 E/C의 구동 차단·보정 절차에서만 사용 |
| `dbw_steer_test`, `dbw_stale_test` | `/mitt/dbw/command` 직접 발행. E팀의 격리된 벤치 시험용이며 `MittSystem`·`cmd_vel_to_dbw`와 동시 실행 금지 |

직접 발행 도구에는 중복 command publisher 차단이 없다. 특히 steer 시험의 요청 범위는 차량 1 plugin의
약 14.24° 중심 등가각 한계와 다르며, stale 시험 중 다른 publisher가 있으면 입력 중단을 검증할 수 없다.
현재 flash 미확인 상태에서는 이 명령 발행·보정 도구를 실행하지 않는다.

8단계의 **`sllidar_ros2`/`sensors.launch.py` 단독 검사**와 아래 카메라 검사를 통과한 뒤 통합한다.
현재 팀 main에서 받은 sensors launch는 초기 A2의 legacy scan 경로를 지원하는 `sllidar_ros2`를 사용한다.
`~/.config/mrider/vehicle1.bash`와 마지막 `install-real` overlay를 사용하며, 기본 `install/`을 source하는
`scripts/sensors.sh`를 이 네이티브 실차 절차에 섞지 않는다. 설치·고정 버전은 4단계에 있다.
센서 driver를 앞 단계에서 따로 실행했다면 해당 프로세스를 정리한 뒤 bringup에서 시작하거나,
그 driver를 유지할 경우 아래 `lidar:=false`/`camera:=false`로 중복 실행을 막는다.
센서 모델·baud·영상 형식·보정 파일은 실제 장치에 맞게 확인한다. 현재 launch의 LiDAR는 115200 baud,
빈 `scan_mode`(장치 기본 모드), `laser_link`이고 카메라는 MJPEG→RGB, 1280×720·30 fps, `camera_optical_link` 설정이다.
12/07 팀 센서 PR에는 A2·카메라 수신 결과가 있지만, 새 노트북에 연결한 개별 장치·장착·보정은 별도로 검증한다.

### 카메라 영상·CameraInfo 단독 검사와 내부 보정

구동 차단 상태에서 8단계의 `sensors.launch.py`를 실행한 터미널에서 Ctrl+C로 전체 launch를 종료하고,
다른 영상 앱도 종료한다. 이때 LiDAR도 종료되며 아래 보정 완료 후 센서 launch를 다시 시작한다. 8단계의 `v4l2-ctl` 결과로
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

영상이 수신되는 동안 **추가 기록 터미널**에서 짧은 표적·방향·시각 확인 회차를 남긴다. 필요한 장면을 기록한 뒤 Ctrl+C로 종료한다.

```bash
source ~/.config/mrider/vehicle1.bash
MRIDER_SESSION_DIR=$(cat ~/.config/mrider/current-session.path)
camera_record_parent=$(mktemp -d "$MRIDER_SESSION_DIR/camera-XXXXXX")
ros2 bag record -o "$camera_record_parent/bag" /camera/image_raw /camera/camera_info
```

종료 후 같은 터미널에서 `ros2 bag info "$camera_record_parent/bag"`로 두 Topic과 실제 메시지 수를 확인한다.
영상과 pose의 동기 평가가 필요하면 같은 구간의 9단계 bag을 stamp로 대조한다.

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
유효한 YAML을 확인한 다음 8단계의 장치 변수 저장 단계에서 `CAMERA_INFO_URL`에
`file:///절대경로/camera_front.yaml`을 입력한다. 카메라를 종료하고 위 driver에 `-p camera_info_url:="$CAMERA_INFO_URL"`을
추가해 다시 실행한 뒤 실제 CameraInfo의 0이 아닌 K·해상도·frame을 재확인한다.
단독 driver를 종료한 후에만 공식 bringup의 `camera:=true`로 인계한다. 실제 장치 시험은 아직 NOT RUN이다.

카메라 단독 driver·보정 GUI·영상 뷰어를 종료한 뒤, 갱신한 보정 URL로 센서 launch 하나를 다시 시작한다.
이 단계에서는 실제 차량 controller를 시작하지 않는다.

```bash
source ~/.config/mrider/vehicle1.bash
ros2 launch mitt_bringup sensors.launch.py \
  lidar_port:="$LIDAR_PORT" camera_device:="$CAMERA_DEVICE" \
  camera_info_url:="$CAMERA_INFO_URL"
```

### 본네트 LiDAR 실측과 반영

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

#### 본네트 장착 검증

1. **구동 차단·센서 단독:** Fixed Frame=`laser_link`에서 전방·좌우·후방의 표적을 이동시키며 차체, 운전자, 카메라 bracket·배선에 가려지는 각도와 거리를 기록한다. 360° 회전 센서라도 차량 주변 전체가 관측된다는 뜻은 아니다.
2. **scan 높이·기울기:** 지면·본네트 자체가 장애물로 들어오는지, 실제 장애물이 scan plane을 통과하는지 확인한다. 평평한 수직 벽 표적을 여러 방향에 놓고 거리·좌우 방향을 검증한다.
3. **실측 pose 반영 후:** 11단계의 robot_state_publisher가 실행되면 `ros2 run tf2_ros tf2_echo base_link laser_link`의 xyz/rpy와 원자료를 비교하고, RViz의 차체와 벽 표적이 실제 배치와 맞는지 본다. TF는 하나의 경로로 발행돼야 한다. 지금의 센서 단독 launch에는 TF 발행자가 없으므로 이 검사는 11단계에서 완료한다.
4. **기록:** `/scan`, `/tf`, `/tf_static`을 bag에 남긴다. 정지 검사 후 검증된 수동 주행에서 지도 벽의 중첩과 회전 중 정합도 확인한다.

새 위치의 TF가 실측과 일치하기 전에는 SLAM/AMCL/Nav2 실차 시험의 선행 조건이 충족되지 않는다.
센서 단독 수신 검사와 DBW 통신 검사는 분리해 진행할 수 있다.
**후방 관측을 확인하기 전 자율 후진을 허용하지 않는다.** scan 누락·차체 가림을 빈 공간으로 간주하지 않는다.
현재 공식 costmap은 scan만 사용하므로 전방 카메라가 이 사각지대를 자동 보완한다고 판단하지 않는다.

<a id="hardware-bringup"></a>
## 11. 차량 보정 확정과 ros2_control 연결

**선행 조건:** E팀이 실제 flash한 이미지·build flag·flash 기록과 물리 정지 시험을 확인해야 한다.
저장소의 기본 `pio run -e vehicle1`은 벤치 설정이므로 그대로 빌드해 주행용이라고 승인하지 않는다.
차량 2/3 환경으로 대신 flash하는 방법도 사용하지 않는다. 차량 1의 검증된 구성을 E팀과 확정한다.
`MITT_ENC_SINGLE_B`는 직전 구동 명령으로 count 부호를 추정하므로 손으로 밀기·관성·역구름의 실제 방향을 검증할 수 없다.
이 상태에서 rollout 보정이나 SLAM odometry를 통과로 처리하지 않는다.

다음 항목이 준비되기 전에는 아래 bringup의 hardware 활성화 성공을 기대하지 않는다.

- `steering_reference`의 `center/left/right` 기준과 command/status의 단위·부호를 firmware 담당자와 일치시킨다.
- 실측 직선 거리와 tick 증가량으로 `meters_per_tick`을 구하고 반복 측정 기록을 남긴다.
- [공식 bench 절차](build/06-bench-test.md)의 E-stop·RC override·firmware timeout·조향 한계를 확인한다.
- 근거가 준비된 뒤에만 `mitt_hardware/config/vehicles.yaml`의 해당 차량 보정을 확정하고 다시 build/source한다.
  테스트의 가상 0.001 m/tick을 실차 보정값으로 복사하지 않는다.

hardware 활성화의 속도 0·조향 0 요청도 바퀴를 중앙으로 돌릴 수 있다. 활성화부터 물리 준비가 된 bench에서 진행한다.

### 실제 차량 보정을 확정하는 방법

| 항목 | 측정·합의 방법 | 적용 위치 |
|---|---|---|
| `firmware_drive_verified` | 실제 flash 이미지가 주행용임을 확인한다. RC/E-stop 우회·단일 채널 방향 추정·미검증 영점/scale 등 벤치 설정이 없어야 하며 정지·권한 시험 근거가 있어야 한다 | `mitt_hardware/config/vehicles.yaml`의 차량 `1`; 확인 전 false |
| `firmware_build_sha256` | 위 확인 대상 바이너리에 `sha256sum`을 실행하고 실제 flash 기록과 대조한다. Git commit과 별도로 보관한다 | 같은 차량 항목에 따옴표로 감싼 64자리 16진수; 확인 전 `unconfirmed` |
| 조향 영점·부호·scale | E/C가 load-side 센서 전체 가동 범위의 wrap 부재를 확인하고 직진 영점, 좌·우 실제 바퀴각과 중간점을 측정한다. 명령 대비 실제 각도·중앙 복귀·전원 복구를 검증한다 | firmware 보정; 실제 `rad`·좌회전 양수 |
| `steering_reference` | command와 status가 모두 가상 중심 등가각인지, 실제 왼쪽/오른쪽 앞바퀴각인지 확인한다. 센서 장착 위치만으로 `center`라 가정하지 않는다 | `mitt_hardware/config/vehicles.yaml`의 차량 `1` |
| `meters_per_tick` | E/C가 구동 차단 상태에서 실측 직선 rollout 거리와 전후 tick 차이를 반복 측정하여 `거리 / tick 증가량`을 구한다. 전진 count 감소는 배선을 바로잡고 재측정한다 | host `meters_per_tick`과 firmware `drive_m_per_tick`에 같은 양의 scale |
| `calibration_verified` | 위 실측·양쪽 보정 일치·독립 bench 정지 검증 기록이 갖춰졌을 때만 true | 동일 차량 `1` 항목 |

firmware 승인과 SHA-256은 **운영자의 확인 기록**이며 플러그인이 MCU의 이미지를 자동 대조하는 기능이 아니다.
이 두 값이 없거나 형식이 잘못되면 `on_init`에서 거부하여 command publisher를 만들지 않는다.
추후 다른 firmware로 flash했다면 승인값을 false로 되돌리고 다시 확인한다. 시험 fixture의 합성 해시는 실차에 복사하지 않는다.

52 PPR·4배 quadrature나 시험용 0.001 m/tick을 임의로 가정하지 않는다. command/status의 조향 기준이 다르면
설정값 하나로 해결되지 않으므로 먼저 E팀과 계약을 맞춘다. firmware zeroing 명령·서비스는 실제 flash 버전에서
E팀이 확인한 인터페이스를 사용한다. 이 문서는 확인되지 않은 서비스 호출이나 firmware 자동 flash를 제공하지 않는다.

차량 1의 축거 0.533 m·윤거 0.435 m·바퀴 반경 0.101 m·회전반경 2.10 m는
`mitt_description/config/vehicles/vehicle1.yaml`의 측정값이다. DBW 조향 이후 회전반경을 다시 확인한다.
현재 plugin 중심 등가각 한계는 약 0.248561 rad이며 ±0.3927 rad라는 firmware 인터페이스 상한과 다르다.

**설정 수정 후:** 6단계 빌드를 다시 수행하고 각 터미널에서 공통 환경을 다시 source한다.
7단계 기능 시험도 변경된 설정·코드 범위에 맞게 재실행한다. 오류를 없애려고 보정 근거 없이 제한을 올리지 않는다.

10단계의 센서 단독 launch를 실행한 터미널에서 Ctrl+C로 종료한 뒤 터미널 B에서 실행한다.
센서는 아래 real launch가 다시 시작한다. 터미널 A의 agent는 유지하므로 `agent:=false`다.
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

여기서 10단계의 **본네트 TF 대조**를 완료한다. 센서 단독 RViz의 Fixed Frame `laser_link`를 `base_link`로
바꾸고 RobotModel·TF·LaserScan으로 실측 장착과 벽 표적을 비교한다. 본네트 pose가 아직 반영되지 않았다면
센서 장착 검증은 미완료로 남기고 SLAM/AMCL/Nav2로 진행하지 않는다.

Humble 2.54.2에서는 hardware 오류 후에도 controller 이름 옆에 `active`가 남을 수 있다.
**controller 목록만 보지 말고 hardware 상태·interface 사용 가능 여부·최종 명령·실측 상태를 함께 확인한다.**

### 공식 sim/real 구성 대조

S는 [공식 twin 실행 절차](run-the-twin.md)에 따라 Gazebo가 준비된 별도 환경에서 비교한다.
실차와 같은 ROS graph에서 동시 실행하지 않는다. 같은 PC라면 차량·agent·real bringup을 종료하고 장치를 분리한 뒤 전환한다.
실차용 `install-real`만으로 Gazebo까지 준비됐다고 가정하지 않는다.

| 대조 항목 | 공식 twin | 실제 차량 |
|---|---|---|
| 실행 경로 | `mitt_bringup/sim.launch.py vehicle:=1` | `mitt_bringup/real.launch.py vehicle:=1` |
| hardware plugin | `gz_ros2_control/GazeboSimSystem` | `mitt_hardware/MittSystem` |
| 공통 제어·차체 | `mitt_controllers.yaml`, Ackermann controller·joint-state broadcaster, vehicle 1 geometry | 같은 설정과 geometry |
| joint/interface | 관절 6개, command 4개/state 10개 | 같은 이름·개수·종류. 측정값과 운동학 추정값의 구분은 [hardware 설명서](../ros2_ws/src/mitt_hardware/README.md) 참조 |
| F710·시간 | 합의한 mapping/scale, `use_sim_time:=true`, Gazebo 측정 | 같은 mapping/scale, `use_sim_time:=false`, 실제 Teensy 측정 |

두 환경에서 위의 hardware/interface/controller 조회 결과와 launch 로그·설정 해시를 저장한다.
`ros2 param dump /ackermann_steering_controller`로 실제 적용 parameter도 보관한다.
[공식 plugin 선택](../ros2_ws/src/mitt_description/urdf/mitt_ros2_control.xacro)과
[controller 설정](../ros2_ws/src/mitt_control/config/mitt_controllers.yaml)을 대조하여 공통 제어 구성을 확인한다.
두 launch 파일 자체가 같다는 뜻은 아니다. twin·합성 DBW 시험·실차 시험의 결과는 각각 구분하며,
twin을 실행하지 못했다면 환경 미준비 이유와 NOT RUN을 남긴다.

<a id="manual-drive"></a>
## 12. 제한된 bench 명령·F710·지상 수동 주행

**Merge 3는 F710 gamepad가 공식 controller와 `MittSystem`을 거치는 검증을 요구한다.**
아래 짧은 CLI 요청은 단위·부호 확인용이고 F710 시연을 대체하지 않는다. 순정 리모컨이나 RC만으로도 대체할 수 없다.
기준은 [Week 13](course/weeks/w13.md)과 [공식 F710 검사](build/07-manual-drive.md#f710-setup-checklist)다.

아래 소프트웨어 명령은 **보정과 독립 정지 장치가 검증되고 구동륜을 안전하게 띄운 bench에서 담당자가 허용했을 때만** 사용한다.
주행 공간이나 사람을 향해 시험하지 않는다. Nav2와 joystick publisher는 종료해 입력이 섞이지 않게 한다.
검증된 주행용 firmware의 AUTONOMOUS 권한은 공식 수동 절차로 부여한다.
벤치 우회 firmware는 명령 수신으로 AUTO 전환을 합성할 수 있으므로 이 절의 대상이 아니다.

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


### 지상 수동 주행 — Stage 5와 Merge 4 첫 단계

bench의 정지·권한·조향·logic 전원 검증을 통과한 뒤, 평평하고 통제된 구역에서 진행한다.
RC 동행 운영자·E-stop 전담자·노트북 담당자 세 사람이 준비하고 각 움직임 전 **명령 예고 → 준비 → 주변 확인 → 실행**을 말로 확인한다.
승인된 운용 범위가 미확정이면 아래 주행을 시작하지 않는다.

1. **RC부터:** STOCK에서 순정 전진 방향을 확인하고, DBW의 최소 움직임 속도에서 같은 전진 방향인지 확인한다.
   반대면 E/C가 배선을 진단·수정한다. firmware 부호 반전으로 숨기지 않는다. 직진·완만한 좌우 회전과 logic 전압을 기록한다.
2. **실제 E-stop:** 보행 속도 이하에서 직진·좌회전 중·우회전 중 각각 최소 한 회(총 3회) 정지 장치를 시험한다.
   구동 차단·STOCK 복귀·조향 freewheel 동작을 확인하고 실제 속도·정지거리·정지 후 거동을 측정한다.
3. **F710 경로:** 앞서 검증한 제한된 profile로 직진·좌우 회전·LB 해제 정지를 수행한다.
   F710 요청 중 RC가 양 축을 회수하는지 확인하고 실제 응답·정지 영상을 남긴다. RC만으로 이 항목을 대체하지 않는다.
4. **복구:** 완전 정지·입력 중립·원인 확인 후 운영자가 재허가한다. 이전 입력·goal에 의해 자동 출발하지 않는지 확인한다.

**즉시 중단:** 명령하지 않은 조향/가속·지속 진동, 중립 후 감속하지 않음, RC 인계 불능, 연기/이상음,
경로에서 반 차량 폭 이상 벗어남, 시야 상실, stall, 누구든 정지를 요청한 경우다.
E-stop 후 원인을 확인하고 bench 재검증을 거친다. 같은 주행을 그대로 반복하지 않는다.
정지거리보다 충분히 큰 여유 공간을 확보한다. **지상 F710과 주행 중 E-stop 증거가 없으면 자율주행 단계로 넘어가지 않는다.**

<a id="mapping"></a>
## 13. EKF 검증·실제 복도 SLAM·지도 저장

먼저 수동 지상 시험의 거리·조향·정지 검증을 통과한다. encoder·IMU가 없거나 불확실한 상태를
Ground Truth pose, 가짜 odometry 또는 중복 static TF로 대체하지 않는다.
차량 1의 본네트 LiDAR 실측 pose가 `base_link → laser_link`에 적용되고, 차체 가림·벽 표적 검사를 통과했는지도 확인한다.
기존 마스트 추정 TF로 실차 지도를 작성한 결과를 새 장착 위치의 합격 증거로 사용하지 않는다.

현재 EKF 입력은 `/ackermann_steering_controller/odometry`와 `/imu/data`다.
TF 발행자는 `odom→base_link`: EKF, `map→odom`: SLAM 또는 AMCL 중 하나,
`base_link→센서/바퀴`: robot_state_publisher다. 플러그인은 별도 pose나 TF를 발행하지 않는다.

### 기본 실행 — 통합 launch 하나

`mitt_hardware`는 DBW 통신·측정 변환을 맡고, **프로세스를 함께 시작하는 역할은 `mapping.launch.py`**가 맡는다.
이 launch는 기존 `real.launch.py` → agent·센서·robot_state_publisher·controller/mux와
기존 `slam.launch.py` → EKF·SLAM을 포함하며 RViz도 함께 연다. 실차 시간(`use_sim_time=false`)을 사용한다.
SLAM 알고리즘이나 기존 공통 launch 인자를 새로 정의하지 않는다.

**선행 설치·flash/보정·TF·물리 정지 검증을 마친 뒤 실행한다.** 현재 미확인 firmware 설정은 그대로 거부된다.
앞 단계에서 개별 `real.launch.py`, agent, 센서, EKF, SLAM, RViz가 실행 중이면
차량 정지·물리 권한 해제를 확인하고 해당 회차의 개별 실행을 Ctrl+C로 정상 종료한 뒤 통합 방식으로 전환한다.
두 방식을 겹쳐 실행하지 않는다. 전체 ROS 프로세스를 일괄 종료하는 명령은 사용하지 않는다.

새 노트북에서 다음 한 터미널만으로 기동한다.

```bash
source ~/.config/mrider/vehicle1.bash
ros2 launch mitt_bringup mapping.launch.py vehicle:=1 \
  dbw_port:="$DBW_PORT" lidar_port:="$LIDAR_PORT" \
  camera_device:="$CAMERA_DEVICE" camera_info_url:="$CAMERA_INFO_URL"
```

장치 경로가 기본 `/dev/mitt_dbw`, `/dev/mitt_lidar`, `/dev/mitt_camera`와 같고 카메라 보정 파일을 별도로 주지 않는 경우에는
`ros2 launch mitt_bringup mapping.launch.py vehicle:=1`로 줄일 수 있다. 카메라 보정 검증은 생략되지 않는다.
외부 agent를 의도적으로 유지할 때만 `agent:=false`, 화면이 없는 연결에서는 `rviz:=false`를 추가한다.
통합 launch가 EKF를 소유하므로 EKF·SLAM을 추가 터미널에서 또 실행하지 않는다.

기동된 RViz는 Fixed Frame=`map`과 Map·LaserScan·TF·RobotModel을 미리 설정한다.
지도가 생기기 전 `map` TF 대기는 입력을 진단할 상황이며, RViz나 전체 launch를 반복 재시작할 이유는 아니다.
**통합 기동과 차량 조작은 구분한다.** 수동 지도 작성의 F710/RC 운용은 12단계의 검증된 절차를 따르며,
이 launch는 teleop·Nav2 목표나 주행 명령을 추가하지 않는다. 기존 real bringup의 중립 handshake는 물리 조향을 움직일 수 있다.

### 연결 확인·지도 품질 검증

추가 터미널은 노드 기동이 아니라 **관측·기록**에 사용한다. 같은 차량 환경을 source하고 각 조회를 마치면 Ctrl+C로 종료한다.

```bash
source ~/.config/mrider/vehicle1.bash
ros2 node list
ros2 topic echo /scan --once --field header --qos-reliability best_effort
ros2 topic echo /imu/data --once --field header --qos-reliability best_effort
ros2 topic echo /ackermann_steering_controller/odometry --once
ros2 topic echo /odometry/filtered --once
ros2 topic echo /map --once --field info
ros2 run tf2_ros tf2_echo odom base_link
# 위 조회 종료 후 다음 변환 확인
ros2 run tf2_ros tf2_echo map base_link
```

**연결 통과:** EKF와 SLAM은 각각 하나이며 scan·IMU·실측 wheel odometry가 계속 수신된다.
센서 frame/stamp와 TF가 일치하고 `/map`이 생성되어야 한다. 단순히 node 이름이 보이는 것으로 통과하지 않는다.
정지 시 추정 속도가 실제 정지와 맞고, 실측 직선 거리·좌우 방향과 odometry/TF 변화가 일치하는지 확인한다.
20 m 직선 이동에서 거리 drift ≤2%, 총 20 m 폐쇄 8자 경로 복귀에서 방향 오차 ≤5°를 목표로 독립 측정한다.
허용 거리 오차는 사전에 기록한다.

실제 건물을 천천히 수동 주행하며 **총 30 m 이상** 이동하고 처음 위치로 돌아오는 loop를 포함한다.
현재 공식 SLAM의 `max_laser_range`는 12 m 설정이다. 실센서의 신뢰 거리·반사·실내 조건을 측정하고 적용 범위를 기록한다.

### 문제를 분리할 때만 — 개별 launch

아래는 통합 실행과 **택일하는 진단 경로**다. 통합 launch를 종료하고,
11단계의 agent·센서·controller가 포함된 real bringup을 먼저 준비한다. 지도 없이 EKF만 먼저 검사한다.

```bash
ros2 launch mitt_localization ekf.launch.py use_sim_time:=false
```

EKF를 계속 유지한다면 SLAM은 EKF를 중복 생성하지 않도록 실행한다.

```bash
ros2 launch mitt_navigation slam.launch.py use_sim_time:=false ekf:=false
```

EKF를 따로 실행하지 않았거나 종료했다면 `ekf:=false`를 생략한다. 개별 RViz가 필요하면
`rviz2 --ros-args -p use_sim_time:=false`로 열고 Fixed Frame=`map`, Map=`/map`, LaserScan=`/scan`을 설정한다.

**통과:** 벽이 겹쳐 두 겹으로 생기지 않고, scan이 벽과 정렬되며, loop 복귀 오차와 위치 drift를 독립 측정으로 기록한다. 같은 벽의 정합 오차 **10 cm 이하**를 목표로 측정 위치·방법을 남긴다.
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

<a id="navigation"></a>
## 14. 저장 지도 AMCL과 조건부 Nav2 주행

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

<a id="results"></a>
## 15. 결과 판정·기록 종료·복구

움직임을 멈추고 goal 취소·실제 정지를 확인한 뒤, 노드가 살아 있는 상태에서 적용 설정을 저장한다.

```bash
source ~/.config/mrider/vehicle1.bash
export MRIDER_SESSION_DIR
MRIDER_SESSION_DIR=$(cat ~/.config/mrider/current-session.path)
ros2 control list_hardware_components > "$MRIDER_SESSION_DIR/hardware.txt"
ros2 control list_hardware_interfaces > "$MRIDER_SESSION_DIR/interfaces.txt"
ros2 control list_controllers > "$MRIDER_SESSION_DIR/controllers.txt"
ros2 param dump /ackermann_steering_controller > "$MRIDER_SESSION_DIR/controller-parameters.yaml"
```

controller를 시작하지 못한 회차라면 위 조회 실패도 이유와 함께 기록한다. 9단계 이후 변경한 설정은 최종 사본·해시·적용 시각도 저장한다.
기록 터미널 R에서 Ctrl+C로 bag을 종료하고 다음을 확인한다.

```bash
MRIDER_SESSION_DIR=$(cat ~/.config/mrider/current-session.path)
ros2 bag info "$MRIDER_SESSION_DIR/bag"
```

**Merge 4 판정 표:** 아래는 목표이며 이번 문서 작성에서 실차 측정한 결과가 아니다.

| 항목 | 측정 방법 | 목표 |
|---|---|---|
| 빌드·기능 시험 | 새 노트북의 build/test 출력과 XML | 실패 0, skip/xfail 이유 명시 |
| DBW 연속 통신 | agent 로그와 bag의 status stamp·공백, 세션 재연결 기록 | status ≥50 Hz, ≥30분 USB 세션 단절 0회 |
| F710 지연 | 입력 시점과 **실제 바퀴 움직임**을 같은 시간축의 영상/독립 계측으로 반복 측정하고 횟수·p95 산출법 기록 | p95 ≤100 ms |
| twin/실차 | 같은 차량·명령 조건의 조향 범위·rate limit·축거·명령 지연 대조 | 차이 ≤10% |
| odometry | 줄자로 확인한 20 m 직선과 총 20 m 폐쇄 8자 경로, 시작/끝 방향 독립 측정 | 직선 drift ≤2%, 복귀 방향 오차 ≤5° |
| SLAM | ≥30 m loop 복귀 후 동일 벽 위치 비교, 저장 지도 재로딩 | 벽 정합 ≤10 cm, 지도 수정 없이 Nav2에 로드 |
| 실제 주행 | F710 지상 주행·주행 중 E-stop → 지도 → Nav2 goal 순서의 bag·영상 | 아래 단계의 증거를 포함하여 달성한 최상위 단계 표시 |

CLI 수신 Hz만으로 MCU 발행률을 확정하지 않으며, ROS 명령 수신 시각으로 실제 바퀴 반응 시각을 대체하지 않는다.
PASS/FAIL/NOT RUN, 실제 값, 측정 조건, 파일 위치, 실패 원인·다음 담당을 기존 실험 기록에 추가한다.
새 체크리스트 MD는 만들지 않는다. 현재 회차 폴더에 측정표(CSV)·사진·영상·지도 YAML/이미지를 보관하고,
대용량 bag은 Git 저장소 밖에 유지한다. 재부팅/새 터미널에서 같은 설정을 읽고 다른 팀원이 설명서만으로 재현하는지 확인한다.
재현도 필요한 보정·물리 정지 조건을 다시 확인한 뒤 수행한다.

기록한 bag에는 실제 `/mitt/dbw/command`가 들어 있으므로 **실차 domain 11에서 replay하지 않는다.**
재생은 차량·agent·hardware plugin이 없는 별도 domain에서 관측 Topic만 선택하고 `--clock` 및 시각화의
`use_sim_time:=true`를 맞춘다. 기록된 `/tf`와 새 EKF/SLAM이 같은 변환을 중복 발행하지 않게 분리한다.

정상 종료는 목표 취소·실제 정지 확인 → 물리 권한 해제 → teleop/Nav2/SLAM 또는 AMCL 종료 → bringup 종료 → agent 종료 순서다.
통합 mapping launch를 사용했다면 실제 정지·물리 권한 해제와 별도 조작 노드 종료를 먼저 확인하고,
통합 launch 터미널에서 Ctrl+C를 눌러 그 launch가 시작한 하위 프로세스를 함께 종료한다. 외부 agent를 유지했다면 마지막에 별도로 종료한다.
launch 종료가 실제 정지를 보장한다고 가정하지 않는다. 기록 담당자는 마지막 정지 상태와 종료 시각을 남긴다.

USB/status 오류 시에는 MCU의 자체 정지, plugin의 중립 요청·fault latch와 hardware ERROR를 각각 확인한다.
USB가 끊기면 호스트의 중립 요청이 MCU에 전달된다고 보장할 수 없다.
**plugin은 Nav2 goal을 자동 취소하지 않는다.** 운영자는 남은 goal을 취소하고 teleop 등 이동 입력을 종료한 뒤,
실제 정지·물리 권한 해제·원인 해결을 확인하고 hardware/bringup을 수동 재구성한다.
복구 후 이전 목표나 입력이 남아 곧바로 주행하지 않는지도 별도로 시험한다.

| 증상 | 먼저 확인할 것 | 다음 단계 |
|---|---|---|
| `mitt_hardware` 또는 agent package 없음 | package prefix·install-real/uros overlay | 설치 설명서의 빌드와 source 순서부터 확인 |
| `firmware drive profile is unverified` / `firmware_build_sha256` 오류 | 실제 flash 이미지·build flag·바이너리 해시·물리 검증 기록 | 확인 전 agent·센서 관측만, 승인값 임의 변경 금지 |
| `calibration ... unverified` | 실제 보정·firmware 기준·설정 install 반영 | 근거 없이 true로 바꾸지 않음 |
| status 없음 | USB 장치 소유권·agent 1개·firmware domain11·메시지 버전·localhost 0·이전 CLI daemon | 구동 차단 상태에서 연결 확인 |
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


## 부록 — 학습 모듈 M2·M3·M4 상세 검증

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

물리 bring-up의 Stage 1에서 ≤1°와 지속 진동 없는 동작을 확보하지 못하면 무한 조정하지 않고 공식 E4 대안 검토로 넘긴다.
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
