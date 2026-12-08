# RPLiDAR A2M4-R2 — 방향 A 센서 준비·검증

실차 연결 절차 갱신: 2026-12-08. **팀 사용 모델은 RPLiDAR A2M4-R2**(사용자가 본체 라벨 확인)다.
firmware·adapter·serial 및 실제 연결 호환성은 별도 확인한다.
아래는 ROS2 Humble용 준비 절차다. [팀 PR #4](https://github.com/dongguekim-rgb/mrider/pull/4)는 12/07
실장 A2(model `0x24`, firmware `1.20`, hardware rev `2`)에서 `sllidar_ros2`로 **11.5 Hz**를 수신했다고 기록한다.
이 문서 갱신에서 실장 장치나 새 노트북의 scan 수신을 다시 실행한 것은 아니다.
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

## 1. 현재 driver 선택과 근거

[팀 센서 launch](../ros2_ws/src/mitt_bringup/launch/sensors.launch.py)는
`sllidar_ros2`의 `sllidar_node`를 **115200 baud / `laser_link` / 빈 `scan_mode`**로 실행한다.
빈 모드는 SDK가 장치의 typical mode를 고르도록 한다. 팀 시험에서는 Express가 선택됐으며,
firmware 1.20에는 지원 scan mode 목록 조회가 없으므로 `Standard` 같은 이름을 강제하지 않는다.

12/07 팀 기록에서 apt `rplidar_ros` 2.1.4(SDK 2.0.0)는 sample period 0으로
`std::bad_array_new_length`와 함께 종료했다. 같은 장치는 아래 pin의 `sllidar_ros2`(SDK 2.1.0)로 수신했다.
현재 경로에서 `rplidar_ros`를 다시 설치·실행하는 것을 복구 절차로 사용하지 않는다.
[원인·실측·제약 기록](../ros2_ws/src/mitt_bringup/README.md)을 함께 확인한다.

| 항목 | 현재 기준 | 현장에서 남길 것 |
|---|---|---|
| 본체 | 사용자 확인 A2M4-R2 | 라벨 사진·serial·장치 정보의 model/fw/hw |
| source pin | [sensors.repos](../ros2_ws/sensors.repos): `34300099fadfc772965962dec837bf436706188f` | checkout HEAD와 launch 시작 로그 |
| 통신·frame | 115200 baud, `laser_link` | 실제 장치·권한·frame·timestamp |
| scan | 팀 기록: Express, 약 11.5 Hz, driver range 16 m | 실제 주기·공백·거리 오차. 16 m를 모든 표적의 탐지 보장으로 해석하지 않음 |

A2M4 데이터시트의 115200 baud를 검색 색인으로 확인했던 과거 조사보다,
현재는 팀이 기록한 장치 정보·driver 버전·실측 수신 결과를 우선한다.
R2의 모든 환경·표면 조건이 검증됐다는 뜻은 아니다.

## 2. 설치·빌드

새 노트북은 [설치 설명서 §3–5](new-pc-setup.md)를 따른다.
`scripts/setup_sensor_laptop.sh`가 native Ubuntu의 의존성·dialout/video 그룹·udev 별칭을 준비하고,
`ros2_ws/src/sllidar_ros2`를 source pin에 맞춘다. 기존 driver 소스는 먼저 helper로 검사한다.

```bash
cd ~/mrider-team
bash tools/ros2/clone_sllidar_ros2.sh
sudo scripts/setup_sensor_laptop.sh
git -C ros2_ws/src/sllidar_ros2 rev-parse HEAD
# 로그아웃·재로그인 후 설치 설명서 §5의 9개 패키지 install-real 빌드 실행
```

setup script는 **native 로그인 사용자가 sudo로 실행**하는 도구다. 기존 checkout에 로컬 변경이 있으면
helper가 중단하므로 변경을 먼저 보존·검토한다. `sllidar_ros2`는 ignored 외부 소스이며 전달본에서
자동 복원되는 팀 파일이 아니다. 각 새 PC에서 pin대로 준비한다.
기본 `install/`과 네이티브 `install-real/`을 섞지 않는다.

**통과:** build 성공, `ros2 pkg prefix sllidar_ros2`가 의도한 overlay를 가리킴, checkout HEAD가 pin과 일치.
장치 없는 build/test만으로 센서 합격을 선언하지 않는다.

## 3. 차량 없이 센서·RViz 실행

[공통 환경·장치 설정](new-pc-setup.md)을 준비하고 `LIDAR_PORT`가 실제 A2 장치인지 확인한다.
팀 udev 별칭은 `/dev/mitt_lidar`지만 CP2102 adapter의 serial이 동일한 사례가 있으므로
여러 같은 adapter가 있으면 물리 포트와 실제 장치를 대조한다. Teensy와 혼동하지 않는다.

```bash
source ~/.config/mrider/vehicle1.bash
ros2 pkg prefix sllidar_ros2
test -c "$LIDAR_PORT" && test -r "$LIDAR_PORT" && test -w "$LIDAR_PORT" || exit 1
ros2 launch mitt_bringup sensors.launch.py camera:=false lidar_port:="$LIDAR_PORT"
```

LiDAR와 카메라를 함께 확인할 때:

```bash
source ~/.config/mrider/vehicle1.bash
ros2 launch mitt_bringup sensors.launch.py \
  lidar_port:="$LIDAR_PORT" camera_device:="$CAMERA_DEVICE" \
  camera_info_url:="$CAMERA_INFO_URL"
```

이 launch는 센서와 RViz만 띄운다. TF·odometry·지도나 차량 제어를 생성하지 않는다.
RViz Fixed Frame은 `laser_link`이고 영상은 **Camera** 패널에서 확인한다.
`rviz:=false`를 주면 센서만 실행한다. `install-real/` 환경에서는 기본 `install/`을 요구하는
`scripts/sensors.sh` 대신 위 명령을 사용한다.

다른 동일 환경 터미널에서 각각 조회한다. `hz`는 충분히 기록한 후 Ctrl+C로 종료한다.

```bash
source ~/.config/mrider/vehicle1.bash
ros2 topic info /scan --verbose
ros2 topic hz /scan
ros2 topic echo /scan --once --qos-reliability best_effort
```

모델·firmware·scan mode 시작 로그와 아래 합격 기록을 함께 남긴다.
현재 두 driver는 종료 시 2초 후 자동 재시작하도록 설정돼 있다. 재시작으로 영상/scan이 돌아왔다는
사실만으로 정상 연속 운용으로 판정하지 않고 최초 종료·재시작 횟수·입력 공백을 기록한다.

통합할 때는 단독 launch를 종료한 뒤 `real.launch.py`의 센서를 실행한다.
단독 launch를 유지하면 real launch에 **`lidar:=false camera:=false`**를 주어 중복을 막는다.
카메라만 별도 실행 중이면 `camera:=false`만, LiDAR만 별도 실행 중이면 `lidar:=false`만 적용한다.
동일 장치에 `rplidar_ros`와 `sllidar_ros2`를 함께 띄우지 않는다.
실차 TF는 기존 robot_state_publisher 한 경로로 관리하고 본네트 실측을 반영한 뒤 검증한다.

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

## 갱신 범위와 남은 검증

12/08에는 팀 main `aed917f`의 센서 변경과 source pin을 기준으로 문서를 갱신했다.
12/07의 scan·영상 수신 기록은 팀의 bench 결과이며 새 노트북/본네트 장착/실차 주행 결과가 아니다.
새 노트북 build/test, 실제 장치 수신·재기동·장시간 공백, 본네트 실측 TF와 가림 검사는 별도로 기록한다.

## 기존 커스텀 센서 launch와의 구분

`mrider_autonomy/sensors.launch.py`는 이전 커스텀 시험용이며 기본 frame이 `laser`다.
현재 실차 설치의 9개 패키지에는 포함되지 않는다. **`mitt_bringup/sensors.launch.py`**와
`mitt_bringup/real.launch.py`가 같은 센서 정의를 공유하며 `laser_link`를 사용한다.
서로 다른 frame/overlay를 섞어 실행하지 않는다.
