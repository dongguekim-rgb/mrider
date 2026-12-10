# Teensy·ROS 2 실차 연결 계약

**2026-12-10 업데이트.** 공식 `mitt_msgs`·`mitt_bringup/real.launch.py`·Ackermann controller를 유지하고,
팀 [mitt_hardware/MittSystem](../ros2_ws/src/mitt_hardware/README.md)이 ros2_control joint와 DBW 메시지를 변환한다.
노트북 설치는 [Ubuntu 22.04 설명서](new-pc-setup.md), 실제 단계별 명령과 합격 조건은
[실차 시험 설명서](real-world-test-guide.md)를 따른다. 과거 `/mrider_sim/*` 미리보기는 이 경로에 연결하지 않는다.
현재 실행 대상은 **새 노트북의 Ubuntu 22.04 네이티브 환경**이다. 새 노트북의 설치·build/test는 아직 미실행이며,
이전 환경의 성공 기록을 이번 소스의 새 노트북 빌드 성공으로 옮겨 적지 않는다.

## E팀 firmware와 현재 통합 상태

E팀 firmware는 [팀 main `fe5c6ee`](https://github.com/dongguekim-rgb/mrider/commit/fe5c6ee1482a33a8ef3ff47e3f40c04b5bee8a49)에 병합됐고,
W/S 브랜치도 `2cf8036`에서 이를 받았다. 현재 checkout에 `firmware/mitt_dbw`와 `mitt_bench`가 있다.
[`e0c06b7`](https://github.com/dongguekim-rgb/mrider/commit/e0c06b791182a3b82245d58d1348ed2cdcbe57a2)은 bench 사용과 통신 관측을 보고하지만,
**사용자 차량에 현재 flash된 이미지·build flags는 아직 확인되지 않았다.** status 수신·조향 움직임을 관측했다는 보고와
실제 RC/E-stop·방향 측정·정지 성능 검증을 구분한다. E팀 README/TODO의 11월 미시험 문구는 이전 기록이며 현재 시험 범위를 대신하지 않는다.

특히 현재 [`platformio.ini`](../firmware/mitt_dbw/platformio.ini)의 **`vehicle1` 기본 빌드는 지면 주행 금지인 bench 전용**이다.
`pio run -e vehicle1`만으로 정상 실차 firmware가 만들어진다고 가정하지 않는다.

| 기본 bench flag | 현재 차량 1 빌드에서의 의미 |
|---|---|
| `MITT_ACCEPT_WEAK_MAGNET` | AS5600의 약한 자석(ML) 상태 허용. 자석 상태 합격을 의미하지 않음 |
| `MITT_ANGLE_LPF_TAU_S=0.05f` | 조향 측정에 50 ms 필터 적용; 응답 지연 검증 필요 |
| `MITT_ENC_SINGLE_B` | B채널 edge만 세고 방향은 최근 구동 effort로 추정. 손으로 밀기·rollback의 실제 방향 측정이 아님 |
| `MITT_BENCH_AUTOZERO` | 부팅 시 바퀴가 직진이라고 가정해 영점 평균. 실제 영점 검증과 다름 |
| `MITT_BENCH_NO_RC_ESTOP` | RC 입력·E-stop sense를 합성값으로 대체. 살아 있는 command로 AUTO edge를 만들어 arm 가능 |
| `MITT_STEER_RAD_PER_COUNT=0.0032f` | 부팅마다 RAM의 조향 scale을 임시 값으로 강제하여 EEPROM에서 읽은 보정값보다 우선함 |

**현재 flash를 모르면 command를 발행하지 않는다.** 이 bench firmware에서는 속도 0·조향 0도 살아 있는 command이므로
plugin 중립 handshake가 자동 arm을 유발할 수 있다. agent·status·event 조회와 기록만 먼저 하고, 실제 구동/조향 전원 차단과
독립 정지 상태를 E/C 담당자와 확인한다. `AUTONOMOUS`나 fault 0만으로 실제 권한 회로가 검증됐다고 판정하지 않는다.

현재 main에도 포함된 E팀 임시
[`cmd_vel_to_dbw`](../ros2_ws/src/mitt_control/scripts/cmd_vel_to_dbw)는
Twist를 DBW 명령으로 직접 바꿔 **Ackermann controller와 `MittSystem`을 우회**한다.
특히 `angular.z`를 yaw rate가 아닌 조향 스틱 비율로 해석하므로 아래 공식 경로와 교환 가능하지 않다.
`MittSystem`과 동시에 실행하지 않으며, 이 경로의 시연을 Merge 3의 ros2_control plugin 검증으로 제출하지 않는다.
E팀이 확인한 실제 flash·build flags와 실측 근거를 받은 뒤 정상 실차 연결 여부를 판단한다.

## 입출력과 책임

```mermaid
flowchart LR
  NAV["Nav2 /cmd_vel\nTwist: m/s, rad/s"] --> MUX["twist_mux"]
  PAD["F710 X 모드\n/joy"] --> JOY["teleop_twist_joy\n/cmd_vel_joy"] --> MUX
  MUX --> CTRL["Ackermann controller\nreference_unstamped"]
  CTRL -->|"joint command 4개"| HW["mitt_hardware / MittSystem"]
  HW -->|"/mitt/dbw/command\nDbwCommand"| AGENT["micro-ROS agent"]
  AGENT -->|"serial"| MCU["Teensy\n권한·servo·timeout"]
  MCU -->|"/mitt/dbw/status\nDbwStatus"| AGENT
  AGENT -->|"측정 feedback"| HW
  HW -->|"state interface 10개"| CTRL
  CTRL -->|"odometry"| EKF["EKF → odom TF"]
  AGENT -->|"/imu/data"| EKF
```

그림은 **정상 실차 firmware·보정·권한 검증 후 사용할 연결 구조**다. 위 bench profile을 실차 주행에 연결한 상태를 뜻하지 않는다.
Nav2의 `angular.z`는 **yaw rate**다. 등가 중심 조향각은 `atan(wheelbase * angular.z / linear.x)`이지만
정지 근처에서 단순 나눗셈하지 않는다. 공식 controller가 좌우 바퀴 기하를 처리하고 plugin이 실제 DBW 기준으로 변환한다.
`DbwCommand.steering_angle`의 물리 기준은 firmware와 `center/left/right` 중 하나로 합의해야 한다.
조향 부호는 좌회전 양수, 전진 속도 양수다.

[Week 13](course/weeks/w13.md)의 Merge 3 수동 입력은 **F710 gamepad**다.
순정 리모컨은 STOCK 경로, FlySky RC는 hardware override 경로를 검증하며 F710을 대체하지 않는다.
X 모드·전용 동글·실제 버튼/축·deadman 해제 정지를 확인하고, F710이 명령하는 중 RC takeover를 기록한다.
그림은 연결 계약이며 실차에서 전체 경로가 통과했다는 의미가 아니다.

| 항목 | 계약·확인 |
|---|---|
| `/mitt/dbw/command` | stamp, steering_angle rad, speed m/s. publisher는 plugin 하나 |
| `/mitt/dbw/status` | stamp, 측정 steering_angle, 목표 steering_setpoint, wheel_speed, drive_ticks, mode, faults |
| 상태 피드백 | 목표각을 측정각으로 쓰지 않음. 실제 signed encoder와 load-side 조향 센서 필요. B채널 bench 방향 추정을 실제 방향 측정으로 간주하지 않음 |
| mode | ESTOP=0, MANUAL_RC=1, AUTONOMOUS=2. 권한 결정은 firmware/RC 계약 |
| 주기 | command/status ≥50 Hz, 공식 controller 100 Hz 설정. 실측으로 확인 |
| 시간 | MCU와 호스트의 동기화된 stamp. 0 또는 boot-relative stamp 불가 |
| 지연 감시 | plugin status 0.2 s, 미래 허용 0.05 s. MCU command 500 ms timeout은 별도 실기 검증 |
| 전송 | agent는 USB serial 통로. 모터 PID·RC override·독립 E-stop을 대신하지 않음 |
| IMU | Teensy에 연결된 BNO085 → `/imu/data`, `imu_link`. 노트북 USB IMU driver를 중복 실행하지 않음 |

공식 메시지는 [DbwCommand](../ros2_ws/src/mitt_msgs/msg/DbwCommand.msg),
[DbwStatus](../ros2_ws/src/mitt_msgs/msg/DbwStatus.msg)를 사용한다. 이름만 같은 메시지를 다른 패키지에 복제하지 않는다.
firmware 담당자와 메시지 정의/커밋, Humble, **vehicle 1 domain 11**, serial **115200**, 시간 동기·QoS를 확인한다.
노트북의 `ROS_DOMAIN_ID`만 바꾼다고 다른 domain으로 빌드한 MCU가 이동하지 않는다.
12/10에 받은 `setup_env.sh`는 실차 1/2/3/88에서 **`ROS_LOCALHOST_ONLY=0`**으로 설정한다.
micro-ROS agent discovery를 위해 실차 공통 환경에서 1로 다시 덮지 않는다. 합성 시험은 source 이후
**domain 173·`ROS_LOCALHOST_ONLY=1`**을 명시하며 실차 graph와 분리한다.

## 설치 후 구동 차단 상태의 첫 연결

[새 노트북 설치](new-pc-setup.md)에서 `~/uros_ws`, `install-real`, 공통 환경과 실제 USB 경로를 준비한 뒤 실행한다.
물리 구동을 차단한 상태에서 agent 하나만 실행한다. 통신을 위해 logic 전원은 필요한 구성인지 배선 담당자와 확인한다.

```bash
source ~/.config/mrider/vehicle1.bash
printenv ROS_DOMAIN_ID ROS_LOCALHOST_ONLY
# 실차 기대값: 11, 0
ros2 pkg prefix micro_ros_agent
ros2 interface show mitt_msgs/msg/DbwCommand
ros2 interface show mitt_msgs/msg/DbwStatus
ros2 run micro_ros_agent micro_ros_agent serial --dev "$DBW_PORT" -b 115200
```

동일 환경의 다른 터미널에서 다음을 각각 검사한다. `hz`는 Ctrl+C로 종료한다.

```bash
source ~/.config/mrider/vehicle1.bash
ros2 topic info /mitt/dbw/status --verbose
ros2 topic echo /mitt/dbw/status --once --qos-reliability best_effort
ros2 topic hz /mitt/dbw/status
ros2 topic hz /imu/data
```

**이 단계의 판정:** 수신 타입·시각·주기·관측값과 mode/fault를 기록한다. agent 프로세스가 실행되는 것만으로 연결 성공을 판정하지 않는다.
command가 없어서 stale fault가 있다면 그대로 기록하며 임의 publisher로 숨기지 않는다.
현재 flash와 bench flag 여부를 모르는 상태에서는 plugin activation·teleop·직접 `ros2 topic pub`으로 확대하지 않는다.
정상 실차 firmware 확인과 아래 두 검증 gate를 충족한 뒤에만 중립 handshake를 수행한다.

## 보정과 공식 bringup

차량 1 geometry는 `vehicle1.yaml`의 실측값을 사용한다. 그러나 `mitt_hardware/config/vehicles.yaml`의
`steering_reference`, `meters_per_tick`은 미확정이며 **`calibration_verified: false`**다.
별도로 **`firmware_drive_verified: false`, `firmware_build_sha256: unconfirmed`**를 유지한다.
후자는 실제 flash 이미지의 SHA256·build flags와 물리 권한 검증을 운영자가 확인했다는 증빙 입력이다.
plugin이 MCU 이미지를 읽어 자동 인증하거나 bench firmware를 토픽만으로 탐지한다는 뜻은 아니다.
현재 bench 이미지는 이 gate를 통과시키지 않는다. E팀이 정상 주행용 이미지와 실제 flash 일치 근거를 인계하고,
실측 보정·M2/M3 bench 근거가 준비된 뒤 각각 확정하여 다시 build/source한다.
시험용 보정값을 실차에 복사하지 않는다.

공식 `real.launch.py vehicle:=1`은 plugin·controller·mux·agent·센서를 연결한다.
이미 독립 agent가 실행 중이면 **`agent:=false`**, 독립 센서 driver를 유지하면 해당 `lidar:=false` 또는
`camera:=false`를 사용한다. 실제 명령은 [실차 설명서](real-world-test-guide.md)의 §3에 있다.
초기화/정지의 중립은 속도 0·조향 0 **요청**이며 실제 중앙 조향/물리 정지를 증명하지 않는다.
특히 현 bench firmware의 자동 arm 문제를 host의 중립 요청으로 해결하려 하지 않는다.

plugin은 오류·권한 상실을 latch하고 hardware 오류를 반환한다. **Nav2 goal을 자동 취소하지는 않는다.**
오류 시 독립 정지, goal 취소, 원인 확인, hardware/controller 재구성과 위치 추정 연속성 확인 후 수동으로 재허가한다.
Humble에서는 controller 목록에 `active`가 남아도 hardware/interface가 사용 불가일 수 있으므로
최종 명령·측정 상태·hardware 상태를 함께 검사한다.

## `mitt_bench` 도구의 범위

새 노트북 선택 빌드는 `mitt_bench`를 포함한 **10개 패키지**다. 설치됐다는 사실과 도구 실행 허가는 구분한다.

| 도구 | 동작·사용 조건 |
|---|---|
| `dbw_link_monitor` | status·IMU·event를 읽고 기록. 실제 발행 주기와 관측 기간을 남기며 모터 정지 시험을 대신하지 않음 |
| `dbw_joy_check` | `/mitt/dbw/command`를 읽어 검사하는 도구. 실행 중인 별도 publisher가 명령을 만드는지는 따로 확인. 임시 우회 경로와 공식 Ackermann 경로의 기준이 같다고 가정하지 않음 |
| `dbw_sensor_check` | 조회만 하는 도구가 아님. zero 서비스·보정 parameter·선택적 EEPROM 저장을 변경하므로 E 담당의 구동 차단 bench 절차에서 사용 |
| `dbw_steer_test`, `dbw_stale_test` | 직접 DBW 명령을 발행. E 담당의 격리된 bench 회차 전용이며 `MittSystem`·`cmd_vel_to_dbw`와 동시 실행 금지 |

도구 자체가 수신 전용인 경우에도 같은 graph의 다른 command publisher가 차량에 영향을 줄 수 있다.
flash 미확인 상태에서는 직접 명령 도구를 시작하지 않고, [공식 bench](build/06-bench-test.md)와 [실차 설명서](real-world-test-guide.md)의 선행 조건을 따른다.

## 검증 현황과 남은 시험

2026-11-30의 **56개 소프트웨어 시험**은 가상 DBW·공식 controller 연결 결과다.
이 문서의 과거 56 PASS를 실제 MCU 통신·센서 보정·조향/구동 응답·E-stop·RC·USB 상실·watchdog·정지 거리 검증으로 바꾸지 않는다.
12/10의 E팀 bench 업데이트와 사용자가 보고한 status/조향 관측은 현장 보고로 구분하고, 실제 bag·flash 이미지·build flags·측정표를 인계받아 회차별로 판정한다.
검증 근거가 없는 항목은 NOT RUN 또는 확인 필요로 남기며, 새 소프트웨어 실행 결과는 [실험 기록](experiment-log.md)에 따로 기록한다.
공식 teleop의 기본 turbo는 1.0 m/s이고 turbo yaw는 일반 yaw scale과 별도로 1.0 rad/s다.
제한된 실차 bench는 `enable_turbo_button:=-1`로 RB를 끄고 일반 속도도 plugin 한계 0.5 m/s 이하로 명시한다.
이것만으로 후진·저속 고곡률 입력이 해결되지는 않는다.
전진 전용·조향 한계·deadman/통신 단절에 대한 F710 경로 검증은 [실차 설명서 §4](real-world-test-guide.md)를 따른다.
Nav2 기본 0.6 m/s·후진과 plugin 초기 0.5 m/s·전진 제한을 일치시켜 검증하기 전에는 자율 goal을 보내지 않는다.
[실차 검사표](real-world-test-guide.md)와 [결과 양식](real-world-validation-template.md)에 증거를 남긴다.

근거: [공식 DBW 설계](design/dbw.md), [안전 설계](design/safety.md),
[controller 설정](../ros2_ws/src/mitt_control/config/mitt_controllers.yaml),
[공식 real launch](../ros2_ws/src/mitt_bringup/launch/real.launch.py).
