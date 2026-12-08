# Teensy·ROS 2 실차 연결 계약

**2026-12-08 업데이트.** 공식 `mitt_msgs`·`mitt_bringup/real.launch.py`·Ackermann controller를 유지하고,
팀 [mitt_hardware/MittSystem](../ros2_ws/src/mitt_hardware/README.md)이 ros2_control joint와 DBW 메시지를 변환한다.
노트북 설치는 [Ubuntu 22.04 설명서](new-pc-setup.md), 실제 단계별 명령과 합격 조건은
[실차 시험 설명서](real-world-test-guide.md)를 따른다. 과거 `/mrider_sim/*` 미리보기는 이 경로에 연결하지 않는다.

## E팀 firmware와 현재 통합 상태

E팀 원격 `origin/electrical/firmware`의 **`f89ed8ecb90aa12a0b83f921df7fd62961e345a0`**에는
[`firmware/mitt_dbw/`](https://github.com/dongguekim-rgb/mrider/tree/f89ed8ecb90aa12a0b83f921df7fd62961e345a0/firmware/mitt_dbw)가 있다.
이 소스는 현재 W/S 브랜치에 합치지 않았다. 현재 checkout의 `firmware/`가 bench sketch만 가진다는 사실을
E팀 firmware 자체가 없다는 뜻으로 해석하지 않는다. 해당 브랜치 README는 빌드 성공·실물 미시험으로 기재되어 있으며,
**실제 차량에 flash된 버전과 이후 현장 시험 결과는 E팀의 인계 기록으로 확인해야 한다.**
소스 존재나 빌드 성공만으로 host plugin과의 메시지·보정·권한·시간 계약이 검증된 것은 아니다.

같은 E팀 브랜치의 임시
[`cmd_vel_to_dbw`](https://github.com/dongguekim-rgb/mrider/blob/f89ed8ecb90aa12a0b83f921df7fd62961e345a0/ros2_ws/src/mitt_control/scripts/cmd_vel_to_dbw)는
Twist를 DBW 명령으로 직접 바꿔 **Ackermann controller와 `MittSystem`을 우회**한다.
특히 `angular.z`를 yaw rate가 아닌 조향 스틱 비율로 해석하므로 아래 공식 경로와 교환 가능하지 않다.
`MittSystem`과 동시에 실행하지 않으며, 이 경로의 시연을 Merge 3의 ros2_control plugin 검증으로 제출하지 않는다.
E팀과 계약을 대조하고 실측 근거를 받은 뒤 firmware 통합 여부를 결정한다.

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
  HW -->|"joint state 10개"| CTRL
  CTRL -->|"odometry"| EKF["EKF → odom TF"]
  AGENT -->|"/imu/data"| EKF
```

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
| 상태 피드백 | 목표각을 측정각으로 쓰지 않음. 실제 encoder와 load-side 조향 센서 필요 |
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

## 설치 후 구동 차단 상태의 첫 연결

[새 노트북 설치](new-pc-setup.md)에서 `~/uros_ws`, `install-real`, 공통 환경과 실제 USB 경로를 준비한 뒤 실행한다.
물리 구동을 차단한 상태에서 agent 하나만 실행한다. 통신을 위해 logic 전원은 필요한 구성인지 배선 담당자와 확인한다.

```bash
source ~/.config/mrider/vehicle1.bash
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

**통과:** 타입·mode·fault·부호·단위·측정값·시각·주기가 firmware 계약과 맞는다.
agent 프로세스가 실행되는 것만으로 연결 성공을 판정하지 않는다. command가 없어서 stale fault가 있다면 기록하고,
임의 publisher로 fault를 숨기지 않는다. 이후 plugin activation의 중립 handshake를 검증한다.
여기서 `/mitt/dbw/command`에 직접 `ros2 topic pub`을 사용하지 않는다.

## 보정과 공식 bringup

차량 1 geometry는 `vehicle1.yaml`의 실측값을 사용한다. 그러나 `mitt_hardware/config/vehicles.yaml`의
`steering_reference`, `meters_per_tick`은 미확정이며 **`calibration_verified: false`**다.
실측과 firmware 합의·M2/M3 bench 근거가 준비된 뒤 보정을 확정하고 다시 build/source한다.
시험용 보정값을 실차에 복사하지 않는다.

공식 `real.launch.py vehicle:=1`은 plugin·controller·mux·agent·센서를 연결한다.
이미 독립 agent가 실행 중이면 **`agent:=false`**, 독립 센서 driver를 유지하면 해당 `lidar:=false` 또는
`camera:=false`를 사용한다. 실제 명령은 [실차 설명서](real-world-test-guide.md)의 §3에 있다.
초기화/정지의 중립은 속도 0·조향 0 **요청**이며 실제 중앙 조향/물리 정지를 증명하지 않는다.

plugin은 오류·권한 상실을 latch하고 hardware 오류를 반환한다. **Nav2 goal을 자동 취소하지는 않는다.**
오류 시 독립 정지, goal 취소, 원인 확인, hardware/controller 재구성과 위치 추정 연속성 확인 후 수동으로 재허가한다.
Humble에서는 controller 목록에 `active`가 남아도 hardware/interface가 사용 불가일 수 있으므로
최종 명령·측정 상태·hardware 상태를 함께 검사한다.

## 검증 현황과 남은 시험

2026-11-30의 **56개 소프트웨어 시험**은 가상 DBW·공식 controller 연결 결과다.
실제 MCU 통신, 센서 보정, 조향/구동 응답, E-stop·RC·USB 상실·watchdog, 실제 정지 거리는 **NOT RUN**이다.
2026-12-07 현장 결과가 있다면 실제 bag·flash 버전·측정표를 인계받아 회차별로 갱신한다.
공식 teleop의 기본 turbo는 1.0 m/s이고 turbo yaw는 일반 yaw scale과 별도로 1.0 rad/s다.
제한된 실차 bench는 `enable_turbo_button:=-1`로 RB를 끄고 일반 속도도 plugin 한계 0.5 m/s 이하로 명시한다.
이것만으로 후진·저속 고곡률 입력이 해결되지는 않는다.
전진 전용·조향 한계·deadman/통신 단절에 대한 F710 경로 검증은 [실차 설명서 §4](real-world-test-guide.md)를 따른다.
Nav2 기본 0.6 m/s·후진과 plugin 초기 0.5 m/s·전진 제한을 일치시켜 검증하기 전에는 자율 goal을 보내지 않는다.
[실차 검사표](real-world-test-guide.md)와 [결과 양식](real-world-validation-template.md)에 증거를 남긴다.

근거: [공식 DBW 설계](design/dbw.md), [안전 설계](design/safety.md),
[controller 설정](../ros2_ws/src/mitt_control/config/mitt_controllers.yaml),
[공식 real launch](../ros2_ws/src/mitt_bringup/launch/real.launch.py).
