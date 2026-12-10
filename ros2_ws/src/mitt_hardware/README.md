# mitt_hardware — 실차용 ros2_control 플러그인

`mitt_hardware/MittSystem`은 교수님이 제공한 ROS 2 Humble 제어 구성과 Teensy의 공식 DBW 메시지를 연결하는 `hardware_interface::SystemInterface`다. Nav2·SLAM·Ackermann 제어기는 기존 오픈소스를 사용하고, 이 패키지가 차량별 입출력 변환과 피드백 검사를 맡는다. **오픈소스를 연결하는 방향이어도 실제 차량 통신 어댑터는 구현해야 한다.** 수업의 W 산출물이 바로 이 부분이다. [팀 역할·일정](../../../.github/README.md), [공식 소프트웨어 설계](../../../docs/design/software.md)

현재 기본 설정은 `firmware_drive_verified: false`, `firmware_build_sha256: unconfirmed`, `calibration_verified: false`다. **실제 flash된 firmware의 주행 가능 여부와 차량 보정을 각각 확인하기 전에는 publisher를 만들지 않고 초기화를 거부한다.** firmware 확인값은 운영자의 근거 있는 확인 기록이며, 플러그인이 MCU의 실제 image를 자동 조회·대조하는 기능이 아니다. `DbwStatus`에는 build ID가 없다.

사용자가 status에서 조향 변화를 관측했다는 보고는 있으나 실제 flash image·보정·독립 정지 시험의 확인 자료는 아직 확보되지 않았다. 이를 실차 조향·구동·안전 시험 합격으로 처리하지 않는다. 아래 소프트웨어 시험은 합성 DBW를 사용하며, 실제 Teensy·차량 검증과 구분한다.

## 1. 공식 스택에서의 위치

```text
Nav2 / teleop
      │ 속도·yaw rate
      ▼
   twist_mux
      ▼
ackermann_steering_controller       ← 같은 controller 설정, 100 Hz
      │ 앞 조향 position / 뒤 구동 velocity
      ▼
 ros2_control hardware plugin
      ├─ sim=true  → gz_ros2_control/GazeboSimSystem → Gazebo
      └─ sim=false → mitt_hardware/MittSystem
                          │ /mitt/dbw/command : DbwCommand
                          ▼
                    micro-ROS agent ↔ Teensy
                          │ /mitt/dbw/status : DbwStatus
                          ▼
              측정 피드백 → joint state → controller odometry
```

플러그인은 USB 직렬 패킷을 직접 만들거나 조향 모터의 PID를 대신 수행하지 않는다. micro-ROS agent가 ROS 통신을 연결하고, Teensy가 실제 조향 위치 제어·구동 출력·권한 전환·watchdog을 담당한다. 기존 모의 `/mrider_sim/command`를 실차로 remap하는 구조도 아니다.

공식 [real.launch.py](../mitt_bringup/launch/real.launch.py)는 `sim:=false` URDF와 이 플러그인을 사용한다. [mitt_ros2_control.xacro](../mitt_description/urdf/mitt_ros2_control.xacro)는 기존 `vehicle:=N` 치수 overlay와 이 패키지의 [config/vehicles.yaml](config/vehicles.yaml)을 읽어 hardware parameter를 전달한다. 공유 launch argument나 controller 파일을 별도로 만들지 않는다. 실제와 twin은 같은 [mitt_controllers.yaml](../mitt_control/config/mitt_controllers.yaml)을 사용한다.

## 2. 입력·출력과 단위

### ros2_control 인터페이스

| joint | command | state | 의미 |
|---|---|---|---|
| `front_left_steer_joint` | `position` | `position` | 왼쪽 앞바퀴 조향각, rad |
| `front_right_steer_joint` | `position` | `position` | 오른쪽 앞바퀴 조향각, rad |
| `rear_left_wheel_joint` | `velocity` | `position`, `velocity` | 뒤 바퀴 회전각 rad·각속도 rad/s |
| `rear_right_wheel_joint` | `velocity` | `position`, `velocity` | 뒤 바퀴 회전각 rad·각속도 rad/s |
| `front_left_wheel_joint` | 없음 | `position`, `velocity` | 수동 앞바퀴 회전 추정치, 표시·TF용 |
| `front_right_wheel_joint` | 없음 | `position`, `velocity` | 수동 앞바퀴 회전 추정치, 표시·TF용 |

총 **command 4개, state 10개**를 export한다. 이름·개수·종류가 공식 URDF와 다르면 초기화를 거부한다. controller 설정의 wheel 배열 순서는 **RIGHT, LEFT**이며, 플러그인은 joint 이름으로 연결한다.

현재 실제 차량은 뒤 구동 채널 하나와 엔코더 하나를 공유한다. 따라서 두 뒤 바퀴의 state는 같은 측정값이다. 독립된 좌우 엔코더가 있다는 뜻이 아니다. 앞바퀴 회전 state는 측정 속도와 반지름에서 계산한 운동학 추정치로, 앞바퀴 엔코더 피드백이 아니다. 조향 state도 하나의 측정 각도와 Ackermann 기하에서 계산하므로 좌우 조향 센서 두 개를 측정한 것으로 해석하지 않는다.

### DBW 메시지

| Topic | 방향·타입 | 필드와 용도 |
|---|---|---|
| `/mitt/dbw/command` | 플러그인 → Teensy, `mitt_msgs/msg/DbwCommand` | `stamp`, `steering_angle` rad, `speed` m/s |
| `/mitt/dbw/status` | Teensy → 플러그인, `mitt_msgs/msg/DbwStatus` | `stamp`, 실측 `steering_angle`, `steering_setpoint`, `wheel_speed`, `drive_ticks`, `mode`, `faults` |

전진은 양의 속도, 좌회전은 양의 조향각이다. `steering_setpoint`는 목표이며 **측정 피드백으로 사용하지 않는다**. rear position은 tick 차이로 계산하고, rear velocity는 실측 `wheel_speed / wheel_radius`로 계산한다. 첫 유효 tick을 상대 위치의 기준으로 삼고 signed 32-bit rollover를 처리한다. 비정상적으로 큰 tick 변화는 오류다. MCU 재부팅이 정상 rollover처럼 보이는 모든 상황을 자동 판별한다고 보장하지 않으므로 재부팅 후에는 원인을 확인하고 다시 configure한다.

명령 publisher는 RELIABLE·VOLATILE·depth 1, status subscriber는 BEST_EFFORT·VOLATILE·depth 1이다. status 발행 측이 RELIABLE인 경우에도 신뢰성 정책상 수신 가능하지만, 실제 micro-ROS 구성·주기·손실·시간 동기는 별도로 검증해야 한다. [공식 Command](../mitt_msgs/msg/DbwCommand.msg), [공식 Status](../mitt_msgs/msg/DbwStatus.msg)

## 3. Firmware 확인·보정값과 차량 한계

`config/vehicles.yaml`의 차량 1·2·3은 모두 확인 전 상태로 제공한다. 테스트의 가상 보정값이나 합성 firmware 승인·해시를 이 파일에 복사하지 않는다.

| 항목 | 현재 기본값 | 실차에서 확인할 내용 |
|---|---|---|
| `firmware_drive_verified` | `false` | 실제 flash된 image·build flags·물리 안전 회로와 주행 적합성을 E/C 근거로 확인. 차량 보정 승인과 별개 |
| `firmware_build_sha256` | `unconfirmed` | 위 image의 실제 업로드 산출물 SHA-256, 따옴표로 감싼 64자리 16진 문자열. Git commit 해시가 아님 |
| `calibration_verified` | `false` | 아래 보정·펌웨어 합의·bench 확인의 근거가 준비된 뒤 변경 |
| `steering_reference` | `unconfirmed` | `center`, `left`, `right` 중 실제 명령·측정의 공통 기준 |
| `meters_per_tick` | `0.0` | 실측 직선 이동 거리 / firmware가 보고한 tick 차이, 양수 |
| `max_speed` | 0.5 m/s | 현재 자율 명령 제한. 실측 성능이나 제동 보장이 아님 |
| `allow_reverse` | `false` | 후진은 별도 검증 후 명시적으로 허용 |
| `status_timeout` | 0.2 s | 수신 경과시간과 메시지 나이를 모두 검사 |
| `future_tolerance` | 0.05 s | 허용 미래 stamp 오차 |
| `activation_timeout` | 3.0 s | activation 중 정상 feedback을 기다리는 최대 시간 |

geometry는 기존 `mitt_description/config/vehicles/vehicle<N>.yaml`을 따른다. vehicle 1의 현재 측정값은 wheelbase 0.533 m, track 0.435 m, wheel radius 0.101 m, 최소 회전 반경 2.10 m다. 이 값들을 DBW 설정에 중복 저장하지 않는다. 사용 중인 모델은 앞뒤 track이 같은 대칭 Ackermann 근사이며 실차와의 차이는 bench에서 확인한다.

현재 제한은 초기 bench를 위한 **0.5 m/s·전진 전용**이다. 공식 `nav2_params.yaml`은 목표 속도 0.6 m/s, 후진 허용 RPP·REEDS_SHEPP 경로를 사용하므로, 이를 그대로 실차에 연결하면 플러그인의 속도/방향 검사가 거부할 수 있다. Nav2 실차 시험 전에는 검증한 속도·후진 운용 범위를 합의하고 상위 요청과 맞춰야 한다. 여기서는 공유 Nav2 설정을 임의로 바꾸거나 0.6 m/s·후진을 실차에서 검증한 것으로 처리하지 않는다.

조향 중심각 한계는 `min(atan(wheelbase / min_turning_radius), 0.3927)`이다. vehicle 1에서는 약 0.248561 rad다. 공식 ±0.3927 rad는 firmware 인터페이스 상한이며 현재 차량의 실측 조향 한계와 동일하지 않다. 선택한 왼쪽/오른쪽 센서 기준으로 변환했을 때에도 양방향 모두 firmware 상한을 만족해야 한다. 측정된 회전 반경은 수동 조향 측정이므로 DBW 조향 이후 재확인이 필요하다.

### 조향 기준을 먼저 합의해야 하는 이유

Ackermann 차량은 회전할 때 안쪽과 바깥쪽 앞바퀴 각도가 다르다. `DbwStatus.steering_angle` 하나만 보고 어느 바퀴를 측정했는지 알 수 없다.

- `center`: firmware가 가상 자전거 모델의 중심 등가각을 command와 status 모두에 사용한다.
- `left`: command와 status가 모두 왼쪽 실제 road-wheel 각도 기준이다.
- `right`: command와 status가 모두 오른쪽 실제 road-wheel 각도 기준이다.

실제 센서를 왼쪽에 달아 놓고 status를 변환 없이 `center`로 설정하면 잘못된 기하를 적용하게 된다. raw 센서 각도와 실제 road-wheel 각도 사이 영점·부호·스케일·링크 변환은 firmware 보정과 합의해야 한다. command와 status의 기준이 다르면 현재 설정 하나로 처리할 수 없으므로 먼저 인터페이스를 일치시킨다.

플러그인은 좌우 조향 명령에서 각각 곡률을 복원해 일관성을 검사한 후 선택한 기준의 DBW 각도로 변환한다. 각도를 단순 산술평균하지 않는다. 뒤 바퀴 명령도 m/s로 바꿔 동일 회전에 맞는지 검사하고 공통 구동 채널의 속도로 변환한다. 서로 반대 방향, 잘못된 내·외륜 속도, 비정상 값, 제한 초과 명령은 정지 사유다.

### 엔코더 보정

[Calibration §2](../../../docs/design/calibration.md)의 rollout 절차로 `meters_per_tick`을 구한다. 실제 보고되는 count 방식과 기어비를 모른 채 52 PPR·16 PPR·4배 quadrature를 가정하지 않는다. 현재 플러그인은 **전진 tick 증가**를 요구한다. E팀의 정상 quadrature 구성은 전진 count가 감소하면 encoder A/B 배선을 바로잡도록 규정한다. E/C의 배선·rollout 검증 후 양의 `meters_per_tick`을 기록하고, firmware의 `drive_m_per_tick`에도 같은 측정 scale을 적용한다. 아래 12/10 bench 구성의 단일 채널·구동 출력 기반 방향 추정은 실제 방향 측정과 다르므로 같은 보정 완료 상태로 취급하지 않는다. 보정은 직선 거리 scale을 맞추며 회전 중 좌우 속도 차이·슬립·backlash를 없애지는 않는다.

### E팀 firmware와 맞출 계약 — 2026-12-08 확인

검토 대상은 E팀 `electrical/firmware`의 [`f89ed8e`](https://github.com/dongguekim-rgb/mrider/commit/f89ed8ecb90aa12a0b83f921df7fd62961e345a0)다.
이 절은 해당 commit을 검토한 **12/08 이력**이다. 12/10에 통합된 차량 1 기본 bench profile과 실제 flash 상태를 이 표만으로 판단하지 않는다.
이 브랜치에는 전체 `firmware/mitt_dbw` 소스가 있으며, 단순 bench sketch만 있다는 이전 상태 설명과 구분한다.
해당 [README](https://github.com/dongguekim-rgb/mrider/blob/f89ed8ecb90aa12a0b83f921df7fd62961e345a0/firmware/mitt_dbw/README.md)와
[TODO](https://github.com/dongguekim-rgb/mrider/blob/f89ed8ecb90aa12a0b83f921df7fd62961e345a0/firmware/mitt_dbw/TODO.md)에는 실기 미검증·보정 기본값이 임시라고 남아 있으므로, 실제 flash 버전과 이후 현장 시험 기록은 E팀에서 별도로 인계받는다.

| 항목 | E팀 코드와 이 plugin 사이의 확인점 |
|---|---|
| 메시지·QoS | E firmware는 command 수신과 status 송신 모두 best effort. plugin의 reliable command 송신과 best-effort status 구독은 연결 가능한 조합이다. 시험 peer도 E와 같은 best-effort command 구독을 사용한다. |
| 조향·속도 | rad·m/s·좌회전/전진 양수. 실제 angle sensor가 어느 road wheel을 뜻하는지는 코드만으로 확정하지 못한다. `center/left/right`, 영점·scale과 command/status의 동일 기준을 E/C와 확인한다. |
| 보정·한계 | E의 `drive_m_per_tick`, `steer_limit_rad`, `steer_stop_rad`는 실측으로 확정한다. 임시 `0.0157 m/tick`이나 ±22.5°를 vehicle 1의 검증값으로 복사하지 않는다. `calibration_verified: false`는 근거 확보 전까지 유지한다. |
| 시각 | E는 micro-ROS 동기화로 측정 시각을 stamp에 넣지만, 동기 실패 시에도 `TIME SYNC FAILED`를 기록하고 메시지를 발행한다. plugin은 오래되거나 반복·역행하는 stamp를 거부한다. 동기 확인 없이 timeout을 늘리지 않는다. |
| 주기 | E 코드의 목표는 status 100 Hz, 제어 loop 250 Hz. plugin은 controller의 write 주기에 따라 발행한다. command/status ≥50 Hz 달성·최대 공백·측정 지연은 실기 bag으로 확인한다. |
| 시작·권한 | RC 링크 정상·CH6 KILL·E-stop sense 정상/hold-off 경과 상태에서 중립 handshake로 command stale만 해소한다. AUTO 진입은 운영자의 CH6 edge와 E firmware가 결정하며 plugin이 arm하지 않는다. AUTO 뒤 RC takeover나 fault는 host에서도 latch된다. |
| fault bit 64 | E 코드가 E-stop/hold-off로 사용하는 비트다. 공유 메시지에 상수를 추가하지 않아도 plugin은 모든 nonzero fault를 거부한다. bit 64 또는 stale+64가 있으면 중립 요청만으로 활성화하지 않는다. |

E팀의 [`cmd_vel_to_dbw`](https://github.com/dongguekim-rgb/mrider/blob/f89ed8ecb90aa12a0b83f921df7fd62961e345a0/ros2_ws/src/mitt_control/scripts/cmd_vel_to_dbw)는
`mitt_hardware`가 없을 때 조이스틱을 연결하는 **임시 직접 발행기**다. `angular.z`를 스틱 크기로 취급해 조향각에 매핑하므로 Ackermann controller의 yaw-rate 변환을 대신하는 navigation 경로가 아니다.
이 plugin과 동시에 실행하면 `/mitt/dbw/command` 발행자가 중복되므로, 공식 controller → `MittSystem` 시험에서는 종료하고 publisher가 plugin 하나인지 확인한다.
E팀 bench 도구가 직접 DBW 명령을 발행하는 시험도 동일하게 별도 회차로 분리한다. 이 문서는 E 소스나 공유 인터페이스를 변경하지 않는다.

### 2026-12-10 main 통합본의 bench profile과 별도 승인

팀 main `fe5c6ee`에 통합된 [platformio.ini](../../../firmware/mitt_dbw/platformio.ini)는 `vehicle1`에 `bench_v1`을 기본 포함한다. **현재 소스로 `pio run -e vehicle1`을 수행하는 것만으로 주행용 firmware가 만들어지는 것은 아니다.** 파일에는 바퀴를 띄운 bench 전용이며 주행 불가라고 명시되어 있다. 소스 설정을 확인한 사실만으로 현재 차량에 같은 image가 flash되어 있다고 단정하지 않는다.

| 차량 1 bench flag | 실제 주행 전에 해소·확인할 내용 |
|---|---|
| `MITT_BENCH_NO_RC_ESTOP` | RC·E-stop sense를 검사하지 않고 command stream에서 AUTO 진입을 합성한다. **속도 0·조향 0의 중립 handshake도 AUTO edge를 만들 수 있다.** |
| `MITT_ENC_SINGLE_B` | Hall B만 읽고 마지막 구동 출력 부호로 방향을 추정한다. 손으로 밀기·밀림·후진에서 실제 이동 방향을 측정한 값으로 해석하지 않는다. |
| `MITT_BENCH_AUTOZERO`, `MITT_STEER_RAD_PER_COUNT` | 부팅 시 직진을 가정한 영점과 임시 scale이 EEPROM 보정을 대신할 수 있다. 실제 영점·기준각·scale을 다시 확인한다. |
| `MITT_ACCEPT_WEAK_MAGNET`, `MITT_ANGLE_LPF_TAU_S` | 약한 자석 상태 허용과 50 ms 필터가 적용된다. 센서 설치·응답 지연을 실측하며 fresh stamp를 무지연 측정으로 해석하지 않는다. |

따라서 미확인 또는 위 bench image에는 이 plugin의 승인을 설정하지 않는다. E/C가 실제 flash된 주행용 image, build flags, 보드·차량 번호, 보정과 물리 안전 회로의 근거를 확인한 뒤 해당 업로드 산출물의 SHA-256을 기록한다. `firmware_drive_verified: true`만 설정하거나 보정 승인만 설정해서는 초기화를 통과하지 못한다. 해시는 누락·`unconfirmed`·40자리 Git SHA·잘못된 문자·길이·공백을 거부하며 대소문자 16진수는 허용한다.

**64자리 문자열을 수락했다는 사실은 실제 MCU image가 일치한다는 증명이 아니다.** 이 게이트는 운영자 확인 기록의 누락을 막는다. flash 변경이나 firmware/profile 불명확 시 승인을 다시 `false`로 되돌리고 근거를 재확인한다. E팀의 별도 bench 도구 시험·status 단독 관측은 plugin 기반 지상 주행 승인과 분리한다.

## 4. 시작·정지·복구 동작

1. `on_init`: firmware 주행 승인·SHA-256 형식을 먼저 확인한 뒤 보정 확인, 차량값, 6개 joint와 전체 interface 구성을 검사한다. 기본 설정에서는 transport node나 publisher를 만들기 전에 거부한다.
2. `on_configure`: 전용 ROS node/executor로 status를 수신하고 명령 publisher를 준비한다. `use_sim_time`이나 controller-manager 노드 이름 remap을 그대로 물려받지 않는다.
3. `on_activate`: **속도 0·조향 0의 중립 요청만** 보내며 정상 feedback을 기다린다. `FAULT_SETPOINT_STALE` 단독 오류는 시작 중 해소를 기다릴 수 있지만, fault가 남은 상태에서 활성화하지 않는다.
4. `read`: 새 측정치를 state로 변환한다. 이전 packet을 여러 번 적분하지 않는다. callback에서도 각 packet의 물리·시간 계약과 fault·권한 상실을 검사하므로 두 제어 주기 사이에 나타났다 사라진 오류도 유지한다.
5. `write`: 정상 status, AUTONOMOUS 권한, controller의 command interface claim이 모두 있을 때만 유효한 명령을 전달한다. ESTOP/MANUAL_RC 또는 미claim 상태에서는 중립만 요청한다.
6. 오류·비활성화·정리: 중립을 요청하고 오류를 유지한다. 비활성 state는 NaN(사용 불가)으로 표시해 마지막 이동 속도를 현재 측정처럼 내보내지 않는다. fault 복구는 원인을 확인한 뒤 lifecycle의 configure/activate와 controller 재시작을 거쳐야 한다. 재활성화 시 encoder의 상대 위치 원점을 다시 잡으므로 odometry/EKF의 재시작·연속성도 별도 확인한다.

중립 요청의 조향 0은 **직진 조향 목표**이며, 실제 하드웨어가 이미 중앙에 있거나 모터 전원이 차단됐다는 뜻이 아니다. 기계 정지·전원 차단은 물리 안전장치의 책임이다.

다음은 정상 packet 하나가 들어왔다고 자동으로 해제되지 않는다.

- status 누락·오래된 stamp·미래 stamp·반복/역행 stamp·비정상 숫자·잘못된 mode
- firmware fault bit, 불가능한 측정 변화, 제한을 넘거나 기하가 맞지 않는 명령
- AUTONOMOUS를 확인한 뒤의 권한 상실
- command를 claim한 상태에서 `write()` 간격이 100 ms를 초과한 경우

수신 경과시간은 steady clock, 측정 stamp는 ROS wall time으로 검사한다. 같은 packet을 새로 수신했다고 오래된 측정 시각을 무시하지 않는다. callback 오류와 runtime fault는 latch되어 새 정상 메시지로 사라지지 않는다.

**움직이는 명령을 별도 타이머로 계속 재발행하지 않는다.** controller가 멎으면 새로운 nonzero 명령도 멎어야 firmware의 오래된 명령 감시가 작동한다. controller가 완전히 중단된 동안에는 플러그인 `write()`도 호출되지 않으므로 소프트웨어 내부 검사만으로 정지 반응 시간을 보장할 수 없다. 실제 Teensy의 >500 ms command timeout, watchdog, RC override, 독립 E-stop을 별도 검증한다. controller 100 Hz와 firmware command/status ≥50 Hz는 설계 주기이며 실기에서 달성됐는지는 측정 대상이다. [DBW 계약](../../../docs/design/dbw.md), [안전 설계](../../../docs/design/safety.md)

## 5. Odometry·EKF와의 관계

현재 실제 [ekf_indoor.yaml](../mitt_localization/config/ekf_indoor.yaml)은 `/ackermann_steering_controller/odometry`의 속도와 IMU를 결합한다. controller의 `position_feedback: true`는 이 플러그인이 제공하는 tick 기반 rear position과 실측에서 변환한 조향 state를 사용한다. controller의 `enable_odom_tf`는 `false`이며 local EKF가 `odom→base_link`, SLAM이 `map→odom`을 발행한다.

이 플러그인은 별도 odometry Topic이나 TF를 발행하지 않는다. 설계 문서와 W 과제에는 `DbwStatus` 기반 별도 bicycle odometry node도 요구되어 있으므로, 이를 추가하는 작업과 검증은 구분한다. 새 노드를 넣을 때에는 실제 EKF 입력을 함께 정리해야 하며 같은 변환을 두 노드가 동시에 발행하거나 같은 엔코더 정보를 독립 센서처럼 이중 융합하지 않는다.

## 6. 하드웨어 없이 빌드·시험

대상은 **Ubuntu 22.04 / ROS 2 Humble / C++17**이다. 호스트 또는 이미 준비된 Humble 컨테이너에서 진행한다. ROS 1 Noetic 환경과 섞지 않는다. 컨테이너를 쓰면 먼저 `docker exec -it ros2_humble bash`로 들어가 해당 컨테이너의 checkout을 사용한다.

아래 명령은 프로젝트가 `~/mrider-team`에 있다고 가정한다. 다른 경로에 clone했다면 `cd` 경로만 바꾼다. 기존 host/container CMake cache를 섞지 않도록 `build-hardware`, `install-hardware`, `log-hardware`를 사용한다.

```bash
source /opt/ros/humble/setup.bash
cd ~/mrider-team/ros2_ws
export PYTHONNOUSERSITE=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=173
export ROS_LOCALHOST_ONLY=1

rosdep update
rosdep install --from-paths src/mitt_hardware src/mitt_msgs \
  src/mitt_description src/mitt_control \
  --ignore-src --rosdistro humble -r -y

colcon --log-base log-hardware build \
  --build-base build-hardware --install-base install-hardware \
  --packages-up-to mitt_hardware \
  --cmake-args -DBUILD_TESTING=ON
source install-hardware/setup.bash

colcon --log-base log-hardware test \
  --build-base build-hardware --install-base install-hardware \
  --packages-select mitt_hardware \
  --event-handlers console_direct+
colcon test-result --test-result-base build-hardware/mitt_hardware --verbose
```

새 PC에서 `rosdep` 자체가 초기화되지 않았다면 먼저 관리자 권한으로 `sudo rosdep init`을 한 번 수행한 뒤 `rosdep update`를 실행한다. 실제 새 노트북은 [실차 통합 설명서](../../../docs/real-world-test-guide.md)의 설치 단계부터 따른다. 그 설명서는 agent와 센서도 설치하고 `build-real/install-real/log-real`을 사용한다. 위 `build-hardware`는 이 플러그인만 시험하는 별도 경로다. 의존성 설치나 build가 실패하면 이전 install을 source해 성공한 것으로 처리하지 않는다.

테스트는 **domain 173·localhost·시험 전용 Topic**에서 가상 `DbwStatus`를 사용한다. Gazebo, 물리 센서, micro-ROS agent, Teensy, 모터 전원이 필요 없다. 가상 packet은 플러그인의 변환·통신·오류 처리를 검증할 뿐 실제 encoder나 조향 응답을 검증하지 않는다. 같은 domain에서 같은 테스트를 여러 개 수동 병렬 실행하지 않는다. 실제 차량 domain 11/12/13으로 테스트를 옮기지 않는다.

2026-12-08에 E팀 계약을 위한 회귀 5개를 추가했다. 시작 시 bit 64 단독/command stale 동반 거부 2개, 실행 중 두 fault 조합의 정지 2개, ESTOP 중립 handshake → 운영자 AUTO → RC takeover → AUTO 복귀만으로 재개되지 않는 순서 1개다.
두 ROS 시험 peer의 command 구독도 실제 E firmware와 같은 best effort로 맞췄다. 이는 합성 상태를 통한 host 측 계약 검사이며 E firmware 자체나 물리 권한 회로의 시험이 아니다. 아래 11/30의 56 PASS에는 이번 추가 시험을 합산하지 않는다. 새 실행 결과는 해당 회차의 XML·로그로 판정한다.

위 명령은 이 패키지와 메시지·공식 URDF/controller 설정 등 시험 의존성을 빌드한다. 전체 실차 launch에 필요한 `mitt_bringup`, 센서 driver, agent까지 모두 준비됐다는 뜻은 아니다. xacro가 읽는 이 패키지의 `config/vehicles.yaml`을 수정했다면 **수정된 설정이 해당 install overlay에 설치되도록 다시 build하고 source**한다.

`test_controller_round_trip.py`는 실제 `ros2_control_node`, 공식 Ackermann controller와 joint-state broadcaster를 실행한다. 설치된 xacro가 미승인 firmware 기본값을 전달하는지 검사한 뒤 생성된 시험용 URDF에만 합성 firmware 승인·보정값·시험 Topic을 넣는다. 합성 해시는 시험 marker의 SHA-256이며 실제 image를 flash하거나 검증한 값이 아니다. 공유 `mitt_controllers.yaml`은 vehicle helper로 geometry를 적용해 사용한다. 직진·좌/우회전, 명령 수신 주기, 상위 reference timeout, status 중단 후 정지를 검사한다. `MRIDER_HARDWARE_REPORT_DIR`을 지정하면 JSON과 프로세스 로그를 남긴다. `test_mitt_system`에는 보정만 승인한 경우와 firmware 승인·해시의 누락/오류를 transport 생성 전에 거부하는 검사를 추가했다. 새 실행 수치·근거는 해당 회차 결과와 구분해 기록한다.

`test_teleop_contract.py`는 별도 headless 시험 2개다. 실제 공식 `teleop.launch.py`와 `twist_mux.launch.py`를 wall time으로 실행하고, 존재하지 않는 joy 장치 번호와 합성 `/joy`만 사용한다. 첫 시험은 F710 X-mode 기본 축·버튼·scale parameter, LB 입력의 전진/좌우 부호, enable 해제의 zero Twist, joystick의 navigation 대비 우선순위와 기본 RB turbo를 `/cmd_vel_joy`와 controller reference에서 검사한다. 두 번째는 `enable_turbo_button:=-1 scale_linear:=0.5 scale_linear_turbo:=0.5 scale_angular:=0.1`을 적용해 LB 입력과 RB 단독 비활성화를 검사한다. 실제 controller/plugin은 이 시험에서 시작하지 않으며, 앞의 왕복 시험과 연결 경계를 나누어 검증한다. 결과는 `MRIDER_HARDWARE_REPORT_DIR`의 `teleop-contract-default.json`과 `teleop-contract-bench.json`에 각각 남긴다.

공식 teleop 기본값에서는 **RB도 별도의 turbo enable**이며 LB와 함께 눌러야만 동작하는 설정이 아니다. full stick turbo는 **1.0 m/s**로 현재 plugin의 0.5 m/s 제한을 넘는다. **turbo yaw scale은 별도 기본값 1.0 rad/s**로, `scale_angular:=0.1`만 지정해도 RB의 회전 요청은 줄어들지 않는다. 공유 launch에는 turbo yaw argument가 없으므로 제한된 bench profile은 `enable_turbo_button:=-1`로 RB를 비활성화한다. 이 profile도 모든 속도·yaw 조합의 Ackermann 곡률이 가능함을 보장하지는 않으며 plugin의 기하 검사는 유지한다. 시험 통과는 실차 운용 허가가 아니다. 실제 F710의 X/D 모드·USB 장치·축/버튼 번호는 실물 `/joy`에서 별도 확인하고, 소프트웨어 deadman 검사를 RC override·E-stop·실제 제동의 근거로 대신하지 않는다.

ROS callback은 별도 executor에서 처리하며 `read/write`에서 네트워크 응답을 기다리지 않는다. 다만 일반 ROS publisher와 mutex를 사용하는 구현이므로 hard real-time이나 실차 최악 지연 상한을 보장하는 결과는 아니다. 부하·지연·주기 측정을 별도로 수행한다.

**Humble 오류 상태 확인:** 이번 설치의 ros2_control 2.54.2는 hardware `read/write`가 ERROR를 반환하면 hardware를 오류 처리하고 interface를 사용 불가로 만들지만, controller 목록의 `active`가 자동으로 해제되는 것은 아니다. 따라서 목록의 단어만으로 정지 여부를 판정하지 않는다. 시험은 hardware 상태·interface 사용 가능 여부·최종 명령을 확인하고, feedback이 돌아와도 자동 주행 재개가 없는지 검사한다. 복구 시에는 원인 해소 후 controller를 정리하고 hardware를 재구성하거나 bringup을 정상 종료 후 다시 시작한다. [해당 버전 ControllerManager](https://github.com/ros-controls/ros2_control/blob/2.54.2/controller_manager/src/controller_manager.cpp), [System 오류 처리](https://github.com/ros-controls/ros2_control/blob/2.54.2/hardware_interface/src/system.cpp).

## 7. 실차 적용 전 확인과 실행 경로

현재 firmware 승인과 보정 승인이 모두 `false`이므로 기존 `real.launch.py`를 사용해도 플러그인이 초기화를 거부한다. package가 설치되면 launch의 “mitt_hardware 없음” 검사 자체는 통과할 수 있지만, 이것이 주행 준비 완료라는 뜻은 아니다. agent나 센서 프로세스가 실행되는 것과 hardware/controller 활성화는 구분한다.

실차 사용 전에는 다음 근거가 필요하다.

| 단계 | 기록할 근거 | 통과 확인 |
|---|---|---|
| 실제 flash image | E/C 인계 commit·build flags·보드·업로드 산출물 SHA-256·flash 기록 | bench 우회가 없는 주행 적합 image인지 확인. status만으로 자동 판별 불가 |
| geometry·조향 기준 | 차량 번호, 측정값, `center/left/right`와 firmware command/status 합의 | 좌우 조향 부호·내외륜 관계·기계 한계 확인 |
| encoder | rollout 원자료와 `meters_per_tick` | 직진 거리 scale·부호·재부팅 시 처리 확인 |
| 통신 bench | command/status bag, 시계 동기와 주기·지연 | ≥50 Hz 목표, timestamp·mode·fault 의미, 누락 시 거부 |
| 안전 bench | E-stop·RC override·firmware watchdog 시험 기록 | 노트북/제어 SW 중단과 독립된 실제 정지 |
| 구동 응답 | 목표/실측 조향과 속도, 제동·회전 반경 | 단위·부호뿐 아니라 응답·지연·실제 제약 확인 |

실제 flash 확인 근거와 함께 `firmware_drive_verified`·`firmware_build_sha256`을 기록하고, 보정값 근거와 함께 별도로 `calibration_verified`를 변경한다. 단순히 launch 오류를 없애려고 승인값을 바꾸지 않는다. 자세한 순서와 안전 조건은 [실차 통합 설명서](../../../docs/real-world-test-guide.md)와 [공식 bench 절차](../../../docs/build/06-bench-test.md)를 따른다.

다음은 **위 firmware 확인·보정·bench 근거가 준비된 후** 공식 차량 1을 bringup하는 경로다. launch는 controller/plugin 활성화를 시도하며, 승인된 설정에서는 **중립 DBW 명령을 발행할 수 있고 조향 모터가 중앙으로 움직일 수 있다.** 관찰만 하는 명령으로 취급하지 않는다. 실차 담당자가 차량 주변과 물리 안전장치를 확인하고 바퀴를 띄운 단계부터 수행한다.

```bash
# 실차 통합 설명서에서 설치·빌드·장치·flash 확인·보정을 준비한 후
source ~/.config/mrider/vehicle1.bash
printenv ROS_DOMAIN_ID ROS_LOCALHOST_ONLY
# 순서대로 기대값: 11, 0. 다르면 launch 전에 환경을 수정한다.
ros2 launch mitt_bringup real.launch.py vehicle:=1 \
  dbw_port:="$DBW_PORT" lidar_port:="$LIDAR_PORT" \
  camera_device:="$CAMERA_DEVICE" camera_info_url:="$CAMERA_INFO_URL"
```

위 예제는 아직 독립 agent/센서 driver가 실행되지 않은 경우다. 이미 agent가 있으면 `agent:=false`, 독립 센서 driver를 유지하면 해당 `lidar:=false`/`camera:=false`로 중복을 막는다. 설치 경로가 `install-docker` 등이라면 실제 빌드한 전체 스택의 경로를 source하며, `setup_env.sh` 이후 최종 overlay를 읽는다. 현재 공식 LiDAR 설정의 적용 가능성도 사용하는 **RPLiDAR A2M4-R2**에 맞춰 별도로 확인해야 한다. 플러그인 구현은 LiDAR driver나 카메라 보정을 검증하지 않는다.

실차 vehicle 1은 **domain 11·`ROS_LOCALHOST_ONLY=0`**이다. micro-ROS agent를 포함한 실제 구성의 discovery를 확인하고, 다른 차량의 domain과 섞지 않는다. 6절의 합성 시험은 **domain 173·`ROS_LOCALHOST_ONLY=1`**을 유지한다. 두 환경을 같은 터미널에 섞어 사용하지 않는다.

다른 터미널도 같은 ROS·overlay·차량 환경을 source한 뒤 조회한다.

```bash
ros2 control list_hardware_interfaces
ros2 control list_controllers
ros2 topic info /mitt/dbw/command --verbose
ros2 topic info /mitt/dbw/status --verbose
ros2 topic hz /mitt/dbw/status
```

`hz`는 끝날 때 Ctrl+C로 해당 조회 명령만 종료한다. interface가 나열되는 것, controller가 active인 것, 실제 피드백이 정상인 것, 주행이 안전한 것은 각각 별도 검증 항목이다.

## 8. 검증 기록

아래 표는 **2026-11-30 실행 당시의 기록**이다. 이후 firmware gate와 회귀 추가분의 결과를 이 표에 합산하지 않는다. 기존 자율주행 패키지의 “282개 회귀 통과”를 이 플러그인의 시험 결과로 재사용하지 않는다.

| 검증 | 환경·근거 | 결과 |
|---|---|---|
| Humble build | 기존 `ros2_humble` 안의 별도 `/tmp/mitt-hardware-20261130`, C++17·`-Werror` | PASS |
| 변환 핵심 단위 시험 | `test_dbw_core`: 직진·좌우회전·기준각·ticks·제한·비정상 입력 | **28/28 PASS** |
| pluginlib·ROS 전송·lifecycle 시험 | `test_mitt_system`, domain 173·localhost | **27/27 PASS** |
| 공식 controller 왕복 통합 | 실제 controller manager·Ackermann·JSB + 가상 DBW | **1/1 PASS**, 관측 명령 **100.020 Hz** |
| URDF/설정 연결 | 공식 xacro sim/real 관절 6개·명령 4개·상태 10개 동일, vehicle 1 측정값과 미확정 실차 보정 유지 | PASS |
| 실제 micro-ROS/Teensy | 장치·firmware·보정 필요 | 미실행 |
| 실차 조향·구동·정지·E-stop | 실차 bench와 운영자 확인 필요 | 미실행 |

실행 기록에는 checkout commit/변경 상태, ROS 환경, 명령, 테스트 수·실패·오류·skip, 결과 파일을 함께 남긴다. 소프트웨어 시험 통과와 실차 적용 승인·측정 결과를 구분한다.

11/30 테스트 합계는 **56개, 실패 0·오류 0·skip 0**이다. CTest wrapper 3개를 여기에 더하지 않는다. 통합 시험은 0.15 m/s, yaw rate 0/±0.03 rad/s 요청에서 DBW 속도 0.15 m/s와 조향 0/±0.106199 rad를 확인했다. reference timeout과 status 중단 시 중립, 하드웨어 unconfigured·interface 사용 불가, 정상 feedback 복귀만으로 이동하지 않는 것도 통과했다. 주기 수치는 이 소프트웨어 실행의 짧은 관측 구간 결과이며 실차 timing 보증이 아니다.

근거: [집계·소스 해시](../../../docs/build/evidence/mitt-hardware-2026-11-30/run-01/summary.json), [controller 왕복 결과](../../../docs/build/evidence/mitt-hardware-2026-11-30/run-01/controller-round-trip.json), [URDF 계약](../../../docs/build/evidence/mitt-hardware-2026-11-30/run-01/urdf-contract.json), [시행착오 기록](../../../docs/experiment-log.md#e40-mitt-hardware).

## 9. 파일별 책임과 참고 자료

```text
mitt_hardware/
├── CMakeLists.txt                # C++17 library·plugin export·자동 시험
├── package.xml                   # ament/ROS 의존성
├── mitt_hardware.xml             # pluginlib 이름과 C++ 타입 연결
├── config/vehicles.yaml          # firmware 확인·실차 보정값·운영 한계
├── include/mitt_hardware/
│   ├── dbw_core.hpp              # ROS와 분리한 변환·피드백 API
│   └── mitt_system.hpp           # SystemInterface lifecycle·통신 선언
├── src/
│   ├── dbw_core.cpp              # Ackermann 변환·ticks·유효성 검사
│   └── mitt_system.cpp           # ROS 메시지·interface·권한·오류 처리
├── test/
│   ├── test_dbw_core.cpp         # 계산·계약 단위 시험
│   ├── test_mitt_system.cpp      # pluginlib·가상 DBW 전송 시험
│   ├── test_controller_round_trip.py # 실제 공식 controller와 왕복 시험
│   └── test_teleop_contract.py    # 합성 Joy와 공식 teleop/mux 입출력 시험
└── README.md
```

- [ROS 2 Humble: Writing a Hardware Component](https://control.ros.org/humble/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html): SystemInterface lifecycle, interface export, pluginlib 등록의 공식 API 사용 절차.
- [교수님 DBW 설계](../../../docs/design/dbw.md), [software ADR-SW3·SW4](../../../docs/design/software.md): 실제 어댑터의 신규 구현 책임과 sim/real 공통 스택 원칙.
- [공식 차량 보정 절차](../../../docs/design/calibration.md), [차량 1 측정값](../mitt_description/config/vehicles/vehicle1.yaml).
- 이 패키지는 공식 인터페이스를 구현한 팀 코드이며, Nav2·ros2_control·micro-ROS·Teensy firmware 전체를 새로 개발했다는 뜻이 아니다.
- 구현·테스트·문서 작성에 Codex를 보조 도구로 사용했다. 제출자는 소스와 실제 시험 근거를 검토하고 동작·한계를 설명해야 한다.

## 10. 2026-12-08 통합 재검증

팀 main `aed917f`와 upstream `033fefa`를 반영한 Humble 격리 작업공간에서 **63개 통과**했다.
core 28 + plugin 32 + 공식 controller 왕복 1 + 합성 Joy default/bench 2이며 실패·skip은 없다.
Humble discovery API를 잘못 사용한 최초 teleop 시험 실패와 수정 후 결과를 함께 보존했다.
[이번 집계·소스 해시](../../../docs/build/evidence/stack-sync-2026-12-08/run-01/summary.json),
[시행착오 E44](../../../docs/experiment-log.md#e44-upstream-sensor-f710).
이는 실제 F710 USB·RC takeover·Teensy·차량 시험이 아니다. 기존 11/30의 56개 결과와 구분한다.

## 11. 2026-12-10 firmware 변경 대응

팀 main `fe5c6ee`를 통합하고 실제 flash 확인 조건·해시 형식 검증을 추가했다.
기존 ROS 시험 fixture에 합성 승인값을 명시하고 거부 11개·허용 1개를 추가했으나,
**이번 소스의 Humble C++/ROS 시험과 새 노트북 빌드는 아직 미실행**이다. 앞선 63 PASS를 이번 변경 결과로 해석하지 않는다.
호스트에서는 환경·clone 보호·bench 분석 42개가 통과했다.
[이번 검증 범위](../../../docs/build/evidence/firmware-sync-2026-12-10/run-01/summary.json),
[새 노트북 재현 절차](../../../docs/real-world-test-guide.md#software-test)를 따른다.
