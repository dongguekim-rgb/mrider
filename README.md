# MRider — 팀 W·S 실차 통합

**2026-12-08 기준.** 현재 작업은 교수님 제공 **SLAM·Nav2 → twist_mux → Ackermann controller → ros2_control**에
팀 `mitt_hardware/MittSystem`을 연결하는 실차 통합입니다. 차량은 **vehicle 1 / domain 11**, 새 노트북은 **Ubuntu 22.04 LTS / ROS 2 Humble**입니다.

## 실차 통합과 Merge 3 잔여 검증

먼저 [**최신 현장 체크리스트**](docs/merge3-2026-12-07.md)를 읽으세요.
목표는 **실제 Teensy의 명령·측정 피드백 연결과 sim/real의 공통 controller 구성 확인**입니다.

| 순서 | 필요한 설명서 |
|---|---|
| 1. 새 노트북 설치·소스 전달·colcon build/test | [설치 설명서](docs/new-pc-setup.md) |
| 2. 현장 준비·E/C 인계·Merge 3 확인·증거 제출 | [Merge 3·F710 체크리스트](docs/merge3-2026-12-07.md) |
| 3. 센서·agent·보정·bench·수동 주행·후속 Navigation | [실차 연결·검증](docs/real-world-test-guide.md) |
| 4. 메시지·권한·Teensy 통신 | [Teensy 계약](docs/teensy-ros2-integration.md), [hardware 구현·시험](ros2_ws/src/mitt_hardware/README.md) |
| 5. A2M4-R2와 본네트 장착·TF 검사 | [LiDAR 설명서](docs/rplidar-a2-setup.md) |
| 6. 결과 기록 | [실환경 기록 양식](docs/real-world-validation-template.md), [실험 기록](docs/experiment-log.md) |

## 최신 반영과 남은 검증

팀 `main`의 `aed917f`와 교수님 `main`의 `033fefa`를 통합했습니다. 초기형 A2용 `sllidar_ros2`와
센서 단독 `sensors.launch.py`, F710 X모드 teleop 인자가 포함됩니다. 기존 노트북도 새 드라이버를 준비하고
다시 build/source해야 하며 [설치 설명서](docs/new-pc-setup.md)의 업데이트 절차를 따릅니다.


- **이번 검증:** 12/08 Humble 9개 패키지 빌드, hardware·합성 F710 **63개 통과**, bringup **44개 통과·skip 3·기존 xfail 1**, clone 보호 시험 **7개 통과**. [원본 증거](docs/build/evidence/stack-sync-2026-12-08/run-01/summary.json).
- **F710:** 제한된 bench profile은 RB turbo를 끕니다. 일반 yaw scale이 turbo yaw까지 제한하지 않음을 시험으로 확인했습니다. [설정·실차 검증](docs/real-world-test-guide.md).
- **실차:** 실제 Teensy 송수신·조향·구동·정지 시험은 아직 NOT RUN입니다. E팀 `electrical/firmware`의 `f89ed8e`에 DBW 구현이 있으며 실제 flash·보정·현장 수행 결과는 E팀과 확인합니다.
- **보정:** 조향 기준·`meters_per_tick`이 미확정이며 `calibration_verified: false`입니다. 검증 없이 활성화하지 않습니다.
- **LiDAR:** 앞바퀴 조향축 부근 본네트 장착 예정입니다. URDF에는 기존 마스트 위치가 남아 있어 실측 TF 반영 전 SLAM/AMCL/Nav2 실차 시험을 진행하지 않습니다.
- **후속 주행:** plugin 초기 0.5 m/s·전진 제한과 Nav2 기본 0.6 m/s·후진 허용의 일치가 필요합니다. 지도 작성·Nav2 목표 주행은 Merge 4 범위입니다.

[현재 입출력 구조](docs/architecture.md) · [폴더 구조](docs/folder-tree.md) · [팀 역할·공통 인터페이스 규칙](.github/README.md).
기존 platinum 컨테이너는 [환경 구분 안내](docs/existing-humble-container.md), 공식 Gazebo twin은 교수님의 [실행 문서](docs/run-the-twin.md)를 따릅니다.

## 문서 정리 범위

팀이 추가한 과거 2D 시뮬레이션·인지 설명서 10개를 2026-12-06에 정리했습니다.
기존 코드와 `docs/build/evidence/`의 로그·XML·영상은 보존했습니다. 과거 시뮬레이션 결과는 실차 성공의 근거로 합산하지 않습니다.
교수님 수업·설계·build·공식 twin 문서와 팀 규칙은 보존하며, [실험 기록](docs/experiment-log.md)에 정리 근거를 남겼습니다.

## 교수님 원본 플랫폼 소개

아래 원본 본문은 그대로 보존합니다. 플랫폼의 마스트 배치·추정값은 위 차량 1의 실측·장착 계획과 구분합니다.

<p align="center">
  <img src="docs/images/mrider-small.png" alt="MRider">
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  <img src="docs/images/mitt-small.png" alt="MITT">
</p>

<p align="center">
  📖 <strong>Documentation site: <a href="https://jrkwon.github.io/mrider/">jrkwon.github.io/mrider</a></strong>
</p>

**MRider** converts a kids ride-on, remote-controllable electric vehicle into a self-driving-ready car with a full **Drive-By-Wire (DBW)** system. The vehicle's nickname is **MITT** (Michigan Intelligent Transportation Tech), inspired by KITT from *Knight Rider*.

MRider is a **research and education platform**: rigorous enough for autonomous-driving research (mapping, navigation, end-to-end learning), documented well enough — [RoboRacer](https://roboracer.ai/)-style — for courses and external replication. It is the fourth generation of a platform line: [AVCS Kit](https://ieeexplore.ieee.org/document/8095696) (2017) → [Ridon Vehicle](https://www.mdpi.com/1996-1073/14/23/8039) (2021) → [OSCAR](https://github.com/bimilab/project-oscar/tree/devel_mrover) (2022) → [B-MROVER](https://github.com/jrkwon/mrover), whose validated ROS 2 stack MRider reuses.

> **Status:** design complete and consensus-reviewed. The **digital twin runs end to end** —
> Gazebo Harmonic, `slam_toolbox` mapping, Nav2 reaching goals ([run the twin](docs/run-the-twin.md)).
> Hardware sourcing is underway ([order log](docs/order-log.md)). Taught as
> [자율주행미들웨어응용](docs/course/syllabus.md), Fall 2026.

## System at a Glance

| Subsystem | Design |
|---|---|
| Chassis | **12 V single-seater** ride-on (Land Rover Defender class, 98 × 56 × 47 cm, ~10 kg), parent-remote, reversible conversion — [ADR D-R](docs/design/vehicle.md) |
| DBW | **Single Teensy 4.1 running micro-ROS** + Cytron MDDS30 in independent R/C mode — [ADR D3](docs/design/adr-dbw-architecture-review.md) |
| Steering | **Load-side absolute angle sensor** on the kingpin axis, ≥200 Hz position loop **on the Teensy**; ±22.5° travel, R_min 1.52 m — [ADR B / ADR E](docs/design/dbw.md) |
| Odometry | One quadrature encoder on one drive-motor shaft — **PPR must be measured, never inherited** (finding F7) — roll-out calibrated, fused with the IMU in an EKF — [ADR C](docs/design/dbw.md) |
| Sensors | Front camera + 2D LiDAR (minimum); BNO085-class IMU; GNSS/RTK as a growth path. The LiDAR scans 360° from the top of the mast; nothing sees below its scan plane |
| Compute | Onboard laptop (own battery) running ROS 2 Humble — SLAM, Nav2, and an end-to-end NN pipeline |
| Safety | Hardware E-stop, relay MUX (default = stock), hardware RC signal MUX, SBUS override — **three of the four work with the firmware dead** — plus failsafe matrix + FMEA |

Estimated cost: **~$725 Tier 1 / ~$910 both tiers**, contingency included (see [BOM](docs/design/bom.md); line items sum to $658 / $826).

## Documentation

### Design

| Document | Contents |
|---|---|
| [docs/design/overview.md](docs/design/overview.md) | Project goals, requirements, and resolved design decisions |
| [docs/design/architecture.md](docs/design/architecture.md) | System architecture, command/feedback flows, power tree, timing contract |
| [docs/design/vehicle.md](docs/design/vehicle.md) | Chassis selection criteria, candidate models, ADR D and its reversal to the 12 V single-seater |
| [docs/design/dbw.md](docs/design/dbw.md) | The core DBW design: steering smart-servo, throttle, encoders, interface contract |
| [docs/design/safety.md](docs/design/safety.md) | Failsafe matrix, authority arbitration, E-stop semantics, FMEA, bring-up protocol |
| [docs/design/sensors.md](docs/design/sensors.md) | Camera and LiDAR ADRs, IMU, GNSS/RTK path, mounting, laptop criteria |
| [docs/design/calibration.md](docs/design/calibration.md) | Steering, odometry, camera/LiDAR extrinsics, IMU, time-sync procedures |
| [docs/design/software.md](docs/design/software.md) | ROS 2 Humble stack, mrover reuse map, topic/TF contract, SLAM/Nav2/NN plan |
| [docs/design/bom.md](docs/design/bom.md) | Itemized bill of materials with minimum- and full-tier totals |

### Build & Learn (RoboRacer-style)

- **[Build guide](docs/build/index.md)** — BOM → mechanical → electrical → firmware → software → bench test → manual drive → autonomous.
- **[Learn curriculum](docs/learn/index.md)** — ROS 2 intro → DBW → safety → perception → SLAM → Nav2 → behavior cloning → capstone.

## Lineage & Related Work

**Previous work (documents):**
[Scaled-vehicle platform thesis (UM Deep Blue)](https://deepblue.lib.umich.edu/bitstreams/30717b2a-7c57-4604-95d6-ea3918857a89/download) ·
[Ridon Vehicle, *Energies* 2021](https://www.mdpi.com/1996-1073/14/23/8039) ·
[AVCS Kit, IEEE AFRICON 2017](https://ieeexplore.ieee.org/document/8095696)

**Previous work (code):**
[jrkwon/mrover](https://github.com/jrkwon/mrover) ·
[bimilab/project-oscar (devel_mrover)](https://github.com/bimilab/project-oscar/tree/devel_mrover)

**Similar work:**
[SKKUAutoLab/autolab_kingocar](https://github.com/SKKUAutoLab/autolab_kingocar) ·
[SKKUAutoLab/H-Mobility-Autonomous-Advanced-Course](https://github.com/SKKUAutoLab/H-Mobility-Autonomous-Advanced-Course) ·
[RoboRacer (F1TENTH)](https://roboracer.ai/)

---

Bio-Inspired Machine Intelligence Lab (BIMI), University of Michigan-Dearborn
