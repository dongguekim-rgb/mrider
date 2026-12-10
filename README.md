# MRider — 팀 W·S 실차 통합

**2026-12-10 기준. 새 노트북의 네이티브 Ubuntu 22.04 환경을 사용합니다.** 현재 작업은 교수님 제공 **SLAM·Nav2 → twist_mux → Ackermann controller → ros2_control**에
팀 `mitt_hardware/MittSystem`을 연결하는 실차 통합입니다. 차량은 **vehicle 1 / domain 11**, 새 노트북은 **Ubuntu 22.04 LTS / ROS 2 Humble**입니다.

## 실차 설치·실행·검증

**[실차 통합 설명서 하나](docs/real-world-test-guide.md)를 1단계부터 순서대로 진행하세요.**
2026-12-10에 새 노트북 설치·colcon build/test부터 센서·보정·F710·SLAM·Nav2·결과 기록까지 통합했습니다.
목표는 **실제 Teensy의 명령·측정 피드백 연결과 sim/real의 공통 controller 구성 확인**입니다.

설치·실차 검증 후에는 **`ros2 launch mitt_bringup mapping.launch.py vehicle:=1` 한 번으로**
차량 연결·센서·EKF·SLAM·RViz를 시작합니다. `mitt_hardware`는 통신·변환을, 이 통합 launch는 프로세스 기동을 담당합니다.
장치 경로·source·기존 프로세스 정리와 검증은 [13단계](docs/real-world-test-guide.md#mapping)를 따릅니다.
새 launch를 받으면 6·7단계의 재빌드·기능 시험이 필요하며, 현재 새 노트북에서의 실행 검증은 미완료입니다.

| 용도 | 문서 |
|---|---|
| 순서대로 실행할 기준 문서 | [설치부터 실차 주행·검증까지](docs/real-world-test-guide.md) |
| 메시지·권한·Teensy 구현 상세 | [Teensy 계약](docs/teensy-ros2-integration.md), [hardware 구현·시험](ros2_ws/src/mitt_hardware/README.md) |
| 센서 선택·장착 근거 | [LiDAR 설명서](docs/rplidar-a2-setup.md) |
| 기록 형식·기존 결과 참고 | [실환경 기록 양식](docs/real-world-validation-template.md), [실험 기록](docs/experiment-log.md) |

## 최신 반영과 남은 검증

팀 `main` **`fe5c6ee`**의 Teensy firmware·`mitt_bench`·실차 DDS 환경 변경을 통합했습니다.
새 노트북에서는 [통합 설명서의 소스 전달·빌드 절차](docs/real-world-test-guide.md#source-transfer)에 따라
최신 소스를 받고 **10개 패키지를 `colcon build/test`**합니다. 이전 PC의 build/install은 가져오지 않습니다.

- **firmware:** 현재 flash 빌드는 미확인입니다. 저장소의 `vehicle1` 기본 빌드는 RC·E-stop 감지 우회 등이 있는 벤치용입니다. 확인 전에는 agent·센서·상태 기록까지만 진행합니다.
- **하드웨어 연결:** 주행용 flash 확인과 바이너리 해시가 없으면 `MittSystem`이 명령 발행 전에 초기화를 거부합니다. 설정값은 운영자 증빙이며 MCU 자동 인증 기능은 아닙니다.
- **통신:** 실차 `setup_env.sh`는 domain 11·`ROS_LOCALHOST_ONLY=0`, 합성 시험은 domain 173·localhost 1입니다.
- **firmware 대응 당시 호스트 검증:** 환경 13개·driver clone 보호 7개·bench 분석 22개, **총 42개 통과**. 새 노트북의 Humble 빌드·ROS 통합 시험은 미실행입니다. [이번 검증 범위](docs/build/evidence/firmware-sync-2026-12-10/run-01/summary.json).
- **과거 검증:** 12/08의 Humble 9개 패키지 빌드·hardware 63개·bringup 44개 통과는 당시 소스 결과입니다. 이번 변경의 빌드 통과로 재사용하지 않습니다. [과거 원본 증거](docs/build/evidence/stack-sync-2026-12-08/run-01/summary.json).
- **실차:** `/mitt/dbw/status` 조향값 관측은 사용자 보고로 확인했습니다. 실제 flash·보정·정지·주행의 검증 기록은 추가로 필요합니다.
- **보정·센서:** 조향 기준·`meters_per_tick`이 미확정이고 본네트 LiDAR 실측 TF가 아직 반영되지 않았습니다. SLAM/AMCL/Nav2 전에 확인합니다.
- **후속 주행:** plugin의 0.5 m/s·전진 제한과 Nav2의 0.6 m/s·후진 허용을 맞춰야 합니다. 현장 순서는 통합 설명서 11–14단계를 따릅니다.

[현재 입출력 구조](docs/architecture.md) · [폴더 구조](docs/folder-tree.md) · [팀 역할·공통 인터페이스 규칙](.github/README.md).
공식 Gazebo twin이 필요할 때는 교수님의 [실행 문서](docs/run-the-twin.md)를 참고합니다. 새 노트북의 실차 설치에는 Docker가 필요하지 않습니다.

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
