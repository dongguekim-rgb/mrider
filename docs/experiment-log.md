# 실차 통합·검증 시행착오 기록

현재 정리 기준: **2026-12-10 KST**. 중요한 실패·수정·재검증을 누적하고, 실제 결과가 없으면 NOT RUN으로 남긴다.
[실차 설명서](real-world-test-guide.md), [hardware 시험 근거](../ros2_ws/src/mitt_hardware/README.md)를 함께 본다.
원본 로그·XML·측정값·영상은 `docs/build/evidence/`에 보존한다.

## 현재 판정

- 통합 지도 작성 `mapping.launch.py`를 추가했다(E46). 정적 검사는 통과했으며 새 Humble 기능 시험 15개와 실제 통합 기동은 NOT RUN이다.
- 2026-12-10 최신 main firmware 반영 후 호스트 시험 42개 PASS. 새 노트북 네이티브 Humble 빌드·ROS 통합 시험은 NOT RUN이다(E45). 실제 flash는 미확인이고 status 조향 관측은 사용자 보고로만 확인했다.
- 2026-12-08 hardware/합성 F710 63개 통과, 공식 bringup 44개 통과·미측정 skip 3·기존 xfail 1. 자세한 결과는 E44. 11/30의 56개와 별도 실행이다. 실제 Teensy·구동·정지 시험은 NOT RUN.
- 보정은 미확정 상태를 유지한다. 본네트 LiDAR의 실제 TF도 아직 적용되지 않았다.
- 현장에서는 실측·firmware·최종 명령과 물리 반응을 확인한다. 이전 통과 수치를 오늘 또는 내일의 결과로 복사하지 않는다.

<a id="current-validation"></a>
## 과거 팀 2D 시뮬레이션 기록

이전 282개 회귀와 E01~E39는 별도 2D 센서 구현의 역사다. 공식 twin 또는 실차 합격으로 합산하지 않는다.
[당시 전체 기록](https://github.com/dongguekim-rgb/mrider/blob/63df89d23dba2531770f66c3b7828c9b8288d5c6/docs/experiment-log.md)과
[최종 집계](build/evidence/registration-recovery-2026-11-27/final-summary.json),
[녹화 영상](build/evidence/sensor-navigation-video-2026-11-27/run-01/rviz-navigation.mp4)은 보존한다.
정리 전 작업 트리의 문서 원본도 저장소 밖 백업에 남겼다(E43).

## 새 기록 양식

```text
ID / 날짜(KST) / 제목:
환경·차량·firmware·소스 버전:
증상과 실제 측정값:
원인 가설 / 확인한 원인:
수정 내용:
재검증 명령·결과(PASS/FAIL/NOT RUN):
원본 증거 위치:
남은 항목·담당·다음 확인 시점:
```

<a id="e40-mitt-hardware"></a>
## E40 / 2026-11-30 / 공식 제어 스택의 실차 DBW 플러그인

- **방향:** 교수님 제공 SLAM·Nav2·twist_mux·Ackermann controller를 공통 스택으로 사용하고, W는 `mitt_hardware/MittSystem`으로 실제 DBW 계약을 연결한다. 이전 2D 센서 주행의 282개 결과는 이번 시험과 별도다.
- **환경·범위:** 기존 `ros2_humble` 컨테이너, Ubuntu 22.04·Humble, ros2_control 2.54.2, Ackermann controller 2.54.0. `/tmp/mitt-hardware-20261130`에 공식 메시지/설정과 새 패키지만 복사하여 빌드했다. 기존 컨테이너 checkout·개인 Lab·실행 중인 주행을 덮어쓰거나 재시작하지 않았다. ROS domain 173·localhost·`/mitt_hardware_test/*`의 합성 DBW만 사용했다.
- **구현:** 명령 4개·상태 10개를 export하고, 좌우 Ackermann 각도/바퀴 rad/s ↔ 단일 DBW 조향각/m/s를 변환한다. tick 기반 후륜 위치, 실측 조향 피드백, 표시용 수동 전륜 회전 추정을 구분한다. 시간·숫자·곡률·속도·fault·권한·encoder 불연속 검사와 정지 latch를 포함한다. 실차 조향 기준·m/tick은 미확정으로 남겨 `calibration_verified=false`에서 초기화를 거부한다.
- **초기 빌드 시행착오:** 생성된 ROS 메시지의 explicit 기본 생성자 초기화와 gtest 매크로 안 initializer-list 쉼표가 `-Werror` 빌드에서 실패했다. 명시적 멤버 초기화와 독립된 테스트 이름 생성 함수로 수정하고 재빌드했다.
- **코드 검토 보완:** 두 read 사이의 fault→정상, AUTO→MANUAL→AUTO를 최신 packet이 덮지 않도록 callback에서 오류를 유지했다. executor의 cancel-before-spin 경쟁은 종료 flag와 timeout이 있는 `spin_once`로 제거했다. write 직전 새 feedback도 검사하고, inactive 상태의 과거 속도는 NaN으로 표시한다. 관련 회귀 시험을 추가했다.
- **첫 controller 통합 실패:** 직진·좌/우회전·약 100 Hz·reference timeout·status 중단 후 중립은 확인했지만 “controller가 자동 inactive가 된다”는 단언이 실패했다. 설치 버전과 동일한 공식 소스를 확인한 결과 Humble 2.54.2의 ControllerManager는 hardware 실패 목록을 사용해 controller를 자동 deactivate하지 않는다. 실패를 정상으로 숨기지 않고 판정 대상을 **hardware unconfigured·interface 사용 불가·이동 명령 차단·feedback 복귀 후에도 재개하지 않음**으로 명확히 했다. [첫 실패 기록](build/evidence/mitt-hardware-2026-11-30/run-01/initial-controller-failure/controller-round-trip.json), [첫 로그](build/evidence/mitt-hardware-2026-11-30/run-01/initial-controller-failure/test-run.log).
- **최종 실제 결과:** Humble 빌드 PASS. 핵심 28개 + pluginlib/ROS/lifecycle 27개 + 공식 controller 왕복 1개 = **56개 통과, 실패·오류·skip 0**. 별도 URDF 계약 검사도 PASS. CTest wrapper 3개는 테스트 수에 더하지 않는다.
- **통합 측정:** 속도 0.15 m/s, yaw rate 0/±0.03 rad/s를 보내 DBW 속도 약 0.150000006 m/s, 조향 0/±0.106198944 rad를 확인했다. 관측 명령 주기 **100.019764 Hz**. status 단절 후 hardware는 unconfigured, command 4개/state 10개 사용 불가였고, controller 목록은 active로 남았다. 새 feedback·이동 reference가 돌아와도 nonzero 출력 재개는 없었다.
- **재현:** [패키지 빌드·시험 절차](../ros2_ws/src/mitt_hardware/README.md#6-하드웨어-없이-빌드시험)의 `colcon build`, `colcon test`, `colcon test-result`를 사용한다. 실제 시험 명령·환경·소스 해시는 [집계](build/evidence/mitt-hardware-2026-11-30/run-01/summary.json), 원본 결과는 [XML/JSON 폴더](build/evidence/mitt-hardware-2026-11-30/run-01/)에 보존했다.
- **남은 검증:** 실제 micro-ROS·Teensy·물리 조향·제동·E-stop·부하 지연은 미실행이다. 현재 0.5 m/s/전진 전용 bench 제한과 공식 Nav2의 0.6 m/s/후진 허용 구성을 실차 검증 범위에 맞춰 합의해야 한다. 전체 Nav2 실차 자율주행 완료나 물리 timing 보장을 주장하지 않는다.
- **개발 보조:** Codex로 구현·테스트·문서 작성을 보조했다. 근거는 위 실행 결과와 소스이며, 실차 보정값을 임의로 생성하지 않았다.

<a id="e41-real-laptop"></a>
## E41 / 2026-12-03 / 새 Ubuntu 22.04 노트북 실차 설치·인계 절차

- **문제:** 기존 새 PC 문서는 커스텀 2D 시뮬레이션 중심이었고, 로컬에만 있는 `mitt_hardware`는 원격 clone으로 전달되지 않았다. 센서 문서의 `laser` frame·예전 overlay와 공식 실차의 `laser_link`·새 빌드 경로도 달랐다.
- **변경:** [설치 설명서](new-pc-setup.md)를 native Humble·고정 micro-ROS agent·공식 실차 8개 패키지의 `build-real/install-real/log-real` 기준으로 정리했다. [실차 설명서](real-world-test-guide.md)에 센서 단독/카메라 보정, 통신, 보정 후 bench, 물리 RC 지도 작성, SLAM→AMCL, 조건부 Nav2 실행과 회차별 검증을 추가했다. A2·Teensy·hardware README의 경로를 함께 맞췄다.
- **발견한 경계:** 기본 joystick과 Nav2의 속도·후진·곡률 요청은 plugin 초기 운용 제한과 자동으로 일치하지 않는다. plugin의 fault latch는 Nav2 goal 취소와 다르다. 공식 실차 costmap은 `/scan`을 사용하며, 기존 커스텀 카메라 게이트가 자동 연결되는 것은 아니다. 실제 보정이나 센서 상실 시험을 생략하지 않는다.
- **문서 검증:** 변경 문서 6개에서 Bash 블록 **50개**, 로컬 링크 **119개**를 검사해 오류 0. 생성 사이트의 heading anchor **6006개 / 86 pages**도 오류 0. `git diff --check`와 차량 치수 검사 통과, vehicle 1은 4 measured 및 Nav2 2.21 m다. 56개 시험 근거에 기록된 코드·설정 12개 hash는 모두 현재와 일치하며, 이번 문서 작업에서 그 소프트웨어 시험을 다시 실행한 것은 아니다.
- **전체 저장소 검사와 구분:** `check_docs.sh` 전체는 통과하지 않았다. 첫 실행의 한국어 heading 링크는 고쳤고, 재실행은 기존 미추적 `current-autonomy-io.md`의 git revision timestamp 경고로 strict build가 중단됐다. 별도 `check_packages.py`도 미추적 hardware include/config를 원격 fresh clone이 받을 수 없다고 지적했다. 이 사실을 숨기기 위해 기존 파일이나 검사기를 변경하지 않았다.
- **인계:** 저장소 밖의 `mrider-real-laptop-2026-12-03.tar.gz`는 Git bundle + 현재 tracked patch + 새 파일과 SHA256 manifest로 전달한다. 기존 경로 덮어쓰기를 거부하는 복원기를 포함하며, 전달본의 복원·해시 검증 결과는 같은 전달 폴더의 `delivery-validation.json`에 기록한다. 별도 커밋 전까지 HEAD만으로 현재 소스 전체를 식별하지 않는다.
- **남은 검증:** 새 노트북 apt/agent build/8개 패키지 build, 실제 A2·카메라·Teensy·보정·E-stop·RC·주행은 아직 NOT RUN. 문서·소스 인계 검증을 실제 차량 합격으로 해석하지 않는다.

<a id="e42-bonnet-lidar"></a>
## E42 / 2026-12-03 / 차량 1 LiDAR 본네트 장착 계획과 기존 TF 불일치

- **새 정보:** 사용자가 A2M4-R2를 앞바퀴 조향축 부근의 본네트에 설치한다고 전달했다. 차체 고정 장착으로 해석하며, 센서 원점의 정확한 xyz/rpy는 아직 미측정이다.
- **확인한 불일치:** 공식 sensor xacro와 기존 vehicle1 URDF는 `base_link → mast_link → laser_link`를 사용한다. 현재 합성 pose는 **(0.23985, 0, 0.59) m / rpy=(0,0,0)**로, 새 본네트 위치가 아니다. base_link는 후륜축 중심의 지면 투영점이다. 전륜축 x=0.533 m만으로 LiDAR 원점을 정할 수 없다.
- **반영:** [A2 장착·보정 절차](rplidar-a2-setup.md#vehicle1-bonnet-mount)에 실측 항목, 차체/운전자 가림, scan plane·벽 표적·단일 TF 검증을 추가했다. README·새 노트북 설명서·실차 설명서에 **기존 마스트 TF가 남아 있으며 실차 SLAM 전 수정이 필요함**을 명시했다. 교수님 원본 설계 문서는 팀의 장착 확정 정보와 구분해 보존했다.
- **미적용 사항:** 독립 LiDAR pose key가 현재 공통 schema에 없고 실측도 없으므로 URDF·차량 측정 YAML에 임의 값을 쓰지 않았다. mast_height만 바꾸거나 중복 static TF로 덮는 방식도 적용하지 않았다. 실제 pose 확인 후 팀 공통 설정 방식에 맞춰 sim/real에 함께 적용해야 한다.
- **검증:** 변경 안내 문서 6개의 Bash 구문 **50개**, 로컬 링크 **125개** 오류 0, `git diff --check` 통과. 기존 증거 URDF의 두 fixed joint를 합성해 위 계산값을 확인했고 hardware 시험 근거의 코드·설정 hash 12개는 그대로다. 실제 센서·차량 검증은 NOT RUN이다.
- **인계:** 이전 소스 전달본은 보존하고 장착 계획을 명시한 `mrider-real-laptop-2026-12-03-v2.tar.gz`를 별도 전달 폴더에 생성한다. 소스 복원 결과는 v2의 `delivery-validation.json`, 장착 대조는 `lidar-mount-review.json`에 기록한다. v2도 새 실측 TF가 적용된 실행 모델은 아니다.
- **다음 통과 조건:** 본네트 실측 xyz/rpy·고정 상태 → 공통 URDF 반영 → 전후좌우 표적/가림/TF 검사 → 수동 mapping. 후방 가시성 확인 전 자율 후진을 허용하지 않는다. 센서 단독 수신·DBW 통신 검사는 분리해 진행할 수 있다.

<a id="e43-merge3-doc-cleanup"></a>
## E43 / 2026-12-06 / 팀 시뮬레이션 문서 정리와 12/07 현장 인계

- **요청:** 팀이 추가한 시뮬레이션 MD를 정리하고 실차 설명서와 내일 Merge 3 할 일을 정리한다. 교수님 원본 MD는 보존한다.
- **출처·보호:** 로컬 upstream `9f8e435`의 MD 83개를 대조했다. README 이외 원본 82개와 팀 규칙 `.github/README.md`는 파일 전체를 보존한다. 혼합 README는 교수님 원본 본문 5,366 bytes를 그대로 두고 팀 머리말만 정리했다.
- **정리:** 팀 전용 2D/GT 시뮬레이션·인지 MD 10개를 저장소 밖에 백업한 뒤 삭제했다. `architecture.md`·`folder-tree.md`·기존 컨테이너 안내는 현재 공식 실차 스택 기준으로 축약했다. 과거 E01~E39는 원본 백업·Git 이력·증거를 보존하고 현재 기록의 본문에서 분리했다. 코드·실측 기록·XML·영상은 삭제하지 않았다.
- **백업:** 호스트의 `/home3/mjk/mrider-document-backups/merge3-cleanup-2026-12-06-l00pu7vc/`에 정리 전 107개 파일과 원문 해시를 보존했다. `documents-before.tar.gz`, `manifest-before.json`, `cleanup-validation.json`으로 복구·대조할 수 있다.
- **현장 안내:** 당시 `merge3-2026-12-07.md`에 설치 여부 확인, E/C 인계, agent/status 단독 확인, 실측 보정·안전, 공식 controller 연결, twin 대조, 기록·종료를 정리했다. 실차 명령은 기존 검증 절차를 따르며 실제 차량 시험을 실행하지 않았다. 설치가 끝난 노트북은 동일 작업을 반복하지 않는다. **12/09 정리:** 별도 체크리스트 파일은 삭제하고 필요한 인계·대조·기록 설명은 [기존 실차 설명서](real-world-test-guide.md)에 통합했다.
- **검증:** 보호 MD 83개와 README 원본 본문 보존 확인. 코드·설정·증거 등 비MD 1,584개는 이전과 같은 해시다(mkdocs의 팀 메뉴 정리 제외). 팀 문서 Bash 57개 구문, 전체 잔존 MD 로컬 대상 1,959개, `git diff --check` 통과. MkDocs strict build와 생성 사이트 anchor 검사도 통과했다. 런타임 코드 변경이 없어 차량·주행 회귀 시험은 재실행하지 않았다.
- **남은 실차 조건:** E팀의 실제 DBW firmware/송수신 준비 상태, 조향 기준·m/tick 보정, 물리 안전 검증은 현장에서 확인해야 한다. 본네트 LiDAR pose는 미측정이며 기존 마스트 TF를 실차 mapping에 쓰지 않는다. 과거 56 PASS와 새 노트북/실차 결과를 구분한다.
- **전달:** `mrider-real-laptop-2026-12-06-merge3.tar.gz`는 이번 문서 정리본이다. 12/03 이후 실행 코드·차량 설정 변경은 없으며, 기존 노트북의 현장 수정·보정을 덮어쓰지 않는다. 실제 복원·해시 검사 결과는 전달 폴더의 `delivery-validation.json`에 남긴다.

<a id="e44-upstream-sensor-f710"></a>
## E44 / 2026-12-08 / 최신 센서·F710 통합과 DBW 계약 회귀

- **소스:** 팀 main `aed917f`, 교수님 main `033fefa`를 `sw/software-autonomy`에 병합했다. 기존 미커밋 작업은 `fb7dea5`에 보존하고, 원본 소스·patch·bundle은 저장소 밖 `mrider-document-backups/pre-update-2026-12-08-6g1qf1wy/`에 백업했다. 충돌은 `.gitignore`와 MkDocs 메뉴에서 양쪽 필요한 항목을 보존하여 해결했다. 교수님 MD는 최신 upstream 원문을 그대로 사용한다.
- **센서:** 팀 main의 `sensors.launch.py`·`sllidar_ros2` 고정 소스 `3430009`를 받았다. 초기 A2 firmware 1.20에서 기존 apt driver가 실패했다는 팀 PR #4 기록을 반영했다. 새 노트북은 native `install-real`, 공식/팀 8개 + LiDAR 1개를 빌드한다. 기존 보정·작업을 덮어쓰지 않는 갱신 절차와 driver clone 보호 도구를 추가했다.
- **F710:** 최신 Week 13의 X 모드·동글·mapping·deadman·RC takeover를 체크리스트에 반영했다. 합성 Joy로 공식 teleop와 mux를 실행한 결과 **RB는 독립 enable**, 기본 선형 turbo는 1.0 m/s, turbo yaw는 일반 yaw scale과 별도인 **1.0 rad/s**였다. 제한된 bench 예제는 `enable_turbo_button:=-1`로 RB를 끈다. 이것만으로 저속 고곡률·후진 처리나 실제 정지가 검증되지는 않는다.
- **E팀 계약:** `origin/electrical/firmware`의 `f89ed8e`에 실제 DBW 구현이 있으나 이 브랜치에 합치거나 flash하지 않았다. best-effort command 수신/QoS, stale+E-stop bit64, ESTOP→AUTO→RC→AUTO의 fault 유지 회귀를 보강했다. E팀 임시 `cmd_vel_to_dbw`는 공식 controller/plugin을 우회하므로 `MittSystem`과 병행하지 않는다. 실측 조향 기준과 tick 거리 보정은 여전히 미확정이다.
- **실행 환경:** 기존 Humble 컨테이너의 `/tmp/mrider-sync-20261208` 별도 소스·build/install, ROS domain173·localhost. 기존 컨테이너 checkout·Lab·RViz를 변경하거나 재시작하지 않았다. 실제 차량·센서·agent는 사용하지 않았다.
- **최초 실패와 수정:** 새 teleop 시험이 Humble에 없는 `Subscription.get_publisher_count()`를 호출해 실패했다. `Node.count_publishers()`로 수정하고 default·RB 비활성 bench 두 profile을 재검증했다. [최초 실패 소스·로그·XML](build/evidence/stack-sync-2026-12-08/run-01/initial-teleop-failure/)을 보존했다. 당시 이미 통과한 core/plugin/controller를 재실행한 수치로 중복 합산하지 않는다.
- **이번 실제 결과:** 9개 패키지 build PASS(`mitt_hardware`는 `-Werror`; vendor LiDAR SDK의 기존 pedantic warning은 기록). hardware **63 PASS = core28 + plugin32 + controller1 + 합성 Joy2**, 실패·skip 0. bringup **44 PASS + 미측정 차량2/3/88 skip3 + real launch 종료 코드 기존 xfail1**. clone 보호 도구 **7 PASS**. CTest wrapper는 시험 개수에 더하지 않는다. 실제 controller→합성 DBW 명령 주기는 **100.004186 Hz**, 좌/우 DBW 각도는 약 ±0.106199 rad였다.
- **알려진 경계:** 없는 장치를 지정한 sensors launch는 driver를 시작하지 않고 이유를 출력했지만 exit code는 0이었다. real launch의 같은 종료 코드 문제도 기존 xfail로 남긴다. 센서 launch가 시작됐다는 판정에 `$?` 하나만 사용하지 않는다. 공유 launch 인터페이스를 임의 수정하지 않았다.
- **근거·재현:** [이번 집계](build/evidence/stack-sync-2026-12-08/run-01/summary.json), [시험별 XML 집계](build/evidence/stack-sync-2026-12-08/run-01/test-results-summary.json), [controller 왕복](build/evidence/stack-sync-2026-12-08/run-01/controller-round-trip.json), [기본 Joy](build/evidence/stack-sync-2026-12-08/run-01/teleop-contract-default.json), [bench Joy](build/evidence/stack-sync-2026-12-08/run-01/teleop-contract-bench.json). [설치 설명서 §5·6](new-pc-setup.md)의 build/test 명령과 `python3 -m pytest tools/ros2/test_clone_sllidar_ros2.py -q`로 재현한다. `.github/workflows/workspace.yml`에도 pinned driver 준비와 hardware/Joy 시험을 추가했으며 변경된 원격 CI 실행은 아직 미검증이다.
- **전달·남은 검증:** `mrider-real-laptop-2026-12-08-sync` 소스 전달본은 별도 빈 폴더 복원·SHA256 검사로 확인한다. 새 네이티브 설치, Docker image 전체 rebuild, 실물 F710/USB·LiDAR/카메라·Teensy·정지/권한·Gazebo 재주행은 NOT RUN이다. 본네트 TF, steering/tick 보정, 실제 flash 버전과 장기 주기/정지 증거를 E/C와 확인한 뒤 Merge 3 잔여 항목과 Merge 4로 진행한다.

<a id="e45-firmware-native"></a>
## E45 / 2026-12-10 / firmware main 통합과 새 노트북 인계

- **소스:** 팀 main `fe5c6ee`와 firmware 변경 `e0c06b7`을 확인하고 `sw/software-autonomy`에 병합했다. 공유 메시지·단위·차량 geometry는 변경하지 않았다.
- **발견:** vehicle1 기본 빌드는 RC/E-stop 감지 우회·자동 AUTO edge·단일 B채널 방향 추정 등 벤치 설정을 포함한다. 중립 command도 권한 전환을 유발할 수 있어 보정 승인만으로는 충분하지 않았다. `/mitt/dbw/status` 조향 관측 보고는 있지만 실제 flash 빌드는 사용자가 모른다고 답했다.
- **W 수정:** 실제 flash 확인을 위한 `firmware_drive_verified`와 바이너리 `firmware_build_sha256`을 요구한다. 미승인·잘못된 해시는 transport 생성 전 `on_init`에서 거부한다. 이는 운영자 증빙이고 MCU 자동 인증은 아니다. 실제 설정은 false/unconfirmed를 유지한다.
- **DDS:** main의 실차 `ROS_LOCALHOST_ONLY=0`을 반영했다. 이전 localhost 제한에서 micro-ROS publisher discovery가 실패했다는 E팀 기록에 따른 변경이다. 차량 domain 규칙은 그대로이며 합성 시험은 source 이후 173/1로 분리한다.
- **S 수정:** `mitt_bench` 분석에서 1.0004°·1.5004° 오차가 반올림 후 1°·1.5°로 PASS가 될 수 있었다. 원래 측정값으로 판정하고 표시만 반올림하도록 수정했으며 좌우·경계값·관측 누락 등 22개 시험을 추가했다. 일부 hold의 관측 누락도 PASS가 되지 않도록 미확인(None)으로 판정한다. 조향/stale 도구는 직접 명령 발행, sensor 도구는 보정·저장 서비스 호출임을 설명서에 구분했다.
- **호스트 시행착오:** 최초 pytest 수집은 `mitt_bench` import 경로 누락으로 실패했다. ROS 없는 직접 실행에 `PYTHONPATH=ros2_ws/src/mitt_bench`를 지정해 재실행한 결과 **환경 13 + clone 보호 7 + 분석 22 = 42 PASS**, 실패·오류·skip 0이다. 새 노트북의 colcon은 설치된 패키지를 사용한다.
- **빌드 시도와 제한:** 네이티브 이전 지시 전 격리 환경의 기존 cache를 symlink-install로 바꾸다 `mitt_msgs` 생성 디렉터리 충돌이 발생했다. 별도 경로의 재시도는 전체 패키지에 적용한 `-Werror` 때문에 외부 sllidar SDK 경고가 오류가 되어 실패했다. 이를 빌드 성공으로 기록하지 않는다. 이후 사용자 지시에 따라 Docker 작업을 중단하고 새 Ubuntu 22.04 노트북의 네이티브 절차로 통일했다. 설명서에는 전역 `-Werror`를 추가하지 않았다.
- **인계·재현:** [통합 설명서](real-world-test-guide.md)의 최신 bundle·SHA256 → 의존성 → 10개 패키지 `colcon build` → 격리 기능 시험 → 11/0 환경·agent·status 관측 순서를 따른다. 이전 12/08 전달본과 다른 PC의 build/install은 이번 설치에 재사용하지 않는다.
- **남은 확인:** 새 노트북 빌드·ROS/C++ 시험(새 승인 사례 12개 포함), 실제 flash 근거, 30분 micro-ROS 관측, 실제 보정·E-stop·RC·주행은 미완료다. 미확인 flash 상태에서 hardware/teleop/Nav2 또는 직접 DBW command를 시작하지 않는다.
- **증거:** [이번 집계·소스 해시](build/evidence/firmware-sync-2026-12-10/run-01/summary.json), [pytest XML](build/evidence/firmware-sync-2026-12-10/run-01/host-tests.xml). 교수님 문서는 main에서 받은 변경만 수용하고 이번 후속 수정에서는 보존했다.

<a id="e46-mapping-launch"></a>
## E46 / 2026-12-10 / 한 번의 명령으로 실차 SLAM 기동

- **문제:** 현장 설명이 agent·real·EKF·SLAM·RViz의 개별 실행 중심이어서 사용자가 여러 터미널에서 순서를 조립해야 했다. `mitt_hardware`의 장치 통신 역할과 launch의 프로세스 기동 역할도 구분이 필요했다.
- **수정:** `mitt_bringup/mapping.launch.py`가 기존 real launch와 EKF를 포함한 기존 SLAM launch, 선택적 RViz를 함께 구성한다. 기존 real의 인자 9개와 기본값을 유지하며 vehicle/domain을 하위 프로세스 시작 전에 검사한다. 실차 시간과 단일 EKF를 사용한다. firmware·보정 gate를 해제하지 않고, 주행 조작은 기존 현장 절차를 따른다.
- **RViz·운영:** 지도·scan·TF·차량 모델을 미리 설정했다. 기본 실행은 통합 launch 하나이며 개별 launch는 진단용으로 보존했다. 실행 중인 개별 노드와 통합 launch를 중복 기동하지 않고, 지도 입력이 없으면 topic·TF를 점검한다. 지연 타이머·자동 재시작 루프는 추가하지 않았다.
- **구성 검토 중 보완:** real launch가 포함하는 센서 launch의 `rviz=false`가 공통 launch context를 바꿀 수 있었다. 통합 launch의 RViz 선택을 child 실행 전에 고정해 하위 설정에 영향받지 않도록 수정했다. 이는 소스 검토로 발견한 문제이며 실제 GUI 재현 결과는 아니다.
- **검증:** 호스트에서 Python AST 2개, real 인자/default 9개, RViz YAML·관측 Topic·QoS, 기존 공유 launch·hardware gate 보존, CMake·필수 CI 등록을 확인했다. Humble 시험은 show-args 1개·잘못된 vehicle/domain 거부 8개·구성/전달 3개·RViz 계약 1개·하위 설정 덮어쓰기 2개로 **15개 작성했으나 미실행**이다. 과거 호스트 42 PASS를 이번 ROS launch 시험 결과로 합산하지 않는다.
- **재현·남은 검증:** 새 노트북에서 설명서 6·7단계의 build/test와 13단계의 실제 입력·TF·지도 검증을 수행한다. native Humble·장치가 현재 작업 PC에 없어 ROS/GUI 실행은 NOT RUN이며 Docker를 사용하지 않았다.
- **근거:** [이번 정적 검사와 소스 해시](build/evidence/mapping-launch-2026-12-10/run-01/summary.json), [단일 실행·검증 명령](real-world-test-guide.md#mapping).
