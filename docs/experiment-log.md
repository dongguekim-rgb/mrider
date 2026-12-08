# 실차 통합·검증 시행착오 기록

현재 정리 기준: **2026-12-06 KST**. 중요한 실패·수정·재검증을 누적하고, 실제 결과가 없으면 NOT RUN으로 남긴다.
[12/07 현장 순서](merge3-2026-12-07.md), [실차 설명서](real-world-test-guide.md), [hardware 시험 근거](../ros2_ws/src/mitt_hardware/README.md)를 함께 본다.
원본 로그·XML·측정값·영상은 `docs/build/evidence/`에 보존한다.

## 현재 판정

- 2026-11-30 합성 DBW 소프트웨어 시험 56개 통과. 실제 Teensy·구동·정지 시험은 NOT RUN.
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
- **현장 안내:** `merge3-2026-12-07.md`에 설치 여부 확인, E/C 인계, agent/status 단독 확인, 실측 보정·안전, 공식 controller 연결, twin 대조, 기록·종료를 정리했다. 실차 명령은 기존 검증 절차를 따르며 실제 차량 시험을 실행하지 않았다. 설치가 끝난 노트북은 동일 작업을 반복하지 않는다.
- **검증:** 보호 MD 83개와 README 원본 본문 보존 확인. 코드·설정·증거 등 비MD 1,584개는 이전과 같은 해시다(mkdocs의 팀 메뉴 정리 제외). 팀 문서 Bash 57개 구문, 전체 잔존 MD 로컬 대상 1,959개, `git diff --check` 통과. MkDocs strict build와 생성 사이트 anchor 검사도 통과했다. 런타임 코드 변경이 없어 차량·주행 회귀 시험은 재실행하지 않았다.
- **남은 실차 조건:** E팀의 실제 DBW firmware/송수신 준비 상태, 조향 기준·m/tick 보정, 물리 안전 검증은 현장에서 확인해야 한다. 본네트 LiDAR pose는 미측정이며 기존 마스트 TF를 실차 mapping에 쓰지 않는다. 과거 56 PASS와 새 노트북/실차 결과를 구분한다.
- **전달:** `mrider-real-laptop-2026-12-06-merge3.tar.gz`는 이번 문서 정리본이다. 12/03 이후 실행 코드·차량 설정 변경은 없으며, 기존 노트북의 현장 수정·보정을 덮어쓰지 않는다. 실제 복원·해시 검사 결과는 전달 폴더의 `delivery-validation.json`에 남긴다.
