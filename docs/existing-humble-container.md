# 기존 Humble 컨테이너와 소스 전달

**2026-12-08 업데이트.** 새 실차 노트북은 [Ubuntu 22.04 네이티브 설치 설명서](new-pc-setup.md)를 따른다.
현장 인계·F710 검증과 공식 twin/실차 구성 대조는 [실차 설명서](real-world-test-guide.md)에 있다.
이 문서는 기존 `ros2_humble`을 계속 사용할 때의 checkout 경계와 전달 방법만 다룬다.

## 작업 폴더와 현재 소스 확인

| 위치 | 용도 | 주의사항 |
|---|---|---|
| 호스트 `~/mrider-team` | 팀 편집·Git checkout | 현재 미커밋·미추적 변경까지 확인 |
| 컨테이너 `/root/mrider-team` | 별도 팀 checkout | bind mount가 아니므로 호스트 저장만으로 반영되지 않음 |
| 컨테이너 `/root/mrider` | 기존 개인 Lab | 팀 작업 대상으로 수정·덮어쓰기하지 않음 |

기존 컨테이너를 임의로 재시작·삭제하거나 실행 중인 작업을 종료하지 않는다.
아래 조회는 호스트 터미널에서 한다.

```bash
cd ~/mrider-team
git status --short
git branch --show-current
git rev-parse HEAD
docker inspect --format '{{.State.Running}}' ros2_humble
```

이미 실행 중인 컨테이너라면 팀 checkout도 조회한다.

```bash
docker exec ros2_humble git -C /root/mrider-team status --short
docker exec ros2_humble git -C /root/mrider-team branch --show-current
docker exec ros2_humble git -C /root/mrider-team rev-parse HEAD
```

`mitt_hardware`와 실차 연결 변경은 기능 브랜치에 로컬 커밋했다. 추가 수정이 있는지는 항상 `git status`로 확인한다.
두 checkout의 HEAD가 같아도 같은 소스 전체라는 뜻은 아니다.
새 노트북에는 [소스 인계·복원 절차](new-pc-setup.md)로 현재 변경과 manifest를 함께 전달한다.
기존 컨테이너를 부분 복사로 덮어쓰지 않는다.

## 커밋한 코드의 동기화

팀 변경을 검토하여 커밋했고 컨테이너도 변경 없는 같은 브랜치일 때에만,
호스트에서 다음 도구를 사용한다. 원격 다운로드나 push 없이 Git bundle로 전달하며
팀 origin·브랜치·변경 유무를 확인한 뒤 fast-forward한다.

```bash
cd ~/mrider-team
bash tools/ros2/sync_existing_container.sh ros2_humble
```

기본 모드는 호스트가 dirty이면 중단한다. `--committed`는 호스트 미커밋 변경을 남겨 둔 채
**커밋된 HEAD만 전달하는 옵션**이다. 마지막 커밋 이후의 변경과 미추적 파일은 제외되므로
전달할 소스가 모두 커밋됐는지 확인한다.
컨테이너 checkout에 미커밋 변경이 있으면 이 옵션도 덮어쓰기를 거부한다.

## 실차 준비와 공식 twin 준비

| 목적 | 준비·실행 기준 |
|---|---|
| 새 노트북의 실제 Teensy 연결 | [새 PC 설명서](new-pc-setup.md)의 native Humble·micro-ROS agent·선택 9개 패키지(고정 sllidar 포함), `build-real/install-real/log-real` |
| 차량 없는 hardware 시험 | [mitt_hardware 설명서](../ros2_ws/src/mitt_hardware/README.md)의 분리된 빌드 경로와 domain 173·localhost 시험 |
| 공식 Gazebo twin | [교수님 설치 설명서](build/05-software.md)와 [공식 twin 설명서](run-the-twin.md)의 Gazebo Harmonic·ROS 연동·환경 준비 |
| 실제 센서·DBW·bench 단계 | [실차 시험 설명서](real-world-test-guide.md)의 장치·보정·권한·정지 확인 |

실차용 최소 설치는 Gazebo 의존성을 생략하므로 그대로 공식 twin도 실행된다고 가정하지 않는다.
기존 컨테이너의 이름이 Humble이라는 사실만으로 Gazebo Harmonic·연동 plugin·현재 소스 준비가 확인되는 것도 아니다.
해당 실행에 필요한 의존성과 package prefix를 먼저 확인한다.

호스트 `/home3/mjk` 또는 다른 컨테이너 `/work`에서 만든 CMake cache·build/install을 복사하지 않는다.
실제 사용할 환경의 소스로 새 빌드 경로를 만들고 그 install을 source한다.
이전 팀 `mrider_autonomy`·`mrider_navigation_sim` 코드는 보존되어 있으나 새 실차 빌드에는 포함하지 않는다.
과거 2D 실행 결과는 [실험 기록](experiment-log.md)에 남기며, 현재 공식 스택의 검증 결과와 구분한다.

12/08 검증은 기존 `/root/mrider-team`을 덮어쓰지 않고 컨테이너의 별도 `/tmp/mrider-sync-20261208`에서 수행했다.
기존 이미지에 `usb_cam`과 새 `sllidar_ros2`가 자동 설치된 것은 아니다. 새 Dockerfile은 고정 LiDAR driver를
빌드하는 설치 경로이며, 이미 실행 중인 컨테이너를 다시 만들거나 재시작하지 않았다. 실제 센서 사용 전에는
[센서 설치·검사](rplidar-a2-setup.md)의 dependency/prefix·장치/권한 확인이 필요하다.
