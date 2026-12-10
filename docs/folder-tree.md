# 팀 저장소 구조와 문서 위치

**2026-12-10 기준.** 현재 실차 작업은 교수 제공 `mitt_*` 스택에 팀의 `mitt_hardware`를 연결하는 것이다.
구성 흐름은 [공식 실차 구조](architecture.md), 설치부터 현장 실행·검증까지의 순서는
[실차 통합 설명서](real-world-test-guide.md)에서 확인한다.

```text
mrider-team/
├── .github/README.md                   # 팀 역할·공통 interface 규칙·Merge 일정
├── ros2_ws/
│   ├── setup_env.sh                   # 차량 domain 10+N·localhost0; 합성 시험은 별도173/1
│   ├── sensors.repos                  # 고정 sllidar_ros2 소스 버전
│   └── src/
│       ├── mitt_msgs/                 # 교수 제공: 공통 DBW 메시지
│       ├── mitt_description/          # 교수 제공: URDF·공통 schema
│       │   └── config/vehicles/vehicle1.yaml  # 차량 1 측정 overlay
│       ├── mitt_control/              # 교수 제공: Ackermann controller·mux·teleop
│       ├── mitt_bench/                # E팀: 모니터·보정·직접 명령 bench 시험 도구
│       ├── mitt_localization/         # 교수 제공: wheel odometry + IMU EKF
│       ├── mitt_navigation/           # 교수 제공: SLAM·AMCL·Nav2
│       ├── mitt_sim/                  # 교수 제공: 공식 Gazebo twin 자산
│       ├── mitt_bringup/              # 교수 제공 + 팀 센서·지도 작성 통합 기동
│       │   ├── launch/mapping.launch.py  # 팀 추가: real + EKF 포함 SLAM + 선택적 RViz
│       │   ├── rviz/mapping.rviz      # 실차 지도·scan·TF·차량 관측
│       │   └── test/test_mapping_launch.py  # 통합 구성·인자·거부 조건 검사
│       ├── sllidar_ros2/               # 고정 커밋 clone; Git 추적 제외
│       ├── mitt_hardware/             # 팀 신규: ros2_control ↔ Teensy DBW
│       │   ├── README.md              # 구현·보정·빌드·시험·제약
│       │   ├── config/                # 미확정 보정·firmware-drive 증빙 gate
│       │   └── test/                  # core·plugin·controller·합성 F710 경로 검증
│       ├── mrider_autonomy/           # 보존: 이전 팀 기준 시험 코드
│       └── mrider_navigation_sim/     # 보존: 이전 팀 2D 센서 실험 코드
├── firmware/
│   ├── bench/                         # 센서 개별 확인 sketch
│   └── mitt_dbw/                      # main에 병합된 E팀 DBW; vehicle1 기본은 bench 전용
├── tools/ros2/                        # 팀 환경 전달·검증; test_setup_env.py 포함
└── docs/
    ├── course/ · design/ · learn/      # 교수님 수업·설계·학습 문서
    ├── run-the-twin.md                # 교수님 공식 twin 설명서
    ├── new-pc-setup.md                # 기존 설치 링크 → 통합 설명서 안내
    ├── real-world-test-guide.md       # 설치·빌드부터 실차 실행·검증까지 1–15단계
    ├── real-world-validation-template.md  # 회차별 PASS/FAIL/NOT RUN 기록
    ├── teensy-ros2-integration.md     # DBW·agent·controller 연결 계약
    ├── rplidar-a2-setup.md            # A2 드라이버·본네트 실측·TF 확인
    ├── steering-calibration-ko.md    # 조향 보정 순서
    ├── existing-humble-container.md   # 과거 Docker 환경 기록; 새 노트북 실행 절차 아님
    ├── architecture.md               # 현재 공식 실차 스택·파일 책임
    ├── experiment-log.md             # 과거 실험과 현재 hardware 시험 기록
    ├── figures/                      # 그림 자산; 이전 2D 그림은 과거 기록
    └── build/
        ├── 01-bom-sourcing.md … 08-autonomous.md  # 교수님 제작 설명서
        ├── vehicle1-measurements-2026-11-23.md    # 팀 실측 기록
        └── evidence/                 # 원본 XML·JSON·로그·영상·실패 기록
```

새 실차 빌드는 `mitt_msgs`, `mitt_description`, `mitt_control`, `mitt_localization`,
`mitt_navigation`, `mitt_hardware`, `mitt_sim`, `mitt_bringup`, `mitt_bench`와 외부 `sllidar_ros2`의 **10개 패키지**를 선택한다.
`mitt_sim`은 bringup의 자산 의존성 때문에 포함하며 이 단계에서 Gazebo를 실행하지 않는다.
기존 `mrider_*` 실험 코드는 삭제하지 않지만 이 설치·빌드 대상에서 제외한다.

`mitt_hardware`는 DBW 통신·joint 변환, `mitt_bringup/mapping.launch.py`는 프로세스 기동을 담당한다.
[실차 통합 설명서](real-world-test-guide.md)의 source·실측 보정·firmware·물리 정지·센서 TF 검증을 마친 뒤
`ros2 launch mitt_bringup mapping.launch.py vehicle:=1`을 사용한다. 기존 real launch 인자를 전달할 수 있고,
RViz는 기본 활성화하며 `rviz:=false`로 생략한다. Nav2·teleop은 자동 실행하지 않으며 firmware gate도 해제하지 않는다.
기존 분리 launch는 진단용으로 유지하고 통합 launch와 중복 실행하지 않는다. **native Humble 통합 기동·지도 생성은 아직 미검증**이다.

네이티브 실차 노트북은 `build-real/install-real/log-real`을 사용한다.
다른 PC·Docker의 `build/install/log` 또는 `build-docker/install-docker/log-docker`를 복사하지 않는다.
코드와 측정값·증거를 전달하고 새 **Ubuntu 22.04 네이티브 환경**에서 다시 빌드한다.
새 노트북의 설치·build/test는 아직 미실행이다. 과거 컨테이너 관련 파일은 기록으로 보존하며 이번 설치의 권장 경로가 아니다.

팀 main `fe5c6ee`의 firmware를 W/S `2cf8036`에 받았지만 소스 병합이 실제 flash 일치를 보장하지 않는다.
`vehicle1` 기본의 6개 bench flag는 약한 자석 허용·각도 필터·B채널 방향 추정·자동 영점·RC/E-stop sense 합성·임시 조향 scale을 포함한다.
실제 flash를 모르면 command를 보내지 않는다. 기본 `firmware_drive_verified: false`와
`firmware_build_sha256: unconfirmed`는 운영자 증빙을 요구하며 MCU 자동 인증 기능이 아니다.
세부 flag와 연결 제한은 [Teensy 계약](teensy-ros2-integration.md)에 있다.

`mitt_bench` 설치 후에도 수신 전용 `dbw_link_monitor`/`dbw_joy_check`, 서비스·보정을 바꾸는 `dbw_sensor_check`,
직접 명령을 보내는 `dbw_steer_test`/`dbw_stale_test`를 구분한다. 후자는 격리된 E팀 bench 회차 전용이다.

차량 1 LiDAR 본네트 위치는 아직 미실측·URDF 미반영 상태다. 과거 그림의 센서 배치를 실차 TF로 사용하지 않는다.
`mitt_hardware`는 이번 기능 브랜치의 로컬 커밋에 포함했다. 팀 main의 원격 clone과는 소스가 다르므로
[새 노트북 소스 인계 절차](new-pc-setup.md)를 먼저 따른다.
