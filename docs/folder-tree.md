# 팀 저장소 구조와 문서 위치

**2026-12-08 기준.** 현재 실차 작업은 교수 제공 `mitt_*` 스택에 팀의 `mitt_hardware`를 연결하는 것이다.
구성 흐름은 [공식 실차 구조](architecture.md), 설치는 [새 노트북 설명서](new-pc-setup.md),
당일 작업은 [12월 7일 Merge 3](merge3-2026-12-07.md)에서 확인한다.

```text
mrider-team/
├── .github/README.md                   # 팀 역할·공통 interface 규칙·Merge 일정
├── ros2_ws/
│   ├── setup_env.sh                   # 공식 ROS 환경·차량별 domain
│   ├── sensors.repos                  # 고정 sllidar_ros2 소스 버전
│   └── src/
│       ├── mitt_msgs/                 # 교수 제공: 공통 DBW 메시지
│       ├── mitt_description/          # 교수 제공: URDF·공통 schema
│       │   └── config/vehicles/vehicle1.yaml  # 차량 1 측정 overlay
│       ├── mitt_control/              # 교수 제공: Ackermann controller·mux·teleop
│       ├── mitt_localization/         # 교수 제공: wheel odometry + IMU EKF
│       ├── mitt_navigation/           # 교수 제공: SLAM·AMCL·Nav2
│       ├── mitt_sim/                  # 교수 제공: 공식 Gazebo twin 자산
│       ├── mitt_bringup/              # 교수 제공 + 팀 센서: sim/real/sensors bringup
│       ├── sllidar_ros2/               # 고정 커밋 clone; Git 추적 제외
│       ├── mitt_hardware/             # 팀 신규: ros2_control ↔ Teensy DBW
│       │   ├── README.md              # 구현·보정·빌드·시험·제약
│       │   ├── config/                # 미확정 실차 보정값과 시험 설정
│       │   └── test/                  # core·plugin·controller 연결 검증
│       ├── mrider_autonomy/           # 보존: 이전 팀 기준 시험 코드
│       └── mrider_navigation_sim/     # 보존: 이전 팀 2D 센서 실험 코드
├── firmware/                          # Teensy 통신·센서·권한·servo
├── tools/ros2/                        # 팀 환경 전달·검증 보조 도구
└── docs/
    ├── course/ · design/ · learn/      # 교수님 수업·설계·학습 문서
    ├── run-the-twin.md                # 교수님 공식 twin 설명서
    ├── new-pc-setup.md                # 새 Ubuntu 22.04 실차 노트북 설치
    ├── merge3-2026-12-07.md            # Merge 3 잔여 항목·F710·bench 확인 순서
    ├── real-world-test-guide.md       # 실차 단계별 명령과 통과 조건
    ├── real-world-validation-template.md  # 회차별 PASS/FAIL/NOT RUN 기록
    ├── teensy-ros2-integration.md     # DBW·agent·controller 연결 계약
    ├── rplidar-a2-setup.md            # A2 드라이버·본네트 실측·TF 확인
    ├── steering-calibration-ko.md    # 조향 보정 순서
    ├── existing-humble-container.md   # 기존 Docker 별도 checkout 주의사항
    ├── architecture.md               # 현재 공식 실차 스택·파일 책임
    ├── experiment-log.md             # 과거 실험과 현재 hardware 시험 기록
    ├── figures/                      # 그림 자산; 이전 2D 그림은 과거 기록
    └── build/
        ├── 01-bom-sourcing.md … 08-autonomous.md  # 교수님 제작 설명서
        ├── vehicle1-measurements-2026-11-23.md    # 팀 실측 기록
        └── evidence/                 # 원본 XML·JSON·로그·영상·실패 기록
```

새 실차 빌드는 `mitt_msgs`, `mitt_description`, `mitt_control`, `mitt_localization`,
`mitt_navigation`, `mitt_hardware`, `mitt_sim`, `mitt_bringup`와 외부 `sllidar_ros2`의 **9개 패키지**를 선택한다.
`mitt_sim`은 bringup의 자산 의존성 때문에 포함하며 이 단계에서 Gazebo를 실행하지 않는다.
기존 `mrider_*` 실험 코드는 삭제하지 않지만 이 설치·빌드 대상에서 제외한다.

네이티브 실차 노트북은 `build-real/install-real/log-real`을 사용한다.
다른 PC·Docker의 `build/install/log` 또는 `build-docker/install-docker/log-docker`를 복사하지 않는다.
코드와 측정값·증거를 전달하고 새 환경에서 다시 빌드한다.

차량 1 LiDAR 본네트 위치는 아직 미실측·URDF 미반영 상태다. 과거 그림의 센서 배치를 실차 TF로 사용하지 않는다.
`mitt_hardware`는 이번 기능 브랜치의 로컬 커밋에 포함했다. 팀 main의 원격 clone과는 소스가 다르므로
[새 노트북 소스 인계 절차](new-pc-setup.md)를 먼저 따른다.
