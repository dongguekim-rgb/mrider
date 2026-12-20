# 1호차 개인 기여 보고서 · 센서 기반 자율주행과 실차 제어

**김민준 · Software & Autonomy**

## 기여 요약

나는 팀의 ROS 2 자율주행 코드를 팀 저장소로 이관하고, 1호차 치수와 카메라·LiDAR 입력으로 실내 주행을 시험하는 시뮬레이션을 구성했다. 교차로에서 차량이 따라갈 수 없는 곡률의 경로를 선택하거나 동적 장애물 근처에서 스캔 정합을 잃는 상황을 재현했다. 차량의 회전 제약을 경로 계획에 반영하고 정합 복구를 수정한 뒤, 대형 사무실 시뮬레이션에서 세 목표에 도달하고 장애물 앞에서 두 번 정지한 뒤 자동으로 주행을 재개하는 과정을 기록했다.

실차 소프트웨어 통합에서는 F710 조이스틱 입력이 ROS 2 제어기와 하드웨어 플러그인을 거쳐 DBW 명령으로 전달되는 경로를 모의 입력으로 검증했다. 차량 노트북에서 매핑을 한 번에 시작하도록 실행 파일을 묶고, 펌웨어와 보정값을 확인하는 절차를 정리했다. 12월 14일에는 실차 1호차의 주행용·벤치용 펌웨어 프로필을 분리하고, 전진 전용 Nav2 설정이 실차에만 적용되는지 확인하는 테스트를 추가했다.

12월 19~20일에는 1호차의 조향과 이동거리 피드백을 보정하고, 실차에서 지도를 만든 뒤 그 지도로 자율주행을 시작하는 과정을 통합했다. 조향축에서 자석이 미끄러져 바퀴 각도를 신뢰하기 어려웠던 문제에는 카메라로 ArUco 마커의 회전을 읽어 Teensy 조향 제어기에 되돌려 주는 방식을 적용했다. 이동거리는 차량을 5 m씩 세 번 밀어 측정한 결과로 보정했다. 총 15 m에서 804틱을 얻어 틱당 이동거리를 **0.01866 m/tick**으로 정했다. 이 값을 Teensy 펌웨어의 `drive_m_per_tick`과 ROS 2 하드웨어 플러그인의 `meters_per_tick`에 동일하게 적용했다.

지도에는 차체와 센서 거치대가 장애물처럼 나타났다. 이를 해결하기 위해 LiDAR 장착 위치를 실측해 차량 모델에 반영하고, 자기 차체에서 돌아온 반사점을 걸러 SLAM과 Nav2에 공급했다. IMU가 인식되지 않는 조건에서는 휠 오도메트리만으로 위치 추정을 시작할 수 있게 했다. 마지막으로 조향 피드백, 차량 제어기, 위치 추정, Nav2를 순서대로 기동하도록 묶고, RViz에서 목표까지 경로를 만들 수 있는지 확인하는 도구를 추가했다.

## 12월 19~20일 스냅샷에서 변경한 내용

| 분야 | 변경 내용과 근거 |
|---|---|
| 1. 카메라 조향 피드백 | AS5600 조향 센서의 노이즈와 축 미끄러짐에 대응하기 위해 다른 조의 마커 기반 조향각 측정 방식을 참고했다. 1호차에서는 USB 카메라로 핸들에 고정된 ArUco 마커의 회전각을 읽고, 직진 기준각(`--centre-deg`, −0.98°)으로 보정한 조향각을 라디안 단위로 `/mitt/dbw/steer_camera`에 발행해 Teensy의 조향 피드백으로 사용했다. 통합 주행 실행 시 Teensy에 설정하는 조향 PI 게인의 기본값은 `steer_kp = 1.0`, `steer_ki = 3.0`이다. 마커만 잠시 가려지면 마지막 각도를 유지하고, 각도 메시지 수신이 끊겨 펌웨어 상수 `kCameraStaleMs`의 기준인 500 ms를 넘기면 센서 오류로 처리한다. [카메라 노드](../../../scripts/steer_cam.py) · [게인 설정](../../../ros2_ws/src/mitt_bringup/launch/drive.launch.py) · [펌웨어 제어 루프](../../../firmware/mitt_dbw/src/control.cpp) |
| 2. 엔코더와 거리 보정 | 단일 B채널 입력이 정지 중에도 튀는 현상을 줄이기 위해 연속 두 샘플에서 같은 상태를 읽었을 때만 변화를 인정했다. 바퀴 한 바퀴를 돌려 얻은 기하 기반 환산값과, 바닥에서 실제로 5 m씩 밀어 얻은 환산값을 따로 기록하고 후자를 적용했다. [측정 원자료](../../../config/calibration/odom.yaml) · [차량별 플러그인 설정](../../../ros2_ws/src/mitt_hardware/config/vehicles.yaml) |
| 3. 주행 펌웨어와 조작 전환 | 스냅샷에서 벤치용 `vehicle1`과 실차용 `vehicle1_drive`를 구분했다. 실차용 펌웨어에는 노트북의 `/mitt_dbw/arm` 요청과 최신 중립 명령을 확인한 뒤 구동을 허용하는 절차를 추가했다. 이 빌드는 물리 비상정지 버튼이 구동 전원을 차단하는 방식이며, 펌웨어의 버튼 감지 핀은 사용하지 않는다. [빌드 프로필](../../../firmware/mitt_dbw/platformio.ini) · [상태 전이](../../../firmware/mitt_dbw/lib/dbw_core/src/supervisor.cpp) |
| 4. 하드웨어 플러그인과 정지 후 오도메트리 | 보정 범위를 넘는 조향 명령은 한계값으로 제한하고, 비정상 조향 측정값이 들어오면 마지막 유효 각도를 유지하도록 했다. 단일 후륜 모터로 회전할 때 좌우 속도 차이 때문에 명령이 거부되던 문제에는, 1호차 설정을 `rear_split_check = false`로 바꿔 평균 속도를 전달하도록 했다. 플러그인이 비활성화된 뒤에도 RViz 차량이 계속 움직이던 문제에는 마지막 관절 위치를 유지하고 속도를 0으로 보고하도록 수정했다. [명령·피드백 처리](../../../ros2_ws/src/mitt_hardware/src/dbw_core.cpp) · [플러그인 상태 전환](../../../ros2_ws/src/mitt_hardware/src/mitt_system.cpp) |
| 5. LiDAR 장착 위치와 차체 반사 제거 | 뒤 차축 중앙의 바닥 투영점을 기준으로 LiDAR의 장착 좌표를 차량 모델에 반영했다. 전방은 `real_lidar_x_m = 0.56`, 좌측은 `real_lidar_y_m = 0.00`, 높이는 `real_lidar_z_m = 0.40`이며 단위는 m다. 72회 스캔에서 확인한 거치대 반사 범위에 맞춰 각도 하한·상한(`angle_min_deg = −31°`, `angle_max_deg = +34°`)과 거리 하한·상한(`min_self_range = 0.36 m`, `max_self_range = 0.49 m`)을 모두 만족하는 반사점을 걸렀다. 차체 윤곽 안쪽 반사점도 제거해 SLAM·AMCL·비용지도에는 필터링된 `/mapping/scan`을 공급하고, 원본 `/scan`은 진단용으로 보존했다. [장착 실측](../../../ros2_ws/src/mitt_description/config/vehicles/vehicle1.yaml) · [거치대 관측값](../../../ros2_ws/src/mitt_localization/config/vehicle1_scan_mask.yaml) · [필터 적용](../../../ros2_ws/src/mitt_localization/scripts/mask_laser_scan) |
| 6. 센서 누락과 스캔 중단 대응 | 1호차의 BNO085 IMU가 I²C에서 검출되지 않아 실차 매핑·주행 시 EKF의 실행 인자를 `imu:=false`로 지정해 휠 오도메트리만 사용하도록 했다. LiDAR 오도메트리에서는 스캔이 0.5초 넘게 끊겼을 때 이전에 신뢰한 스캔을 기준으로 근거리 위치 복구를 시도하고, 갑작스러운 위치 도약은 거부하도록 했다. [EKF 입력 선택](../../../ros2_ws/src/mitt_localization/launch/ekf.launch.py) · [스캔 정합](../../../ros2_ws/src/mitt_localization/mitt_localization/scan_matching.py) |
| 7. 실차 지도 저장 | 1호차에서 SLAM으로 작성한 점유격자 지도(`/map`)를 Nav2의 `map_saver_cli`로 저장했다. 지도 이미지는 PGM 파일로, 해상도와 원점 좌표는 YAML 파일로 기록했다. 파일명에 저장 날짜와 시각을 넣어 주행에 사용할 지도를 구분할 수 있게 했다. [지도 저장 스크립트](../../../scripts/save_map.sh) |
| 8. 실차 Nav2 기동과 경로 계획 | 여러 노드를 동시에 띄울 때 DBW 상태 수신이 지연된 기록을 바탕으로 기동 순서를 바꿨다. `drive.sh`에서 Teensy 연결과 조향 게인 설정을 확인한 뒤 차량 제어기·LiDAR, AMCL·EKF, Nav2, RViz를 차례로 시작한다. RViz 초기 자세 입력과 구동 승인 요청을 연결했다. 12월 14일에는 실차 DBW가 후진 명령을 허용하지 않아 1호차 Nav2를 전진 전용 Dubins(`DUBIN`)와 최대 선속도 0.30 m/s로 설정했다. 12월 20일 스냅샷에서는 전후진 경로를 계획하고 추종할 수 있도록 플래너를 `GridBased.motion_model_for_search = REEDS_SHEPP`, 경로 추종기를 `FollowPath.allow_reversing = true`로 설정했다. 목표 선속도는 `FollowPath.desired_linear_vel = 0.30 m/s`이며, 속도 평활기의 `min_velocity`와 `max_velocity`에서 전후방(x) 성분을 각각 −0.30, +0.30 m/s로 설정했다. [통합 실행](../../../ros2_ws/src/mitt_bringup/launch/drive.launch.py) · [Nav2 설정](../../../ros2_ws/src/mitt_navigation/config/nav2_params.yaml) |

## 결과로 인용할 수 있는 수치

| 항목 | 방법과 결과 |
|---|---|
| 센서 기반 자율주행 시뮬레이션 | 11월 27일 수정본의 회귀 시험 **282/282개**가 통과했다. 같은 소스의 별도 RViz 기록 주행에서는 세 목표 도달 오차가 각각 **0.096, 0.227, 0.080 m**였고, 장애물 앞에서 두 번 정지·재개했다. 해당 시행의 충돌은 0회였고 최소 간격은 0.418 m였다. [회귀 시험 원자료](https://github.com/dongguekim-rgb/mrider/blob/2134ab7b068ae822e59caa8e4d4cda0a9b5f2a15/docs/build/evidence/registration-recovery-2026-11-27/regression-03/summary.json) · [세 목표 주행 기록](https://github.com/dongguekim-rgb/mrider/blob/9439a9848585250ac708dae6fb390de730f37876/docs/build/evidence/sensor-navigation-video-2026-11-27/run-01/summary.json) |
| ROS 2 통합 검증 | 12월 8일 Humble 컨테이너에서 **9개 패키지 빌드**, 하드웨어 플러그인 패키지의 **63개 테스트 통과**를 기록했다. 조이스틱 입력과 DBW 피드백에는 모의 데이터를 사용했다. [Humble 컨테이너 시험 기록](https://github.com/dongguekim-rgb/mrider/blob/3ea45e94e223cfeb778a6e13f834638134f760ef/docs/build/evidence/stack-sync-2026-12-08/run-01/summary.json) |
| 엔코더 거리 환산 | 5 m씩 세 번 밀었을 때 **268, 264, 272틱**을 기록했다. 합산한 15 m ÷ 804틱을 소수점 다섯째 자리까지 반올림해 `vehicle1.rollout.m_per_tick`에 **0.01866 m/tick**을 기록했다. 보정 파일의 `vehicle1.active`는 `rollout`이다. 바퀴 반지름 0.101 m와 손회전 36틱/회전으로 계산한 참고값은 `vehicle1.measured.m_per_tick`에 0.01763 m/tick으로 남겼다. 이 시험이 측정한 값은 거리 환산계수이며, 독립된 20 m 직진 시험의 누적 오차는 별도 측정 항목이다. [측정 기록](../../../config/calibration/odom.yaml) · [펌웨어 파라미터](../../../firmware/mitt_dbw/src/ros_link.cpp) · [플러그인 설정](../../../ros2_ws/src/mitt_hardware/config/vehicles.yaml) |
| 실차 지도 저장 | 12월 19일에 저장한 `test_course_20261219_202702.pgm`의 크기는 **409 × 233셀**이다. 함께 저장한 YAML의 해상도는 `resolution = 0.05 m/셀`이다. [지도 이미지](../../../config/maps/test_course_20261219_202702.pgm) · [지도 설정](../../../config/maps/test_course_20261219_202702.yaml) |
| 소프트웨어 검증 | 처음 복제한 스냅샷 `bb9dc5c`에서 벤치 판정과 스캔 정합 Python 테스트를 재실행해 **29개가 통과**했다. C++ 상태 전이 테스트도 빌드·실행해 정상 종료를 확인했다. 두 결과는 합성 입력을 사용한 로컬 검증이다. [벤치 테스트](../../../ros2_ws/src/mitt_bench/test/test_analysis.py) · [스캔 정합 테스트](../../../ros2_ws/src/mitt_localization/test/test_scan_matching.py) · [상태 전이 테스트](../../../firmware/mitt_dbw/test/laptop_estop.cpp) |

실차 후진 및 3점 선회 성공, Nav2 목표 도달률, 20 m 직진 오차와 30 m 폐루프 지도의 벽 재관측 오차는 비교한 커밋에서 실측 결과를 확인하지 못했다. Nav2의 0.30 m/s는 설정 속도이며, RViz의 경로 계획 성공 표시는 플래너가 경로를 생성했다는 의미다.

## 브랜치별 주요 작업과 커밋

### 1. 자율주행 소프트웨어 브랜치 · 33개

`sw/software-autonomy`에 기록된 작업이다. 아래 결과의 시뮬레이션, 컨테이너 시험, 정적 검증은 각 커밋에 보관된 기록을 기준으로 했다. 이 브랜치와 스냅샷은 별도 이력이며, 양쪽에 공통으로 반영된 벤치 판정과 조이스틱 테스트는 한 성과로 본다.

| 기간 | 주요 작업 | 커밋 |
|---|---|---|
| 11/22~23 | 기존 팀 자율주행·시뮬레이션 스택을 이관하고 요구사항별 준비 상태를 점검했다. 이전 시험 기록과 팀원 재현 절차를 정리했다. | [`f4f6b2b`](https://github.com/dongguekim-rgb/mrider/commit/f4f6b2b267ec69563d2b38256327bfd28c9a4180) · [`f695929`](https://github.com/dongguekim-rgb/mrider/commit/f695929ac898b4ad42fc2b5f6810f3a70dd4fe2b) · [`8efed77`](https://github.com/dongguekim-rgb/mrider/commit/8efed771cf5ce8884118e15fad07a68600b88c96) · [`288fe89`](https://github.com/dongguekim-rgb/mrider/commit/288fe89b62bfc9065b66a069b3bf99e4616221c5) · [`1fc517a`](https://github.com/dongguekim-rgb/mrider/commit/1fc517ac9a1bed7c050cb3f11275c24dde3c3b8a) |
| 11/25 | 카메라·LiDAR 입력으로 주행하는 시뮬레이션을 통합했다. 스캔과 오도메트리 메시지가 헤더를 공유해 원본 좌표계가 바뀌는 오류를 수정하고, 장애물 정지·재출발과 목표 도달을 RViz로 기록했다. | [`29d1079`](https://github.com/dongguekim-rgb/mrider/commit/29d1079d591616c231f5d0adc228ae3ca2fc5df3) · [`618fa0c`](https://github.com/dongguekim-rgb/mrider/commit/618fa0c6d136371e9d8bd30ff3a7184da566ccfc) · [`f274f9a`](https://github.com/dongguekim-rgb/mrider/commit/f274f9a05f5cceb7bc5d40c16e8d82f10e287149) |
| 11/26 | 대형 사무실 교차로에서 첫 목표 도달 후 두 번째 목표로 선회하지 못하는 사례를 기록했다. 경로에 차량의 곡률 한계를 반영하고 남은 실패와 원인 가설을 구분했다. | [`34a8cfe`](https://github.com/dongguekim-rgb/mrider/commit/34a8cfed516091c36f67c48d0df6a1c348590876) · [`e277006`](https://github.com/dongguekim-rgb/mrider/commit/e277006e38215480b29fcdf481ca291694c437b4) · [`11e2ba2`](https://github.com/dongguekim-rgb/mrider/commit/11e2ba2beca27dc971a0923c213da4cf6332aeae) · [`e23cd2c`](https://github.com/dongguekim-rgb/mrider/commit/e23cd2ca0de765221bffd34465f770dd4e3bffc8) |
| 11/27 | 동적 장애물 근처에서 위치 추정이 끊기는 조건을 저장한 스캔으로 재현하고, 스캔 정합과 주행 복구를 수정했다. 수정 전후 회귀 시험과 세 목표 주행 영상을 보관했다. | [`ff8cd9f`](https://github.com/dongguekim-rgb/mrider/commit/ff8cd9f3b9263b2c85935ab0cbab98f64478a47a) · [`41922b2`](https://github.com/dongguekim-rgb/mrider/commit/41922b2bf80c893489991aff05f6a7343599c1d3) · [`90f6c1b`](https://github.com/dongguekim-rgb/mrider/commit/90f6c1b1ea8346d02020ef71ea1c457aa795ae8a) · [`d2420cf`](https://github.com/dongguekim-rgb/mrider/commit/d2420cf86e7a1554b3dc4bd9b132baa0cd2356b6) · [`2134ab7`](https://github.com/dongguekim-rgb/mrider/commit/2134ab7b068ae822e59caa8e4d4cda0a9b5f2a15) · [`9439a98`](https://github.com/dongguekim-rgb/mrider/commit/9439a9848585250ac708dae6fb390de730f37876) |
| 11/28 | 시뮬레이션 설치·실험 가이드를 통합하고 브랜치명과 실행 링크를 갱신했다. | [`41fc617`](https://github.com/dongguekim-rgb/mrider/commit/41fc6179de10f7b2a25ae3254d0850b290ab05c2) · [`63df89d`](https://github.com/dongguekim-rgb/mrider/commit/63df89d23dba2531770f66c3b7828c9b8288d5c6) |
| 12/8~10 | 실차 하드웨어 플러그인, F710 조이스틱 입력, LiDAR 설치 절차를 통합했다. 모의 입력으로 컨트롤러 명령·피드백 왕복을 검사하고 차량 노트북용 설치·검증 가이드를 작성했다. | [`fb7dea5`](https://github.com/dongguekim-rgb/mrider/commit/fb7dea5e708f3d4199aa03342dd8623bc3ed429f) · [`3ea45e9`](https://github.com/dongguekim-rgb/mrider/commit/3ea45e94e223cfeb778a6e13f834638134f760ef) · [`16840f4`](https://github.com/dongguekim-rgb/mrider/commit/16840f46f6b7426890f05639e0d75592a869093c) |
| 12/10 | 검증된 펌웨어와 보정값을 요구하도록 플러그인을 보완했다. 조향 평가에서 반올림 전 값을 사용하고 측정이 빠진 구간이 통과 처리되지 않도록 했다. 펌웨어 갱신 인수인계 절차도 정리했다. | [`42b3139`](https://github.com/dongguekim-rgb/mrider/commit/42b3139217c8390894e939aa458110c1b26c1e5d) · [`ceedeef`](https://github.com/dongguekim-rgb/mrider/commit/ceedeefdc64c627fdbd87047a793384e72c3ac9d) · [`86c71ac`](https://github.com/dongguekim-rgb/mrider/commit/86c71acfda2e656bc679a7c7d5a556d5989ae4d9) |
| 12/10 | 실차 매핑을 단일 실행 파일로 묶고 하위 실행 파일이 상위 RViz 옵션을 덮어쓰는 오류를 수정했다. 기능 시험 15개를 작성했고 당시 저장된 검증 범위는 정적 검사였다. [매핑 실행 구성 검증 기록](https://github.com/dongguekim-rgb/mrider/blob/3507d8749173146e858109d9a778312223e64bc8/docs/build/evidence/mapping-launch-2026-12-10/run-01/summary.json) | [`7f683ba`](https://github.com/dongguekim-rgb/mrider/commit/7f683ba495da2e029909b412ff2efc0117477bf6) · [`923184b`](https://github.com/dongguekim-rgb/mrider/commit/923184bae7aef2e5dfbdf9fd3fd0eedcf0f53b6c) · [`3507d87`](https://github.com/dongguekim-rgb/mrider/commit/3507d8749173146e858109d9a778312223e64bc8) |
| 11/28~12/10 | 팀 메인 변경, 센서 드라이버와 기능 테스트, F710 요구사항, 전장 펌웨어와 벤치 도구를 작업 브랜치에 병합했다. | [`a8d6aad`](https://github.com/dongguekim-rgb/mrider/commit/a8d6aada1c1112e9fca2d3778d2647d81f41944d) · [`e593923`](https://github.com/dongguekim-rgb/mrider/commit/e593923cbb424d1a73e8882ad6751a156d99732a) · [`8dfd67b`](https://github.com/dongguekim-rgb/mrider/commit/8dfd67b2eeb2ff56d487a68a5b8e4aca10b984f6) · [`2cf8036`](https://github.com/dongguekim-rgb/mrider/commit/2cf8036fcc4e7520d9eafe2fcbde21c3d7fdf7fd) |

### 2. 실차 주행 설정 브랜치 `plugin&odometry` · 1개

| 날짜 | 주요 작업 | 커밋 |
|---|---|---|
| 12/14 | 1호차의 주행용 `vehicle1`과 벤치용 `vehicle1_bench` 펌웨어 프로필을 분리했다. 전진 전용 Nav2 설정과 0.30 m/s 상한을 실차 1호차에만 적용하고, 시뮬레이션 설정을 별도로 유지하는지 확인하는 테스트를 추가했다. | [`932a7d1`](https://github.com/dongguekim-rgb/mrider/commit/932a7d1e3d2a8249e6ec713c7a38654eb2bbcc49) |

### 3. 마지막 실차 스냅샷 브랜치 · 3개

| 날짜 | 주요 작업 | 커밋 |
|---|---|---|
| 12/19 | 엔코더 거리 환산, 구동 승인, LiDAR 거치대 마스크, 지도 저장 자료, 벤치·진단 도구를 추가했다. | [`8c71f99`](https://github.com/dongguekim-rgb/mrider/commit/8c71f99994f5856e88f55fe1edfd9d7d0ca95f5d) |
| 12/19 | 카메라 조향 피드백을 연결하고 저장 지도 기반 통합 주행과 초기 Nav2 속도 설정을 추가했다. | [`ca982bc`](https://github.com/dongguekim-rgb/mrider/commit/ca982bcedee2b3ae3766e20a0e1106fecee662e4) |
| 12/20 | 차체 윤곽 필터, 휠 단독 EKF, 정지 후 오도메트리 수정, 전후진 경로 설정, 지도 저장과 목표 진단을 반영했다. | [`0468022`](https://github.com/dongguekim-rgb/mrider/commit/04680229c217c2846bee8bd7fa73fe3af24c4b29) |