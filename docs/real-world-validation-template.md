# 실환경 시험 기록 양식 — 복사 후 작성

기본 판정은 **NOT RUN**입니다. 실제 속도·거리 계측을 명령값이나 검증되지 않은 상태값으로 대신하지 않습니다.
선택한 구성에 해당하지 않는 항목은 N/A와 사유를 기록하며, 미실행 필수 항목은 NOT RUN으로 남깁니다.
2026-12-10 기준 [Week 13](course/weeks/w13.md)의 **F710 경로**와 최신 bench firmware 구분 항목을 반영했습니다.
12/07 등 이전 현장 결과는 해당 날짜·소스·bag·측정값을 유지합니다. 사용자가 보고한 status 수신·조향 관측도
당시 조건을 기록하고, 문서 갱신이나 관측 보고만으로 실제 권한·정지 검증을 PASS로 바꾸지 않습니다.

**현재 flash 이미지·build flags가 미확인이면 command 발행 금지**입니다.
현재 main의 `vehicle1` 기본 빌드는 RC/E-stop sense 합성과 자동 arm을 포함하는 bench 전용이므로,
정상 실차 연결 근거가 갖춰지기 전에는 agent·상태 조회·기록과 구동 차단 확인 범위에 머뭅니다.

## 시험 식별 및 사전 기준

| 항목 | 기록 |
|---|---|
| 시험 ID / 날짜 / 장소 / 담당 / 독립 정지 담당 | 미정 |
| 구성(공식 mitt_* + 팀 mitt_hardware, 실제/twin 구분) | 미정 |
| 지도 버전·해시 / 목표 좌표 / 준비 데이터 비용 | 미정 |
| 시험 단계 / 차량 ID / 노면 / 조명 / 하중 | 미정 |
| 코드·firmware 커밋 / launch / 환경 버전 | 미정 |
| 코드 기준 / 실제 flash와의 일치 확인자 | 소스는 팀 main `fe5c6ee`(E 업데이트 `e0c06b7`), W/S 병합 `2cf8036`. 실제 탑재 이미지·담당자 확인은 미정 |
| 실제 flash 이미지 파일 / SHA256 / build env·전체 flags / flash 시각 | 미정. source commit과 빌드 산출물 SHA256은 구분하여 둘 다 기록 |
| bench flag 존재 / 실제 권한·측정 경로 | 미확인. vehicle1 기본 6개: weak magnet, 50 ms LPF, single B, autozero, no RC/E-stop sense, 강제 조향 scale. 정확한 macro 이름·값은 [Teensy 계약](teensy-ros2-integration.md)과 대조 |
| `firmware_drive_verified` / `firmware_build_sha256` / 근거·확인자 | 기본 `false` / `unconfirmed`. 운영자 증빙이며 MCU 자동 인증 아님. 현재 bench 이미지는 정상 주행용으로 승인하지 않음 |
| `calibration_verified` / 조향 기준 / 거리/tick / 원자료·확인자 | 기본 `false`; 미정. firmware의 scale·영점 override와 host 값이 일치하는지 별도 확인 |
| ROS domain / localhost / 실제 overlay prefix | 실차 vehicle1은 11/0, 합성 시험은 source 이후 173/1 명시. 당시 실제 출력 기록 |
| 네이티브 선택 build/test 로그 / 패키지 목록 | 새 Ubuntu 22.04 노트북에서 미실행. `mitt_bench` 포함 10개 패키지. 이전 환경 결과를 전용하지 않고 해당 노트북의 실행 로그로 판정 |
| F710·전용 동글 ID / X 모드 / `/joy` mapping | 미정 |
| 일반·turbo·yaw scale / 실제 teleop parameter dump | 미정. 제한된 bench는 RB `enable_turbo_button=-1`, 일반 속도 plugin 0.5 m/s 이하. turbo yaw는 별도 기본값 1.0 rad/s이며 일반 scale 변경으로 제한되지 않음. 후진·저속 곡률은 별도 검증 |
| DBW publisher / 공식 controller·plugin 또는 임시 우회 경로 | 미정. `MittSystem`과 `cmd_vel_to_dbw` 동시 실행 금지; 우회 시연은 Merge 3 plugin 검증 아님 |
| Nav2·차량·정지 정책 YAML / 해시 | 미정 |
| 지도 작성·검증 bag 출처 / 평가 경로 분리 | 미정 |
| 센서 모델 / driver 버전 / 장착 / 캘리브레이션 / TF | RPLiDAR A2M4-R2; 현재 `sllidar_ros2`, 115200 baud·빈 scan_mode 기준. 본네트 실측 pose·TF 반영·가림 및 해당 실물 호환성 확인 필요 |
| 시계 동기 / 최대 동기 오차 | 미정 |
| status의 측정·추정 구분 | steering_angle: 센서/필터 여부, drive_ticks·wheel_speed: 실제 방향 측정 또는 effort 기반 추정, mode/fault: 실제 RC/E-stop 또는 합성 입력을 각각 기록 |
| 속도·조향·변화율 한계 | 미정 |
| 센서 age·상대 시각 오차·처리 지연 한계 | 미정 |
| 위치·yaw·횡오차·목표 오차 한계 | 미정 |
| 정지 판정 속도 / 최대 정지 지연·거리 / 여유 거리 | 미정 |
| 계획 반복 횟수 / 허용 실패·개입 횟수 | 미정 |
| 선행 단계 통과 증거 / 구동 허가 확인자 | 미정 |

## 검증 기록

실제 사용한 명령·입력 파일·분석 스크립트 버전과 결과 파일을 연결하세요.
`dbw_link_monitor`/`dbw_joy_check`는 수신 도구, `dbw_sensor_check`는 zero·parameter·선택적 EEPROM 변경 도구,
`dbw_steer_test`/`dbw_stale_test`는 직접 명령 도구로 구분합니다. 직접 명령 도구는 E 담당 격리 bench 회차에서만 사용하며
`MittSystem`·임시 `cmd_vel_to_dbw` 등 다른 DBW publisher와 동시에 실행하지 않습니다.

| 검사 | 재현 방법/입력 | 사전 통과 기준 | 실제 측정값 | 판정 | 증거 위치 |
|---|---|---|---|---|---|
| 실제 flash·flags·운영자 증빙 gate | E팀 빌드 산출물 해시·flash 기록·전체 flags 대조 | 미확인/bench profile이면 command 보류; 정상 실차 근거와 확인자 필요 | 미확인 | NOT RUN | 없음 |
| agent·status 수신만 확인 | 구동 차단 후 타입·QoS·stamp·주기·event 조회 | 관측 조건과 최대 공백 기록; arm·조향·정지 합격과 구분 | 미측정 | NOT RUN | 없음 |
| encoder 실제 방향·rollout | 양방향 독립 계측과 센서/count 경로 대조 | effort 부호 추정으로 대체하지 않음; 실제 거리/tick·부호 확인 | 미측정 | NOT RUN | 없음 |
| 실제 RC·E-stop sense 경로 | flash flags·배선과 독립 계측 대조 | 합성 입력·fault 0만으로 판정하지 않음 | 미측정 | NOT RUN | 없음 |
| global shutter·CameraInfo·내부 보정·scan overlay | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| 정상/yaw +5° TF replay 및 사각지대 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| 조향 load-side 보정·step/sweep·실제 PWM 주기 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| MCU reset / firmware hang·watchdog 구분 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| E-stop freewheel / neutral 복구 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| 카메라 방향·색상·주기·시각 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| RPLiDAR 거리·각도·주기·시각 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| 후륜축 pose·TF·독립 위치 오차 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| 영상-pose 동기 / 입력 중단 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| 계획 경로·곡률·지연·목표 정지 판정 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| 실제 센서 연결·구동 차단 상태 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| 장애물 정지 / scan 오류·복구 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| DBW 단위·부호·제한·watchdog | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| F710 X 모드·동글·실제 버튼/축 | 구동 차단 상태 `/joy` 개별 입력 관측 | 장치/동글 식별, 중립, index·부호 일치 | 미측정 | NOT RUN | 없음 |
| F710 → mux → 공식 controller → MittSystem | 선행 합격 후 wheels-off bench, joy/command/status 동시 기록 | 단일 DBW publisher, 실측 조향·구동 응답 | 미측정 | NOT RUN | 없음 |
| F710 deadman 해제·동글 상실·재연결 | 회차별 실제 정지·재허가 측정 | 사전 정지 지연/거리 기준, 자동 재출발 없음 | 미측정 | NOT RUN | 없음 |
| F710 명령 중 RC takeover | wheels-off bench에서 양 축 제어권 인계 | 실제 RC 우선권·fault/재허가·물리 정지 근거 | 미측정 | NOT RUN | 없음 |
| F710 일반/turbo 제한·후진·저속 고곡률 | launch parameter와 승인된 bench 경계값 대조 | plugin 운용 범위 일치; scale 조정만으로 판정하지 않음 | 미측정 | NOT RUN | 없음 |
| E-stop / RC override / 재허가 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| 수동 저속 정지거리·지연 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| 직선 / 곡선 경로 추종 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| 지도 목표 위치 navigation | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| scan 장애물 누락/오검출·사각지대·처리 지연 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| STOPPED 상태 유지·복구·운영자 재허가 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |
| Costmap 만료·stale 정지·명령 우회 차단 | 미정 | 미정 | 미측정 | NOT RUN | 없음 |

## 회차별 결과 (실패·중단 회차도 모두 기록)

| 회차 | 조건/경로/목표 좌표 | 목표 오차·횡오차 | 정지거리·지연 | 개입/충돌/이탈 | 판정·중단 원인 | bag/영상/계측 |
|---|---|---|---|---|---|---|
| 미실행 | 미정 | 미측정 | 미측정 | 미측정 | NOT RUN | 없음 |

## 최종 판단

- 전체 시도/성공/실패/중단 횟수: 미측정
- 성공률 및 평균·p95·최댓값의 표본 수/분석 방법: 미정
- 독립 위치/속도 계측 유무와 측정 한계: 미정
- 현장 관측 보고와 직접 확보한 bag·영상·계측 근거의 구분: 미정
- 실제 flash 확인 상태 / bench 제한 / command 발행 허용 범위: 미정
- 결함·조치·복구·재허가 이력: 미정
- 재시험 범위: 미정
- 최종 판정 및 확인자: NOT RUN / 미정

관련 절차: [현행 공식 스택 구조](architecture.md), [실차 시험·현장 인계·기록 방법](real-world-test-guide.md).

- F710 LB 해제 시험 시 RB도 해제했는가: ____
- 제한된 bench에서 `enable_turbo_button=-1` 적용 및 RB 비활성 확인 증거: ____
