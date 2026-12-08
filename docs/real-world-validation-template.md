# 실환경 시험 기록 양식 — 복사 후 작성

기본 판정은 **NOT RUN**입니다. 실제 속도·거리 계측을 명령값이나 검증되지 않은 상태값으로 대신하지 않습니다.
선택한 구성에 해당하지 않는 항목은 N/A와 사유를 기록하며, 미실행 필수 항목은 NOT RUN으로 남깁니다.
2026-12-08 기준 [Week 13](course/weeks/w13.md)의 **F710 경로** 검증 항목을 반영했습니다.
12/07 현장 결과가 있으면 해당 날짜·소스·bag·측정값을 기입하며, 문서 갱신을 시험 성공으로 기록하지 않습니다.

## 시험 식별 및 사전 기준

| 항목 | 기록 |
|---|---|
| 시험 ID / 날짜 / 장소 / 담당 / 독립 정지 담당 | 미정 |
| 구성(공식 mitt_* + 팀 mitt_hardware, 실제/twin 구분) | 미정 |
| 지도 버전·해시 / 목표 좌표 / 준비 데이터 비용 | 미정 |
| 시험 단계 / 차량 ID / 노면 / 조명 / 하중 | 미정 |
| 코드·firmware 커밋 / launch / 환경 버전 | 미정 |
| 실제 flash된 firmware hash / E팀 소스와 일치 확인자 | 미정. 후보는 E팀 `electrical/firmware`의 `f89ed8ecb90aa12a0b83f921df7fd62961e345a0`, 실제 탑재 버전은 별도 확인 |
| F710·전용 동글 ID / X 모드 / `/joy` mapping | 미정 |
| 일반·turbo·yaw scale / 실제 teleop parameter dump | 미정. 일반·turbo 모두 현 plugin 0.5 m/s 이하, 후진·저속 곡률은 별도 검증 |
| DBW publisher / 공식 controller·plugin 또는 임시 우회 경로 | 미정. `MittSystem`과 `cmd_vel_to_dbw` 동시 실행 금지; 우회 시연은 Merge 3 plugin 검증 아님 |
| Nav2·차량·정지 정책 YAML / 해시 | 미정 |
| 지도 작성·검증 bag 출처 / 평가 경로 분리 | 미정 |
| 센서 모델 / driver 버전 / 장착 / 캘리브레이션 / TF | RPLiDAR A2M4-R2; 현재 `sllidar_ros2`, 115200 baud·빈 scan_mode 기준. 본네트 실측 pose·TF 반영·가림 및 해당 실물 호환성 확인 필요 |
| 시계 동기 / 최대 동기 오차 | 미정 |
| 속도·조향·변화율 한계 | 미정 |
| 센서 age·상대 시각 오차·처리 지연 한계 | 미정 |
| 위치·yaw·횡오차·목표 오차 한계 | 미정 |
| 정지 판정 속도 / 최대 정지 지연·거리 / 여유 거리 | 미정 |
| 계획 반복 횟수 / 허용 실패·개입 횟수 | 미정 |
| 선행 단계 통과 증거 / 구동 허가 확인자 | 미정 |

## 검증 기록

실제 사용한 명령·입력 파일·분석 스크립트 버전과 결과 파일을 연결하세요.

| 검사 | 재현 방법/입력 | 사전 통과 기준 | 실제 측정값 | 판정 | 증거 위치 |
|---|---|---|---|---|---|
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
- 결함·조치·복구·재허가 이력: 미정
- 재시험 범위: 미정
- 최종 판정 및 확인자: NOT RUN / 미정

관련 절차: [현행 공식 스택 구조](architecture.md), [실차 시험](real-world-test-guide.md), [12/07 Merge 3](merge3-2026-12-07.md).

- F710 LB 해제 시험 시 RB도 해제했는가: ____
- 제한된 bench에서 `enable_turbo_button=-1` 적용 및 RB 비활성 확인 증거: ____
