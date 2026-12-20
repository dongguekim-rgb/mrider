# Gate: odometry drift와 heading

**vehicle 1 · Software & Autonomy · 담당 김민준**

> 미측정 이유는 담당자가 발표자료로 보고한 것이다. 이 파일은 그 내용과 저장소의 보정 원자료를 팀장(김동규)이 2026-12-20에 옮겨 적었다.

| | |
|---|---|
| Target | 20 m 직진에서 **drift ≤ 2%**, 닫힌 20 m figure-8 뒤 **heading 오차 ≤ 5°** |
| 근거 문서 | 최종 시연 공지 §6, `docs/course/weeks/w14.md` |
| Measured | 직진: **미측정.** figure-8: **미측정.** 거리 환산 보정만 했다: 0.01866 m/tick, 5 m 3회의 편차 ±1.5% |
| Trials | 20 m 직진 0, figure-8 0. 보정 3회(각 5 m) |
| 판정 | **미측정** |

## 재지 못한 이유

- **20 m 직진.** 조향각 문제로 20 m 동안 직진을 유지하지 못했다. drift를 숫자로 내지 못했고, 시간이 없어 시연 준비로 넘어갔다(담당자 보고).
- **figure-8.** 최소 회전 반경이 2.10 m라 figure-8을 돌 공간을 찾지 못했다. 조향 각도 센서 문제로 12/19에 카메라 조향을 넣기 전까지 차가 바닥에서 구동하지 못했고, 그 뒤에는 시간이 없었다(담당자 보고).

## 한 것: 거리 환산 보정

차를 손으로 밀어 5 m를 세 번 가고 encoder tick의 변화를 적었다(2026-12-19, `config/calibration/odom.yaml`).

| 회 | 거리 | tick | m/tick | 평균과의 차이 |
|---:|---:|---:|---:|---:|
| 1 | 5.0 m | 268 | 0.018657 | 0.0% |
| 2 | 5.0 m | 264 | 0.018939 | +1.5% |
| 3 | 5.0 m | 272 | 0.018382 | −1.5% |
| 합 | 15.0 m | 804 | **0.01866** | |

- 0.01866 m/tick을 Teensy의 `drive_m_per_tick`에 넣고 EEPROM에 저장했다. `mitt_hardware/config/vehicles.yaml`의 `meters_per_tick`도 같은 값이다.
- 바퀴 반지름 0.101 m와 손으로 돌린 한 바퀴 36 tick에서 계산한 값은 0.01763 m/tick이다. 밀어서 잰 값과 5.5% 다르다. 밀어서 잰 값을 쓴다.
- tick 하나가 약 1.9 cm이므로 5 m에서 tick 하나는 0.37%다.

**이것은 gate의 측정이 아니다.** 같은 거리를 세 번 밀었을 때 tick 수가 ±1.5% 안에서 반복된다는 것까지만 말한다. 20 m를 스스로 주행한 뒤 odometry가 말하는 거리와 줄자의 차이는 재지 않았다.

## Twin에서 잰 값 (12/21, 실차 아님)

실차 판정은 위의 "미측정" 그대로다. 같은 두 시험을 vehicle 1의 twin에서 돌린 값을 따로 적는다(김동규). 자세한 것은 [twin-gates-2026-12-21](../../evidence/twin-gates-2026-12-21/README.md)에 있다.

| | Twin의 값 | 횟수 |
|---|---|---:|
| 20 m 직진 | 실제 20.02 m, wheel odometry 20.03 m. drift 0.002% | 3 |
| 닫힌 figure-8 (반경 2.21 m 원 두 개, 실제 경로 27.54 m) | 끝의 heading 오차 0.02°. 주행 중 최대 6.26°, 끝의 위치 오차 0.47 m(1.7%) | 3 |

- twin에는 바퀴 미끄러짐, encoder 분해능, 카메라 조향의 지연이 없다. 이 값으로 실차 gate를 판정하지 않는다.
- figure-8은 좌우 원의 heading 오차가 서로 상쇄되어 끝의 값이 작게 나온다. 실차에서 잴 때는 끝의 위치도 함께 적는다.

## 조건

- 날짜: 2026-12-19. 장소: 연구실 바닥.
- 구동 encoder는 Hall B 한 채널만 쓴다(Hall A는 자석을 감지하지 못한다). 방향은 측정하지 못하고 구동 명령의 부호로 추정한다.
- IMU가 검출되지 않아 EKF는 wheel odometry만 쓴다(`imu:=false`). heading은 조향각과 wheel odometry에서만 나온다.

## 원자료

- [config/calibration/odom.yaml](../../../../config/calibration/odom.yaml): 보정 3회의 거리와 tick
- 20 m 직진과 figure-8의 bag: 없음(하지 않았다)
