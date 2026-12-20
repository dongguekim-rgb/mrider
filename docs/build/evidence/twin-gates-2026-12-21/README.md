# Twin으로 잰 주행 gate 세 개 — 2026-12-21

**vehicle 1 · Simulation & Validation(김동규)**

실차로 재지 못한 gate 세 개(20 m 직진 drift, figure-8 뒤 heading, 30 m SLAM loop)를 vehicle 1의 **twin**에서 쟀다.

> **이것은 실차 값이 아니다.** 세 gate는 실차를 재라는 것이고, 실차 기록의 판정은 그대로 "미측정"(odometry, heading)과 "부분 통과"(SLAM)다. 여기의 숫자는 twin의 값이고, 측정 절차와 분석이 동작한다는 것, 그리고 실차를 잴 때 비교할 기준을 보여 준다.

기준이 되는 "실제 위치"는 Gazebo가 가진 모델의 위치다(`/world/<이름>/dynamic_pose/info`). 속도 명령은 0.30 m/s(실차 Nav2의 제한과 같음)이고, 모두 headless로 돌렸다.

## 결과

| Gate | 목표 | Twin에서 잰 값 | 횟수 |
|---|---|---|---:|
| Odometry, 20 m 직진 | drift ≤ 2% | 실제 20.02 m, wheel odometry 20.03 m. **drift 0.002%** (EKF 0.003%). 옆으로 벗어난 거리 0.0 cm | 3 |
| Heading, 닫힌 figure-8 | ≤ 5° | 실제 경로 27.54 m 뒤 heading 오차 **0.02°** (wheel odometry), 0.00° (EKF) | 3 |
| SLAM loop | ≥ 30 m, 벽 10 cm 이내 | 실제 경로 **32.77 m**를 한 바퀴. SLAM 위치와 실제 위치의 차이: 중앙값 0.5 cm, 최대 1.7 cm, 끝에서 0.1 cm. 저장한 지도의 벽 cell 2144개가 실제 벽면에서 중앙값 3.5 cm, 최대 4.9 cm, **10 cm 이내 100%** | 1 |

세 번의 반복은 값이 거의 같다. 시뮬레이션에는 바닥과 바퀴의 차이가 없어서다. 반복이 보여 주는 것은 흩어짐이 아니라 재현된다는 것뿐이다.

![figure-8과 SLAM loop](twin_gates.png)

## Figure-8에서 드러난 것

끝에서의 heading 오차는 0.02°지만, **주행 중에는 wheel odometry의 heading이 최대 6.26° 틀렸다.** 왼쪽 원에서 생긴 오차가 오른쪽 원에서 반대로 생겨 끝에서는 상쇄된다. 그 결과 heading은 닫히고 위치는 닫히지 않는다: 끝에서 wheel odometry의 위치는 실제와 0.47 m(경로의 1.7%) 다르다(그림 왼쪽의 아래 원).

- gate는 끝의 heading만 묻기 때문에 이 오차를 보지 못한다. 실차에서 figure-8을 잴 때는 끝의 위치도 함께 적어야 한다.
- twin의 EKF는 시뮬레이션의 IMU를 함께 쓰기 때문에 위치 오차가 0.01 m다. **vehicle 1에는 IMU가 없어(`imu:=false`) EKF가 wheel odometry만 쓴다.** 그래서 실차에 해당하는 것은 wheel odometry 쪽 숫자다.
- 원인은 확인하지 않았다. 조향각으로 계산한 회전과 twin이 실제로 돈 회전이 다르다는 것까지만 보았다.

## 읽을 때 주의할 것

- **Twin에는 실차의 오차 원인이 없다.** 바퀴 미끄러짐, encoder 한 채널(Hall B)과 그 분해능(0.01866 m/tick), 카메라 조향의 지연 약 100 ms, 조향 유격, 바닥의 기울기. 직진 drift 0.002%는 실차에서 기대할 값이 아니다. 실차의 거리 보정만 해도 ±1.5% 흩어졌다([gate-odometry.md](../../records/vehicle1/gate-odometry.md)).
- **Figure-8은 20 m가 아니라 27.5 m다.** 20 m짜리는 반경 1.59 m가 필요한데 vehicle 1은 2.10 m보다 작게 돌지 못한다. 반경 2.21 m(Nav2가 계획에 쓰는 값)의 원 두 개를 open loop로 돌았다. 명령은 27.8 m, 실제 경로는 27.54 m이고 끝은 출발점에서 0.46 m 떨어졌다.
- **SLAM loop의 방은 실제로 없는 방이다.** 16 m × 11 m 방 가운데에 6 m × 2 m 블록을 둔 `loop_room.sdf`다. 연구실 지도로 만든 `test_course.sdf`는 벽까지의 여유가 최대 1.81 m라 30 m loop가 들어가지 않았다. 평평한 벽과 잡음 없는 LiDAR라서 실제 복도보다 쉽다.
- SLAM loop는 실제 위치를 보고 경로를 따라가게 했다(pure pursuit). Nav2로 주행한 것이 아니다. `slam_toolbox`의 log에 loop closure를 알리는 줄은 없었다. 닫혔다는 근거는 끝에서의 위치 차이 0.1 cm와 지도의 벽이 한 겹이라는 것이다.
- 벽 cell의 거리 3.5 cm는 cell 크기 5 cm에서 오는 값에 가깝다(cell 중심 기준, 하한 2.5 cm).
- SLAM 위치는 tf의 가장 최근 값을 읽었다. 실제 위치와 시각이 최대 0.1초쯤 어긋날 수 있고, 0.30 m/s에서 3 cm에 해당한다.

## 파일

- [summary.txt](summary.txt): 숫자 전부
- `data/straight_1~3.csv`, `data/fig8_1~3.csv`, `data/loop.csv`: 원자료. 20 Hz로 시각, 실제 위치, wheel odometry, EKF, 명령, SLAM 위치
- `data/twin_slam_map.pgm`, `.yaml`: SLAM loop 끝에 저장한 지도
- `tools/gate_drive.py`(주행과 기록), `tools/run_gates.sh`(실행), `tools/analyze_gates.py`(숫자와 그림)
- `tools/open_floor.sdf`(벽 없는 바닥), `tools/make_loop_room.py` → `tools/loop_room.sdf`, `tools/loop_waypoints.txt`

```bash
T=docs/build/evidence/twin-gates-2026-12-21/tools
bash $T/run_gates.sh open /tmp/g/open      # 직진 3회, figure-8 3회 (약 10분)
bash $T/run_gates.sh slam /tmp/g/slam      # SLAM loop 1회 (약 4분)
python3 $T/analyze_gates.py /tmp/g/open /tmp/g/slam /tmp/g/out
# 커밋된 원자료로 숫자만 다시 계산:
python3 $T/analyze_gates.py docs/build/evidence/twin-gates-2026-12-21/data \
  docs/build/evidence/twin-gates-2026-12-21/data /tmp/g/out
```
