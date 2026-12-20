# Gate: SLAM loop

**vehicle 1 · Software & Autonomy · 담당 김민준 · 지도 분석은 Simulation & Validation(김동규, 2026-12-20)**

| | |
|---|---|
| Target | **≥ 30 m 폐루프**, 같은 벽을 다시 봤을 때 **≤ 10 cm**(벽이 두 겹이 아님), 저장한 지도가 **Nav2에서 수정 없이** 열림 |
| 근거 문서 | 최종 시연 공지 §4 Step 2와 §6, `docs/build/08-autonomous.md` §8.2 |
| Measured | loop 길이: **30 m 초과(팀장 김동규가 현장에서 확인, 경로 기록 없음).** 벽: 저장한 지도의 직선 벽 5곳 9.45 m에서 **두께 중앙값 10 cm, 10 cm 이하인 곳 68%, 15 cm 18%, 20 cm 이상 14%.** 두 줄로 갈라져 그려진 벽은 없다. Nav2: 이 지도로 12/20에 goal 주행을 했다 |
| Trials | 지도 1개(12/19 20:27 저장). Nav2 goal 3회 중 3회 도착(12/20) |
| 판정 | **부분 통과.** 지도는 저장됐고 Nav2에서 쓰였다. loop 길이는 기록으로 증명하지 못했고, 벽은 전 구간이 10 cm 이내라고 말할 수 없다 |

## 장소

로비가 아니라 연구실 바닥이다. 지도의 빈 공간은 47.6 m², 바깥 크기 13.35 × 11.20 m다(지도에서 계산).

## 절차

```bash
export MITT_VEHICLE=1
source ros2_ws/setup_env.sh
ros2 launch mitt_bringup sensor_mapping.launch.py vehicle:=1 rviz:=true
scripts/save_map.sh test_course
```

12/19에는 차가 스스로 구동하지 못해 **사람이 손으로 밀어** loop를 돌았다(팀장이 현장에서 확인). `sensor_mapping.launch.py`는 wheel odometry 없이 LiDAR scan matching으로 위치를 잡는다.

## 저장한 지도와 차를 놓는 방법

- 지도: `config/maps/test_course_20261219_202702.pgm`, `.yaml`(원본)과 `_clean`(작은 잡음 제거)을 commit했다. 409 × 233 cell, 0.05 m/cell.
- 차를 지도에 놓는 방법: `scripts/drive.sh`를 띄운 뒤 RViz의 2D Pose Estimate로 차의 실제 위치와 방향을 찍는다. 시작 위치를 바닥에 표시해 둔 기록은 없다.

## 결과

### 벽 두께 (저장한 지도에서 계산)

loop를 돌며 같은 벽을 다시 봤을 때 위치가 흘렀다면 그 벽은 두껍게, 또는 두 줄로 그려진다. 그래서 직선 벽 5곳을 골라, 벽을 가로지르는 방향으로 occupied cell이 차지한 폭을 열마다 쟀다.

```bash
python3 docs/build/records/vehicle1/tools/map_wall_check.py \
  config/maps/test_course_20261219_202702.yaml out.png
```

| 벽 | 길이 | 1 cell (5 cm) | 2 cell (10 cm) | 3 cell (15 cm) | 4 cell 이상 | 중앙값 |
|---|---:|---:|---:|---:|---:|---:|
| A 아래 벽, 오른쪽 | 3.65 m | 27 | 28 | 11 | 7 | 10 cm |
| B 아래 벽, 왼쪽 | 2.45 m | 6 | 26 | 9 | 8 | 10 cm |
| C 위 벽, 왼쪽 | 1.50 m | 3 | 12 | 12 | 3 | 12 cm |
| D 위 벽, 오른쪽 | 0.75 m | 5 | 6 | 1 | 2 | 10 cm |
| E 왼쪽 벽 | 1.15 m | 7 | 8 | 1 | 7 | 10 cm |
| **합 (189열, 9.45 m)** | | **68%** (10 cm 이하) | | **18%** | **14%** | **10 cm** |

![벽 두께](data/map_wall_check_20261219.png)

- 두 줄로 떨어져 그려진 벽은 다섯 곳 어디에도 없다.
- 벽 A와 B에서는 벽이 중간에 1~2 cell(5~10 cm) 어긋나 이어진 곳이 보인다. 3 cell인 열의 대부분이 이 겹치는 구간이다.
- 4 cell 이상인 열은 벽의 끝, 모서리, 벽에 붙은 물체가 있는 곳에 몰려 있다. 벽 자체가 두꺼워진 것인지 물체인지는 지도만으로 가르지 못한다.

### 이 분석이 말하지 않는 것

- **loop 길이.** 지도에는 차가 지나간 경로가 없다. 30 m를 넘었다는 것은 팀장이 현장에서 본 것이고, 거리를 잰 기록과 bag은 남기지 않았다.
- **보정 전의 drift.** slam_toolbox가 loop closure로 지도를 고친 뒤의 결과다. 고치기 전에 얼마나 흘렀는지는 보이지 않는다.
- **실제 치수와의 일치.** 벽 사이의 거리를 줄자로 재서 지도와 비교하지 않았다.
- 읽을 수 있는 가장 작은 단위가 1 cell(5 cm)이다. 벽을 다섯 곳 고른 것은 사람이 눈으로 했다.
- 벽 오차의 값은 위 지도 분석(김동규, 12/20)을 이 gate의 결과로 쓴다. mapping 중의 RViz 화면은 남기지 않았다.

### Nav2에서 지도를 연 결과

`_clean` 지도를 `scripts/drive.sh map:=...`로 열어 12/20에 Nav2 goal 주행을 했다. 최종 코드로 3회 시도해 3회 도착했다(전진 2, 후진 1). 지도 파일을 손으로 고치지 않았다(`scripts/clean_map.py`가 만든 `_clean`은 작은 잡음만 지운다).

## Twin에서 잰 값 (12/21, 실차 아님)

실차 판정은 위 그대로다. vehicle 1의 twin으로 30 m가 넘는 loop를 돌린 값을 따로 적는다(김동규). 자세한 것은 [twin-gates-2026-12-21](../../evidence/twin-gates-2026-12-21/README.md)에 있다.

| | Twin의 값 |
|---|---|
| Loop 길이 | 실제 경로 32.77 m, 한 바퀴 (1회) |
| SLAM 위치와 실제 위치의 차이 | 중앙값 0.5 cm, 최대 1.7 cm, 끝에서 0.1 cm |
| 저장한 지도의 벽과 실제 벽면 | 벽 cell 2144개의 중앙값 3.5 cm, 최대 4.9 cm, 10 cm 이내 100% |

- 방은 실제로 없는 방이다(16 m × 11 m, 가운데 블록). 연구실 지도는 벽까지의 여유가 최대 1.81 m라 30 m loop가 들어가지 않았다.
- 평평한 벽과 잡음 없는 LiDAR, 실제 위치를 보고 따라간 경로다. 실차의 loop보다 쉽다.

## 원자료

- 지도: `config/maps/test_course_20261219_202702.pgm`, `.yaml`, `_clean.pgm`, `_clean.yaml`
- 분석: [tools/map_wall_check.py](tools/map_wall_check.py), [data/map_wall_check_20261219.txt](data/map_wall_check_20261219.txt), [data/map_wall_check_20261219.png](data/map_wall_check_20261219.png)
- bag, RViz 화면: 없음
