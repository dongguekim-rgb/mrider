# Twin의 조향 한계를 실차 값으로 낮춰 다시 주행 — 2026-12-21

**vehicle 1 · Simulation & Validation(김동규)**

twin은 조향 한계로 추정값 22.5°를 쓴다. 실차의 값은 바퀴에서 직접 재지 못했고, 측정한 최소 회전 반경 2.10 m에서 계산한 약 14.2°와 핸들 마커로 읽은 약 ±16°가 있다([gate-twin-vs-vehicle.md](../../records/vehicle1/gate-twin-vs-vehicle.md)). 그래서 twin의 한계를 **14.2°로 낮춰 같은 주행을 다시 하고**, 22.5°일 때와 비교했다.

> **main의 설정은 바꾸지 않았다.** `vehicles/vehicle1.yaml`은 실차도 함께 쓰는 파일이고 14.2°는 측정이 아니라 계산값이다. `tools/run_limit.sh`가 실행하는 동안만 `steer_limit_deg`를 넣었다가 끝나면 되돌린다.

## 결과

| | 한계 22.5° (지금의 twin) | 한계 14.2° | 실차 |
|---|---|---|---|
| 끝까지 꺾고 돈 원의 반경(`base_link`, Gazebo의 실제 위치) | **1.40 m** (좌우 같음) | **2.25 m** (좌우 같음) | 2.10 m(좌), 1.96 m(우), 줄자 |
| 실차의 2.10 m와의 차이 | −33% | **+7%** | |
| 창고 world, SLAM + Nav2, goal 2개 (11/28과 같은 주행) | 둘 다 Goal succeeded. 경로 18.09 m | 둘 다 Goal succeeded. 경로 **22.30 m** | |
| 그 주행에서 조향한 시간 / 그중 14.2°를 넘은 시간 | 54.9초 / **28.7초** | 78.6초 / 0초 | |
| 실차 지도 world, AMCL + Nav2, 전진·후진 goal (12/20과 같은 주행) | 둘 다 Goal succeeded. 경로 3.88 m, 가장 큰 조향각 **12.5°** | 둘 다 Goal succeeded. 경로 3.77 m | |

각 칸은 1회 실행이다.

![조향 한계 22.5°와 14.2°](twin_steer_limit.png)

## 읽으면

- **한계를 14.2°로 낮추면 twin의 회전 반경이 2.25 m가 되어 실차의 2.10 m와 7% 차이다.** 22.5°에서는 1.40 m로 33% 작았다. "twin 대 실차 10% 이내" gate의 조향 범위 항목은 이 값을 넣으면 닫힌다.
- **창고 world의 goal 2개는 14.2°에서도 도착했다.** 대신 경로가 18.09 m에서 22.30 m로 23% 길어졌다. 22.5°일 때는 조향한 시간의 절반(28.7초)이 실차가 꺾지 못하는 각도였다.
- **실차 지도 world의 12/20 주행은 한계의 영향을 받지 않았다.** 22.5°로 돌았을 때도 가장 큰 조향각이 12.5°였다. 그 결과는 실차의 조향 한계 안에서 나온 것이다.
- Nav2의 경로 계획은 두 경우 모두 같은 회전 반경 2.21 m를 쓴다(측정값 2.10 m에 여유). 달라지는 것은 경로를 따라갈 때 twin이 꺾을 수 있는 각도다.

## 주의할 것

- **공식의 값과 twin의 값이 다르다.** wheelbase ÷ tan(각도)는 22.5°에서 1.29 m, 14.2°에서 2.10 m를 주는데 twin은 1.40 m와 2.25 m로 돌았다. 끝까지 꺾으면 좌우 바퀴가 둘 다 한계 각도에 멈춰 같은 각도가 되기 때문으로 보인다(확인하지 않았다). 보고서와 발표자료의 "22.5°는 반경 1.29 m"는 공식의 값이다.
- **14.2°는 계산값이다.** 바퀴 각도를 직접 잰 것이 아니다. 우회전 쪽 계산값은 15.3°이고 핸들 마커로는 약 ±16°다. 16°를 넣으면 twin의 반경은 2.25 m보다 작아진다. 돌려 보지 않았다.
- "Goal succeeded"는 goal에서 0.6 m 안에 섰다는 뜻이다(`xy_goal_tolerance`). 네 goal 모두 0.5~0.6 m 못 미쳐 멈췄다.
- 조향 속도와 지연은 바꾸지 않았다. twin에는 카메라 조향의 약 100 ms가 없다.

## 파일

- [summary.txt](summary.txt): 숫자 전부
- `data/lock_22.5.csv`, `data/lock_14.2.csv`: 끝까지 꺾고 돈 원. 실제 위치와 좌우 조향 관절 각도
- `data/depot_*`, `data/course_*`: 두 Nav2 주행의 위치(`map → base_link`), 조향 관절 각도, goal 결과
- `tools/run_limit.sh`, `tools/lock_circle.py`, `tools/analyze_limit.py`

```bash
T=docs/build/evidence/twin-steer-limit-2026-12-21/tools
bash $T/run_limit.sh stock /tmp/l/stock     # 22.5도, 약 12분
bash $T/run_limit.sh 14.2  /tmp/l/v142      # 14.2도, 약 12분
python3 $T/analyze_limit.py 22.5=/tmp/l/stock 14.2=/tmp/l/v142
```
