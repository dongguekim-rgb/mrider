# Twin in the world made from the real map — 2026-12-20

**vehicle 1 · Simulation & Validation(김동규)**

12/19에 vehicle 1로 저장한 지도를 Gazebo world로 바꾸고, 그 안에서 twin을 같은 지도로 localize해 Nav2 goal 두 개(전진, 후진)를 주행시켰다.

| | |
|---|---|
| World | `ros2_ws/src/mitt_sim/worlds/test_course.sdf`. `scripts/map_to_world.py`가 `config/maps/test_course_20261219_202702_clean.yaml`에서 생성 |
| 벽 | 지도의 occupied cell 1456개(0.05 m)를 상자 508개로 합침, 높이 1.0 m |
| 좌표 | world와 지도가 같은 좌표. twin을 지도의 (0.7, −1.0)에 세우고 같은 값을 AMCL의 초기 위치로 줌 |
| 실행 | headless, 1회. `tools/run_test_course.sh` |

## 결과

| | goal | 멈춘 곳 | goal까지 | 이동 | 후진 명령의 비율 | Nav2 |
|---|---|---|---:|---:|---:|---|
| 1 전진 | (3.5, −1.4) | (2.93, −1.38) | 0.57 m | 2.36 m | 0% | Goal succeeded |
| 2 후진 | (1.0, −1.0) | (1.55, −1.07) | 0.56 m | 1.46 m | 86% | Goal succeeded |

- 이동 거리 합 3.82 m, sim 시간 91.8초. 명령 속도는 최대 ±0.30 m/s.
- 벽 cell에 가장 가까웠던 거리 1.03 m(`base_link` 기준). 충돌 없음.

![twin의 경로](twin_test_course.png)

## 읽을 때 주의할 것

- **두 goal 모두 0.6 m 가까이 못 미쳐 멈췄다.** `nav2_params.yaml`의 `xy_goal_tolerance`가 0.6 m라서 Nav2는 이것을 도착으로 본다. upstream이 정한 값이고 고치지 않았다. "Goal succeeded"는 goal 지점에 섰다는 뜻이 아니다.
- **1회 실행이다.** 반복하지 않았다.
- **연구실이지 시연 장소(로비)가 아니다.** 벽은 12/19에 LiDAR가 0.40 m 높이에서 본 것뿐이고, 지도의 unknown 영역은 world에서 빈 공간이다.
- **twin은 추정값 조향 한계 22.5°를 쓴다.** 실차는 약 14.2°로 계산된다(보고서 4절). 이 경로는 거의 직선이라 그 차이가 드러나지 않는다.
- twin의 LiDAR는 URDF의 sim용 모델이다. 실차 LiDAR의 잡음, 차체 반사, scan mask는 들어 있지 않다.
- 실차의 12/20 주행(전진 2, 후진 1)과 같은 경로가 아니다. 실차 주행의 goal 좌표는 기록하지 않았다.

## 테스트

- `mitt_bringup/test/test_world_from_map.py`(4개): world 파일이 생성 스크립트의 출력과 같은지, 벽 상자를 지도 격자에 다시 그리면 occupied cell과 정확히 같은지.
- `mitt_bringup/test/test_twin_test_course.py`(2개): twin을 이 world에 띄워 LiDAR가 벽을 보는지, 속도 명령에 움직이는지. Gazebo가 필요하고 CI에서는 건너뛴다. 로컬에서 24초.

## 파일

- [summary.txt](summary.txt), [goals.txt](goals.txt): 숫자
- [pose.csv](pose.csv), [cmd_vel.csv](cmd_vel.csv): 원자료(지도 좌표의 위치, 속도 명령)
- [tools/run_test_course.sh](tools/run_test_course.sh), [tools/plot_run.py](tools/plot_run.py)

```bash
bash docs/build/evidence/test-course-twin-2026-12-20/tools/run_test_course.sh /tmp/tc
python3 docs/build/evidence/test-course-twin-2026-12-20/tools/plot_run.py /tmp/tc/run.pkl \
  config/maps/test_course_20261219_202702_clean.yaml /tmp/tc
```
