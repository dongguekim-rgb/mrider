# Gate: `colcon build && colcon test`

**vehicle 1 · Simulation & Validation · 2026-12-20 · main에 PR #8(PR #7 포함), #9, #10을 merge하고 world 테스트를 더한 최종 상태**

| | |
|---|---|
| Target | 깨끗하게 통과하고, 테스트가 linter가 아닌 것을 검증한다 |
| Measured | build: 10개 패키지 모두 성공. `colcon test`: **370개 중 실패 65, skip 4**. 실패 65건은 전부 linter(flake8, pep257)이고 **기능 테스트의 실패는 0** |
| Trials | 로컬 1회(2026-12-20, 최종 main). 그 전 상태: 로컬 1회(12/19, 315개 중 linter 63건 실패), GitHub Actions(main `52c48d2`와 그 뒤의 push마다 성공) |
| 판정 | **부분 통과.** build와 기능 테스트는 통과. `colcon test` 전체는 linter 때문에 깨끗하지 않다 |

## 절차와 조건

```bash
cd ros2_ws && source setup_env.sh
colcon build --symlink-install
colcon test
colcon test-result --all
```

- Ubuntu 22.04 (WSL2), ROS 2 Humble, Gazebo Harmonic 8.15.0. `gz_ros2_control`은 source build(`c88a5fd`).
- 10개 패키지: `gz_ros2_control`, `mitt_bench`, `mitt_bringup`, `mitt_control`, `mitt_description`, `mitt_hardware`, `mitt_localization`, `mitt_msgs`, `mitt_navigation`, `mitt_sim`.

## 결과

**패키지별** ([data/colcon_test_summary_by_package.txt](data/colcon_test_summary_by_package.txt))

| 패키지 | 테스트 | 실패 | 실패한 것 |
|---|---:|---:|---|
| mitt_bringup | 131 | 26 | flake8 17, pep257 7 등. launch 파일의 형식 |
| mitt_description | 41 | 29 | pep257 28 (`config/vehicle_config.py`) |
| mitt_navigation | 19 | 7 | flake8 4, pep257 1 등 (`nav2.launch.py`) |
| mitt_control | 15 | 3 | pep257 2 (`joy_dbw.launch.py`) |
| mitt_hardware | 82 | 0 | |
| mitt_localization | 50 | 0 | |
| mitt_bench | 22 | 0 | |
| mitt_msgs, mitt_sim | 10 | 0 | |
| **합** | **370** | **65** | **전부 linter(flake8, pep257)** |

실패 수에는 linter 결과 파일의 건수(59)와, 그 linter를 돌린 ctest 항목이 실패로 한 번 더 세어진 것(6)이 함께 들어 있다([data/colcon_test_result_all.txt](data/colcon_test_result_all.txt)).

**12/20에 고친 기능 테스트 1개.** PR #8을 merge한 직후 `mitt_hardware`의 `test_controller_round_trip`이 실패했다. `vehicles.yaml`의 vehicle 1 `firmware_drive_verified`가 12/19 주행 build로 `true`가 됐는데 테스트는 `false`를 기대하고 있었다. 테스트가 `vehicles.yaml`의 값과 URDF를 비교하도록 고쳤고, 그 뒤 실패 0이다.

linter가 실패한 파일은 대부분 `vehicle_config.py`, `sim.launch.py`, `real.launch.py`, `nav2.launch.py`다(12/19 기준 63건 중 53건). 이 네 파일은 세 팀이 함께 쓰는 파일이고 fork에서 형식을 고치지 않았다.

**`mitt_bringup`의 기능 테스트** ([data/colcon_functional_tests.txt](data/colcon_functional_tests.txt))

| 파일 | 확인하는 것 | 결과 |
|---|---|---|
| `test_vehicle_geometry.py` | vehicle 0~3: URDF 생성, wheelbase·track·wheel radius·조향 한계가 overlay와 일치, 컨트롤러 파일이 URDF와 일치, Nav2가 측정 회전 반경의 5% 위로 계획, inflation이 footprint를 덮음, 잘못된 입력 거부 | 46개, 실패 0, skip 3 |
| `test_launch_refusal.py` | `sim.launch.py`, `nav2.launch.py`, `real.launch.py`가 잘못된 조건에서 아무것도 띄우지 않고 거부 | 5개, 실패 0, xfail 1 |
| `test_mapping_launch.py` | mapping launch의 구성 | 21개, 실패 0 |
| `test_world_from_map.py` | `test_course.sdf`가 생성 스크립트의 출력과 같은지, 벽 상자가 지도의 occupied cell과 cell 단위로 일치하는지, 벽이 scan 높이(0.40 m)보다 높은지 | 4개, 실패 0 |
| `test_twin_test_course.py` | **Gazebo를 띄운다.** vehicle 1 twin을 `test_course.sdf`에 띄워 LiDAR가 벽을 보는지, 0.3 m/s 명령에 0.5 m 넘게 움직이는지 | 2개, 실패 0 (로컬 24초). CI에서는 건너뜀 |

- skip: vehicle 2와 3의 `min_turning_radius`가 upstream에 없다.
- xfail 1: `real.launch.py`가 거부하고도 exit status 0으로 끝난다. upstream에 수정 PR(jrkwon/mrider #6)을 냈으나 merge되지 않고 닫혔다. upstream 코드는 그대로다.

## CI

`.github/workflows/workspace.yml`. functional test 단계가 실패하면 job이 실패하고, linter는 `continue-on-error`로 결과만 보인다. **CI의 초록 체크는 "linter까지 깨끗하다"는 뜻이 아니다.**

이전 main(`fe5c6ee`): push 12/10 성공, 예약 실행 12/15 성공. 그 시점의 로컬 결과는 171개 중 linter 61건 실패였다. PR #6이 `mitt_hardware`(79개)와 `mitt_bringup`, `mitt_localization`의 테스트를 더해 315개가 됐다. PR #8이 `mitt_localization`의 scan mask·scan matching 테스트 등을 더해 358개, 12/20의 world 테스트 두 파일이 370개로 만들었다.

## 이 숫자가 말하지 않는 것

- 테스트는 모두 hardware 없이 돈다. `mitt_hardware`의 테스트는 가상 DBW 피드백을 쓴다. 실차에서의 동작은 이 gate의 범위가 아니다.
- twin을 띄우는 테스트는 `test_twin_test_course.py` 하나이고 CI에서는 돌지 않는다. Nav2 goal 주행은 테스트가 아니라 손으로 돌려 기록했다([merge2-sim-2026-11-28](../../evidence/merge2-sim-2026-11-28/README.md), [test-course-twin-2026-12-20](../../evidence/test-course-twin-2026-12-20/README.md)).
- PR #2(`sw/software-autonomy`)의 `mrider_autonomy`, `mrider_navigation_sim`은 main에 없고 이 결과에 들어 있지 않다.

## 원자료

- [data/colcon_functional_tests.txt](data/colcon_functional_tests.txt)
- [data/colcon_test_result_all.txt](data/colcon_test_result_all.txt)
- [data/colcon_test_summary_by_package.txt](data/colcon_test_summary_by_package.txt)
