# Gate: `/mitt/dbw/status` 주기와 USB 끊김

**vehicle 1 · Electrical & Firmware · 담당 구자현 · 30분 측정은 김동규(2026-12-20)**

| | |
|---|---|
| Target | `/mitt/dbw/status` **≥ 50 Hz**(매 분), **30분 이상 USB session 끊김 0회** |
| 근거 문서 | 최종 시연 공지 §6, `docs/build/04-firmware.md` §4.3 |
| Measured | `/mitt/dbw/status` **100 Hz**. USB session 끊김 **30분 넘게 0회** |
| Trials | 주기: 3회(구자현), `dbw_link_monitor` 3분 1회(구자현, 12/21). 끊김: 5분씩 3회(구자현), 30분 이상 1회(김동규, 12/20) |
| 판정 | **통과**(주기, 끊김 모두). 단, 아래 "결과"의 한계를 함께 읽을 것 |

## 절차

`mitt_bench`의 link monitor를 쓴다(바퀴를 띄운 상태, 듣기만 하므로 어느 모드에서도 실행 가능).

```bash
export MITT_VEHICLE=1
source ros2_ws/setup_env.sh
ros2 run mitt_bench dbw_link_monitor --ros-args -p duration_s:=1800.0 \
  -p out_dir:=docs/build/records/vehicle1
```

## 조건

- Firmware: `ca982bc`, `vehicle1_drive` build(12/19 flash).
- 30분 측정: 2026-12-20, 노트북과 Teensy를 USB로 연결해 30분 넘게 켜 둠.
- 노트북 기종, USB 케이블, 배터리 상태는 적어 두지 않았다.

## 결과

| 측정 | 누가, 언제 | 결과 |
|---|---|---|
| status 주기 | 구자현, 3회 (`ros2 topic hz /mitt/dbw/status`) | 100 Hz |
| USB 끊김, 5분 | 구자현, 3회 | 0회 |
| USB 끊김, 30분 이상 | 김동규, 2026-12-20, 1회 | 0회 |
| `dbw_link_monitor`, 191.7 s | 구자현, 2026-12-21 11:22, 1회 | status 19,169개, 분마다 최저 **100.0 Hz**, 250 ms 넘는 gap **0**, 가장 긴 gap 0.0 s. firmware loop 최저 250 Hz(기준 200 Hz), 주기 최대 4.0 ms, overrun 0 |

**한계.** 파일로 남은 것은 3분 측정뿐이다. 30분 측정은 위 절차의 `dbw_link_monitor`가 쓴 YAML이 아니라 사람이 지켜본 결과다. 정확한 지속 시간(분), 분마다의 최저 주기, 가장 긴 gap은 기록에 없다.

## 참고: 저장소에 있는 관련 기록

- `ros2_ws/setup_env.sh`의 주석(2026-12-09, vehicle 1): `ROS_LOCALHOST_ONLY=0`으로 바꾼 뒤 `/mitt/dbw/status`가 100 Hz로 들어왔다는 관측. **30분 측정이 아니므로 이 gate의 결과가 아니다.**
- `firmware/mitt_dbw/README.md`: status는 설계상 100 Hz로 publish된다.

## 원자료

- 2026-12-21 `dbw_link_monitor`: [bench_link_v1_20261221_112510.yaml](bench_link_v1_20261221_112510.yaml). 30분으로 시작했지만 담당 결정으로 3분에 Ctrl-C로 멈췄다(`aborted: interrupted`). 조건: `tools/failsafe_setup.sh`(micro-ROS agent와 `steer_cam.py`만), 차는 세워 둠, 노트북 LENOVO 21ED004EKD, firmware `ca982bc`. 파일의 `imu_hz_min`은 0 Hz로 `pass: false`다. 이 실행에는 IMU topic이 없었고, 이 gate의 기준이 아니다.
- 그 밖의 결과는 측정한 사람의 보고이고, 파일은 없다.
