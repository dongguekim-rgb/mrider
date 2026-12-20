# vehicle 1 printed parts

Chassis & Measurement · 윤지상. 3D 프린터로 만든 vehicle 1의 센서 장착 부품이다. 치수의 근거는 [Chassis 실측 기록](../../docs/build/records/vehicle1/chassis-measurements.md)에 있다.

upstream의 `cad/drive_encoder_carrier.scad`와 `cad/steering_magnet_cap.scad`는 고치지 않았다. 두 부품은 `build.sh`가 `-D`로 우리 값만 넘겨 만든다.

```bash
cad/vehicle1/build.sh     # SCAD 부품의 STL을 이 폴더에 만든다. OpenSCAD 2021.01에서 확인
```

저장소는 `*.stl`을 빌드 결과로 보고 무시한다(`.gitignore`). 그래서 SCAD 부품의 STL은 `build.sh`로 만들고, 원본이 없는 Onshape 부품 STL 3개만 커밋했다.

## 부품

| 파일 | 부품 | 장착 | 출처 | 우리 값 |
|---|---|---|---|---|
| `encoder_ring.stl` | 구동 엔코더 자석 링 (Ø5 × 2 자석 18개) | **장착** | upstream SCAD + `-D` | 링 두께 6.0 → **6.5 mm**, 자석 구멍 Ø4.9 → **Ø5.1 mm** |
| `hall_bracket.scad` / `.stl` | 홀센서 DRV5013 × 2 브래킷 (6.80 mm 간격) | **장착** | 직접 설계 (SCAD) | 노즈 Ø75 × 2.8에 끼우는 C자 고리, 센서 면 ~ 링 2.0 mm |
| `steering_cap.stl` | 킹핀 자석 캡 (AS5600용) | **장착** | upstream SCAD + `-D` | 육각 구멍 13.6 → **13.0 mm** |
| `holder1.stl`, `holder2.stl` | 조향각 센서(AS5600) 마운트 | **장착** | 직접 설계 (Onshape) | 17 × 25 × 70 mm, 38 × 50 × 8 mm |
| `cam-lidar-mount.stl` | 카메라 · LiDAR 마운트 | **장착** | 직접 설계 (Onshape) | 120 × 80 × 38 mm |
| `lidar_cap.scad` / `.stl` | LiDAR 캡 (2020 기둥 끝) | 설계안 | 직접 설계 (SCAD) | M3 × 4, 지름 59 mm 원. M5 볼트 + 사각너트로 기둥 고정 |
| `camera_mount.scad` / `.stl` | 카메라 마운트 (2020 붐 끝) | 설계안 | 직접 설계 (SCAD) | 12° 아래로 기울임, 1/4"-20 볼트, M5 + 사각너트 |

- **장착**은 지금 차에 달린 부품이다. **설계안**은 마스트 배치를 쓰던 때의 설계로, 지금은 `cam-lidar-mount`가 대신한다.
- Onshape 부품 3개는 원본 파일 없이 STL만 둔다.

## 출력

PETG, 레이어 0.2 mm, 외벽 4겹, 채움 40%, 서포트 없음. 엔코더 링은 눕혀서(축이 수직), 킹핀 캡은 자석 면을 바닥에 놓는다.

우리 프린터는 구멍을 설계보다 약 0.3 mm 작게 뽑는다. 다른 프린터로 뽑으면 엔코더 링 자석 구멍과 킹핀 캡 육각 구멍을 먼저 끼워 보고 맞춘다.
