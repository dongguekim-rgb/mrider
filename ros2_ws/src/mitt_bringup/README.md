# mitt_bringup

Top-level launch files: `sim.launch.py` (the twin), `real.launch.py` (the
vehicle) and `sensors.launch.py` (the laptop-side sensors on their own).
This page is about the last one — bringing up the LiDAR and the front camera
on a bench, with nothing else of the vehicle present.

## Quick start

```bash
sudo scripts/setup_sensor_laptop.sh      # once per laptop; log out and in after
cd ros2_ws && colcon build --symlink-install && cd ..

scripts/sensors.sh                        # LiDAR + RViz
scripts/lidar.sh                          # LiDAR + RViz
scripts/sensors.sh camera:=true           # LiDAR + camera + RViz
scripts/sensors.sh lidar:=false camera:=true  # camera + RViz
scripts/sensors.sh rviz:=false            # LiDAR only, headless
```

Both scripts source `ros2_ws/setup_env.sh` and run
`ros2 launch mitt_bringup sensors.launch.py` with the arguments passed through.
The default RViz view shows `/scan` top-down in `laser_link`. With
`camera:=true`, RViz also shows the front image in the **Camera** panel.

## What comes out

| Topic | Type | Frame | Driver | Measured 2026-12-07 |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | `laser_link` | `sllidar_ros2` (source build) | Express mode, 11.5 Hz, 16 m |
| `/camera/image_raw` | `sensor_msgs/Image` | `camera_optical_link` | `usb_cam` (apt) | 1280×720 `rgb8`, 30 fps MJPG |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | `camera_optical_link` | `usb_cam` | empty until the camera is calibrated (`camera_info_url:=`) |

Topic and frame names are the twin's ([`docs/design/software.md` §7](../../../docs/design/software.md)),
so a bag from the bench plays into the same stack as a bag from the twin.
There is no IMU here: it is on the Teensy and arrives through the micro-ROS
agent.

`real.launch.py` includes `sensors.launch.py` (with `rviz:=false`); the
sensor nodes are defined once, there.

## Setup, in detail

`scripts/setup_sensor_laptop.sh` (run with `sudo`) does four things:

1. `apt install ros-humble-usb-cam ros-humble-rviz2 v4l-utils`
2. adds you to `dialout` and `video` — **takes effect at your next login**
3. writes `/etc/udev/rules.d/99-mrider-sensors.rules`, so the devices have
   stable names regardless of which `/dev/ttyUSB*` or `/dev/video*` they land on:

   | Symlink | Matches |
   |---|---|
   | `/dev/mitt_lidar` | Silicon Labs CP2102 on the LiDAR's USB adapter (`10c4:ea60`) |
   | `/dev/mitt_camera` | the front USB camera (`32e6:9221`), capture node only — the camera exposes a second, metadata-only `/dev/video*` that would otherwise be a coin toss |

4. clones `sllidar_ros2` into `ros2_ws/src/` at the commit pinned in
   `ros2_ws/sensors.repos`. The checkout is gitignored; the pin is the record.

Then `colcon build` in `ros2_ws` builds the driver (pedantic warnings about
zero-size arrays in the Slamtec SDK are expected).

## Why `sllidar_ros2`, not the apt `rplidar_ros`

The LiDARs in hand (order-log #16) are not the A1M8 the design pages assumed.
They report **model `0x24`, firmware 1.20, hardware rev 2** — an early A2.
Firmware below 1.24 has no scan-mode query, and `ros-humble-rplidar-ros`
2.1.4 (SDK 2.0.0) then hands its node an empty mode and a sample period of
zero, which it divides by:

```
current scan mode: , sample rate: -2147483648 Khz, max_distance: 0.0 m
terminate called after throwing an instance of 'std::bad_array_new_length'
```

Naming a mode (`scan_mode:=Standard`) fails too — the supported list is
empty. Slamtec's `sllidar_ros2` (SDK 2.1.0) has the legacy path and runs the
same unit in Express mode. The unit itself is fine: queried directly over
serial it answers device info, health and sample rate (498 µs standard /
249 µs express) and streams ~1,650 samples/s at ~11 Hz.

The baud rate stays **115200** (A1 and early A2); `serial_baudrate` is in
the launch file, not a parameter.

## If it refuses to start

`sensors.launch.py` checks before starting anything and prints each problem
with its fix, e.g.

```
[sensors] NOT STARTING THE SENSORS.
[sensors]   - package 'sllidar_ros2' is not installed - sudo scripts/setup_sensor_laptop.sh, then colcon build
[sensors]   - /dev/mitt_camera does not exist - the camera. Plugged in? `v4l2-ctl --list-devices`; udev rule: ...
[sensors]   - /dev/mitt_lidar exists but this user cannot open it - add yourself to the dialout and video groups ...
```

- **Port busy / no `/scan`:** another `sllidar_node` (a previous launch, a
  stray `ros2 run`) still holds `/dev/mitt_lidar`. `pkill -x sllidar_node`.
- **Camera dies with exit code -6:** seen once (2026-12-07) when `usb_cam`
  started alongside the LiDAR and RViz, not when started alone. Both driver
  nodes `respawn` after 2 s, so the image comes back; the first death is
  still in the terminal — keep those lines if it happens again.
- **No image in RViz:** the image is a dock panel named **Camera**; if it is
  closed, `Panels` menu → `Camera`. The display subscribes best-effort, which
  matches `usb_cam`.
- **Which camera formats exist:** `v4l2-ctl -d /dev/mitt_camera --list-formats-ext`.
  This one does 30 fps only in MJPG (10 fps at 720p in YUYV), which is why
  `pixel_format` is `mjpeg2rgb`.

## Files

| Path | Role |
|---|---|
| `launch/sensors.launch.py` | the sensor nodes + RViz, with preflight |
| `rviz/lidar.rviz`, `rviz/sensors.rviz` | scan view and optional scan + image view |
| `../../sensors.repos` | pinned source-built drivers |
| `../../../scripts/setup_sensor_laptop.sh` | one-time laptop setup |
| `../../../scripts/sensors.sh`, `lidar.sh` | run it |
