# Autonomous Navigation

Bare-bones 2D LiDAR-inertial SLAM pipeline split between a Raspberry Pi sensor node and a macOS SLAM/visualisation engine.

## Current status

The five core code phases are implemented:

1. Target split into `common/`, `pi_node/`, and `mac_slam/`
2. Raspberry Pi MPU-6050 I2C reader with gyro-Z bias calibration
3. CSV replay, IMU-assisted 2D SVD point-to-point ICP, and SLAM visualisation
4. Live UDP sensor streaming from Pi to Mac
5. 2D log-odds occupancy grid mapping

Build configuration/CMake and final Raspberry Pi deployment were intentionally deferred until the code was complete. The legacy `Makefile` still references the old `src/` files and should be replaced in the final build/port phase.

## Layout

```text
common/
  types.hpp          shared scan, IMU, constants, coordinate helpers
  csv_log.hpp        combined LiDAR + IMU CSV writer
  udp_packet.hpp     packed UDP packet definition

pi_node/
  main.cpp           LiDAR + IMU capture, CSV logging, UDP streaming
  mpu6050.hpp/.cpp   minimal Linux I2C MPU-6050 reader
  udp_sender.hpp/.cpp POSIX UDP sender

mac_slam/
  main.cpp           live UDP SLAM loop and OpenCV UI
  udp_receiver.hpp/.cpp threaded POSIX UDP receiver
  icp2d.hpp/.cpp     2D pose transforms and Eigen JacobiSVD ICP
  slam_engine.hpp/.cpp pose graph state, submap, trajectory, scan processing
  occupancy_grid.hpp/.cpp log-odds grid with Bresenham ray tracing
  csv_replay.hpp/.cpp offline CSV parser; code retained but not active in main UI
```

## Data flow

```text
RPLIDAR A1 USB  \
                 -> Pi node -> combined CSV on disk
MPU-6050 I2C   /              \
                               -> UDP packets -> Mac SLAM engine -> OpenCV map/trajectory
```

The Pi owns the sensors. The Mac consumes scan/IMU data through UDP; it does not need the RPLIDAR SDK for the current `mac_slam` UI.

## Pi node

Hardware defaults:

- RPLIDAR A1, baudrate `115200`
- MPU-6050 on `/dev/i2c-1`, I2C address `0x68`
- accel ±2g, gyro ±250 dps, 200 Hz sampling, DLPF 3
- 1 second stationary gyro-Z bias calibration at startup

Sensor processing:

- LiDAR range: `0.15 m` to `6.0 m`
- Sector filter: exclude `135°–225°`
- LiDAR and IMU share one `timestamp_ms` clock starting at process start
- CSV is always written to `./data/log.csv`
- UDP is streamed to the hardcoded target IP in `pi_node/main.cpp`, currently `192.168.1.100:5005`

Before running on the Pi:

1. Install the Slamtec RPLIDAR SDK.
2. Enable I2C on Raspberry Pi OS.
3. Replace `192.168.1.100` in `pi_node/main.cpp` with the Mac IP from `ifconfig`.
4. Run the Pi node from a writable directory so `./data/log.csv` can be created.

## Mac SLAM engine

Current UI is live UDP only. It listens on:

```text
0.0.0.0:5005
```

Pipeline:

- reconstruct scans from UDP LiDAR packets grouped by `scan_id`
- integrate gyro Z rate into a yaw prior
- align scans with Eigen `JacobiSVD` 2D point-to-point ICP
- support scan-to-scan and scan-to-local-submap modes
- fuse aligned scans into a 20m x 20m log-odds occupancy grid
- render grid, current scan, trajectory, and robot pose in OpenCV

SLAM defaults:

- voxel size: `0.05 m`
- submap window: `20` scans
- ICP iterations: `30`
- max correspondence distance: `0.5 m`
- occupancy grid: `20m x 20m`, `0.05 m` resolution
- log-odds: init `0`, occupied `+0.85`, free `-0.4`, clamp `[-4, +4]`

Controls:

```text
Space  pause/resume
R      reset SLAM state and grid
M      toggle scan-to-scan / scan-to-submap
Q/Esc  quit
```

## CSV format

`data/log.csv` uses one interleaved file for both sensors:

```text
timestamp_ms,sensor,scan_id,angle_rad,dist_m,quality,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_c
```

`scan_id,timestamp_ms,angle_rad,dist_m,quality` are used for LiDAR rows. IMU rows use `timestamp_ms` and the accel/gyro/temperature fields. Unused fields are left empty.

Coordinates follow:

```text
x = cos(angle_rad) * dist_m
y = sin(angle_rad) * dist_m
```

Yaw is positive counter-clockwise. The first scan anchors the world frame.

## UDP format

`common/udp_packet.hpp` defines a packed 60-byte packet. One packet is sent per IMU sample or filtered LiDAR point.

Packet types:

- `UDP_SENSOR_LIDAR = 1`
- `UDP_SENSOR_IMU = 2`

Endianness is native; both Raspberry Pi and Apple Silicon are little-endian.

## Manual build commands

Build config is deferred, so use direct compiler commands for now.

macOS:

```bash
mkdir -p build
clang++ -std=c++17 -O2 -Wall \
  mac_slam/main.cpp \
  mac_slam/udp_receiver.cpp \
  mac_slam/icp2d.cpp \
  mac_slam/slam_engine.cpp \
  mac_slam/occupancy_grid.cpp \
  -I. $(pkg-config --cflags --libs opencv5 eigen3) \
  -o build/mac_slam
```

Raspberry Pi:

```bash
mkdir -p build
SDK_DIR="$HOME/rplidar_sdk"
g++ -std=c++17 -O2 -Wall -pthread \
  -I"$SDK_DIR/sdk/include" \
  -I"$SDK_DIR/sdk/src" \
  pi_node/main.cpp \
  pi_node/mpu6050.cpp \
  pi_node/udp_sender.cpp \
  "$PATH_TO_RPLIDAR_SDK_STATIC_LIBRARY" \
  -o build/pi_node
```

Replace `$PATH_TO_RPLIDAR_SDK_STATIC_LIBRARY` with the SDK archive built for the Pi.

## Known limitations

- No CMake build yet; `Makefile` is stale.
- Pi hardware/runtime validation has not been completed.
- UDP IP is hardcoded and must be edited before Pi deployment.
- CSV replay code exists but is not currently wired into `mac_slam/main.cpp`.
- SLAM parameters are bare-bones defaults and may need tuning on real data.
