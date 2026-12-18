# Autonomous Navigation

Bare-bones 2D LiDAR-inertial SLAM with a Raspberry Pi sensor node and a macOS SLAM visualiser.

The Pi reads an RPLIDAR A1 and MPU-6050, writes synchronized data to CSV, and streams the same sensor data over UDP. The Mac receives the UDP stream, runs IMU-assisted 2D ICP, builds an occupancy grid, and displays the map and trajectory with OpenCV.

## Project structure

```text
common/     shared types, CSV writer, UDP packet format
pi_node/    Raspberry Pi LiDAR, IMU, CSV logging, UDP sender
mac_slam/   UDP receiver, SVD ICP, SLAM state, occupancy grid, OpenCV UI
data/       generated CSV logs
```

## Requirements

macOS:

- C++17
- OpenCV
- Eigen3

Raspberry Pi OS Lite:

- C++17
- Slamtec RPLIDAR SDK
- MPU-6050 on `/dev/i2c-1`
- I2C enabled

## Build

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
SDK_LIB="$PATH_TO_RPLIDAR_SDK_STATIC_LIBRARY"

g++ -std=c++17 -O2 -Wall -pthread \
  -I"$SDK_DIR/sdk/include" \
  -I"$SDK_DIR/sdk/src" \
  pi_node/main.cpp \
  pi_node/mpu6050.cpp \
  pi_node/udp_sender.cpp \
  "$SDK_LIB" \
  -o build/pi_node
```

## Run

On the Mac:

```bash
./build/mac_slam
```

The Mac listens on UDP port `5005`.

On the Pi:

1. Set the Mac IP address in `pi_node/main.cpp`.
2. Run the Pi node:

```bash
./build/pi_node
```

The Pi writes synchronized LiDAR and IMU data to `data/log.csv`.

## Controls

```text
Space   pause/resume
R       reset map and pose
M       toggle scan-to-scan / scan-to-submap ICP
Q/Esc   quit
```
