# SkylandX LiDAR ROS Noetic Driver

[**English**](README.md) | [简体中文](README.zh-CN.md)

This branch provides a ROS 1 Noetic driver for SkylandX C01 and D03 solid-state LiDARs. Both models share the same UDP packet format, so one driver works with either model without a model-selection parameter. The UDP protocol is implemented directly and does not require a vendor SDK.

The driver publishes standard `sensor_msgs/PointCloud2` and `sensor_msgs/Imu` messages. It detects the LiDAR address from incoming UDP packets; only the host interface address needs to be configured.

## Features

- One driver for both C01 and D03.
- Direct UDP communication without a vendor SDK.
- Automatic LiDAR IP detection.
- Optional multi-LiDAR topic suffixes.
- Standard point-cloud and IMU messages.
- ROS1 recording, playback, CSV, and pose tools.

## Supported models

| Model | FOV (H x V) | Range | Point rate (dual / single) | Frame rate | Size | Weight |
| ----- | ----------- | ----- | -------------------------- | ---------- | ---- | ------ |
| C01 | 360 deg x 65 deg (-20...+45 deg) | 40 m @10% / 70 m @80% | 216,000 / 108,000 pts/s | up to 30 Hz | 73 x 73.75 x 77.8 mm | 420 g |
| D03 | 360 deg x 90 deg (-42...+48 deg) | 40 m @10% / 70 m @80% | 300,000 / 150,000 pts/s | 10 Hz typical, up to 30 Hz | 80 x 80 x 89 mm | 420 g |

Both models use a 905 nm Class 1 laser, a 200 Hz IMU, a UDP interface, IP67 protection, 12-30 V DC input, and non-repetitive scanning.

The ROS output period is controlled by `lidar_publish_time_interval` and is independent of the LiDAR frame rate. The default is `0.1` seconds (about 10 Hz); set it to `0.0333` for approximately 30 Hz output.

## 1. Preparation

### 1.1 System requirements

- Ubuntu 20.04 with ROS Noetic.
- `roscpp`, `sensor_msgs`, `rospy`, and `rosbag` from ROS Noetic.
- `libboost-system-dev`.
- A wired network interface connected to the LiDAR.

The driver listens on UDP port `56301` for point-cloud packets and `56401` for IMU packets. It processes LiDAR packets from source ports `56300` and `56400` respectively.

### 1.2 Python dependencies

The helper scripts use Python 3, NumPy, and PyYAML. On Ubuntu/ROS Noetic these can be installed with:

```bash
sudo apt install python3-numpy python3-yaml
```

## 2. Build and run

### 2.1 Clone the source code

The ROS package name is `c01_driver`; the repository name is `Skylandx_ros_driver`. The source must be under a catkin workspace `src/` directory.

```bash
mkdir -p ~/Skylandx_noetic_ws/src
cd ~/Skylandx_noetic_ws/src
git clone -b noetic https://github.com/SCUT-RobotIC/Skylandx_ros_driver.git
```

### 2.2 Build

```bash
cd ~/Skylandx_noetic_ws
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

If the installed CMake rejects compatibility with versions below 3.5, use:

```bash
catkin_make -DCMAKE_POLICY_VERSION_MINIMUM=3.5
```

### 2.3 Run

Set `host_ip` in `config/param.yaml` to the address of the wired interface connected to the LiDAR, then run:

```bash
source ~/Skylandx_noetic_ws/devel/setup.bash
roslaunch c01_driver c01_driver.launch
```

The equivalent direct command is:

```bash
rosrun c01_driver c01_driver_node _host_ip:=192.168.100.150
```

### 2.4 Published topics

| Topic | Type | Typical rate | Description |
| ----- | ---- | ------------ | ----------- |
| `/Skylandx/lidar` | `sensor_msgs/PointCloud2` | 10 Hz | Point cloud |
| `/Skylandx/imu` | `sensor_msgs/Imu` | about 200 Hz | IMU data |

Point-cloud fields:

```text
float32 x          # X axis, unit: m
float32 y          # Y axis, unit: m
float32 z          # Z axis, unit: m
float32 intensity  # Reflectivity, 0.0 to 255.0
float64 timestamp  # Point timestamp, unit: s
```

The IMU message contains angular velocity in rad/s and linear acceleration in m/s2. Orientation is not provided, so `orientation_covariance[0]` is `-1`. The C01 IMU reference offset from the ranging center is x=18.90 mm, y=24.64 mm, z=-53.5 mm; use the relevant product documentation or calibration for D03.

Useful checks:

```bash
rostopic list
rostopic hz /Skylandx/lidar
rostopic hz /Skylandx/imu
rostopic echo -n 1 /Skylandx/lidar
rostopic echo -n 1 /Skylandx/imu
```

### 2.5 Package layout

```text
Skylandx_ros_driver/
├── CMakeLists.txt
├── package.xml
├── README.md
├── README.zh-CN.md
├── record_tool.sh              # Interactive ROS1 recording / playback tool
├── config/
│   └── param.yaml              # Driver parameters
├── launch/
│   └── c01_driver.launch       # ROS1 launch file; loads param.yaml
├── src/
│   ├── c01_driver.cpp/.h       # UDP communication and protocol parsing
│   └── c01_driver_node.cpp/.h  # ROS1 node and message publishing
└── tool/                       # ROS1 recording / pose helper scripts
```

## 3. Configuration

### 3.1 Network setup

The host interface and LiDAR must be in the same `192.168.100.0/24` network. Choose an unused host address, for example `192.168.100.150`:

```bash
nmcli connection show
sudo nmcli connection modify "Wired connection 2" \
  ipv4.method manual ipv4.addresses 192.168.100.150/24 \
  ipv4.never-default yes
sudo nmcli connection up "Wired connection 2"
ip -4 addr show
```

Replace the connection name and address for the actual machine. Set the same address in `config/param.yaml`. Do not use `127.0.0.1` for a physical LiDAR connection.

### 3.2 Driver parameters

All parameters are defined in `config/param.yaml`:

| Parameter | Description | Default |
| --------- | ----------- | ------- |
| `lidar_topic` | Point-cloud topic | `/Skylandx/lidar` |
| `lidar_frame` | Point-cloud frame ID | `c01_frame` |
| `imu_topic` | IMU topic | `/Skylandx/imu` |
| `imu_frame` | IMU frame ID | `imu_frame` |
| `lidar_publish_time_interval` | Point-cloud publish period in seconds | `0.1` |
| `host_ip` | Host interface address bound to UDP sockets | `192.168.100.150` |
| `is_topic_name_with_lidar_ip` | Append the LiDAR IP to topic names | `false` |

### 3.3 LiDAR IP auto-detection

The LiDAR address does not need to be configured:

1. The node binds the host address in `host_ip` to UDP ports `56301` and `56401`.
2. The LiDAR sends point-cloud and IMU packets from source ports `56300` and `56400`.
3. The node filters by source port and obtains the LiDAR IP from the packet source address.

When `is_topic_name_with_lidar_ip` is `true`, each LiDAR gets a suffix such as `/Skylandx/lidar_192_168_100_200` and `/Skylandx/imu_192_168_100_200`.

### 3.4 Multi-LiDAR mode

To connect multiple LiDARs, make sure every unit can reach the host address, set `is_topic_name_with_lidar_ip: true`, and subscribe to the topic with the matching IP suffix.

## 4. Recording, playback, and pose tools

`record_tool.sh` is an interactive ROS1 tool for recording and playback. It starts the driver automatically when the `/Skylandx/lidar` topic is not available. Run it from the package directory:

```bash
cd ~/Skylandx_noetic_ws/src/Skylandx_ros_driver
source /opt/ros/noetic/setup.bash
source ~/Skylandx_noetic_ws/devel/setup.bash
./record_tool.sh
```

The menu supports:

- IMU-only recording to CSV, including automatic pose detection in the CSV header;
- point-cloud-only or point-cloud+IMU recording to ROS1 `.bag`;
- topic selection, playback rate, looping, and prefix isolation during playback;
- automatic or manual pose tagging for a bag.

Recorded files are saved in `record/`, which is ignored by `.gitignore`. Pose metadata is saved beside a bag as `<bag>.pose.yaml` and does not modify bag contents.

The helpers can also be called directly:

```bash
python3 tool/record_imu_csv.py \
  --imu-topic /Skylandx/imu --duration-min 1 --output record/imu.csv
python3 tool/detect_pose_live.py --imu-topic /Skylandx/imu --seconds 3
python3 tool/mark_bag_pose.py \
  --bag record/lidar_imu_YYYYMMDD_HHMMSS.bag --auto
python3 tool/mark_bag_pose.py \
  --bag record/lidar_imu_YYYYMMDD_HHMMSS.bag --query
```

| Script | Description |
| ------ | ----------- |
| `record_imu_csv.py` | Record IMU data to CSV with pose detection |
| `detect_pose_live.py` | Detect the current pose from live IMU data |
| `mark_bag_pose.py` | Add, automatically detect, or query a bag pose tag |
| `pose_utils.py` | Shared NumPy pose-detection helpers |
| `bag_utils.py` | Read IMU data from ROS1 `.bag` files |

When the driver is running, the playback menu uses `rosbag play --prefix /Skylandx/bag` by default. The isolated topics are `/Skylandx/bag/Skylandx/lidar` and `/Skylandx/bag/Skylandx/imu`.

## 5. Validation

The Noetic branch has been built with catkin and tested against a physical LiDAR on a host configured as `192.168.100.150/24`. The observed output was approximately 10 Hz point cloud and 200 Hz IMU. A received point-cloud frame contained 21,600 points with the documented fields and 24-byte point stride.

The migrated tools were also tested with real data: IMU CSV recording, ROS1 bag recording, bag IMU extraction, automatic pose tagging, pose querying, and prefix-isolated bag playback. The test pose was detected as `z_up`.

## 6. FAQ

### 6.1 No point cloud is displayed in RViz

Set RViz `Fixed Frame` to `c01_frame` (or the configured `lidar_frame`) and add a `PointCloud2` display for `/Skylandx/lidar`.

### 6.2 No data is received from the LiDAR

- Confirm `host_ip` is the address of the wired interface connected to the LiDAR.
- Confirm the host and LiDAR are in the same subnet.
- Confirm UDP ports `56301` and `56401` are not blocked.
- Check `rostopic list`, then check `rostopic hz /Skylandx/lidar` and `rostopic hz /Skylandx/imu`.

### 6.3 Data from multiple LiDARs is mixed

Set `is_topic_name_with_lidar_ip: true`. Each LiDAR then publishes to topics with its own `_ip1_ip2_ip3_ip4` suffix.

### 6.4 `catkin_make` reports a CMake compatibility error

Use `catkin_make -DCMAKE_POLICY_VERSION_MINIMUM=3.5`, or update the minimum CMake version in the top-level `CMakeLists.txt`.

### 6.5 What is the shape of the LiDAR scan pattern?

The scan stripes are vertical. Algorithms that assume horizontal scan lines or a particular point-cloud distribution may need adaptation.

## 7. License

This project is released under the **MIT License**. See [LICENSE.txt](LICENSE.txt).

Copyright (C) 2025 Yingjie Huang
Copyright (C) 2026 SCUT-RobotIC

## About us

We are the RobotIC Lab at the Guangzhou International Campus of South China University of Technology (SCUT).

<p align="center">
  <img src="docs/lab_contact.png" alt="RobotIC Lab contact information" width="480">
</p>
