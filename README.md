# SkylandX LiDAR ROS 2 Driver

[**English**](README.md) | [简体中文](README.zh-CN.md)

SkylandX C01 / D03 ROS 2 Driver is a lightweight ROS 2 driver package for the SkylandX C01 and D03 solid-state LiDARs. Both models share the same UDP protocol and packet format, so a single driver binary works with either model without a model-selection parameter. The UDP protocol is implemented directly, so no vendor SDK is required, and point clouds / IMU data are published as standard ROS 2 messages.

  **Features :**

  * One driver for both C01 and D03. No model-specific build or parameter is required.
  * No vendor SDK. UDP communication is implemented directly.
  * Automatic LiDAR IP detection. Only the host IP needs to be configured.
  * Multi-LiDAR support. An optional LiDAR IP suffix distinguishes topic names.
  * Standard `sensor_msgs/PointCloud2` output at 10 Hz and `sensor_msgs/Imu` output at about 200 Hz.
  * Interactive recording and playback tool (`record_tool.sh`) for IMU CSV and rosbag files.

## Supported models

| Model | FOV (H × V) | Range | Point rate (dual / single) | Frame rate | Size | Weight |
| ----- | ----------- | ----- | -------------------------- | ---------- | ---- | ------ |
| C01 | 360° × 65° (−20°…+45°) | 40 m @10% / 70 m @80% | 216,000 / 108,000 pts/s | up to 30 Hz | 73 × 73.75 × 77.8 mm | 420 g |
| D03 | 360° × 90° (−42°…+48°) | 40 m @10% / 70 m @80% | 300,000 / 150,000 pts/s | 10 Hz typical, up to 30 Hz | 80 × 80 × 89 mm | 420 g |

Both models use a 905 nm Class 1 laser, a 200 Hz IMU (3-axis accelerometer + 3-axis gyroscope), a UDP interface, IP67 protection, 100 klux ambient-light immunity, 12–30 V DC input and 15 W maximum power. Both use non-repetitive scanning.

  **Note :**

  The driver output rate is controlled by `lidar_publish_time_interval` (default `0.1` s, i.e. 10 Hz) and is independent of the LiDAR frame rate. Set it to `0.0333` for approximately 30 Hz output.

## 1. Preparation

### 1.1 OS requirements

  * Ubuntu 22.04 for ROS 2 Humble;
  * Ubuntu 24.04 for ROS 2 Jazzy;

  **Tips:**

  Colcon is the build tool used in ROS 2.

  How to install colcon: [Colcon installation instructions](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html)

### 1.2 Install ROS 2

For ROS 2 Humble installation, please refer to:
[ROS 2 Humble installation instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)

For ROS 2 Jazzy installation, please refer to:
[ROS 2 Jazzy installation instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debians.html)

Desktop-Full installation is recommended.

### 1.3 Install dependencies

  * Asio:

```shell
sudo apt install libasio-dev
```

  * Python packages for the recording tool (`rclpy` comes with ROS 2):

```shell
pip3 install numpy pyyaml
```

## 2. Build & Run

### 2.1 Clone the source code

```shell
git clone https://github.com/SCUT-RobotIC/Skylandx_ros_driver.git ~/ws/src/Skylandx_ros_driver
```

  **Note :**

  The ROS package name is still `c01_driver`; the repository is `Skylandx_ros_driver`. Be sure to clone the source code into a '[work_space]/src/' folder (as shown above), otherwise colcon will not find the package.

### 2.2 Build

```shell
cd ~/ws
source /opt/ros/humble/setup.bash
colcon build --packages-select c01_driver --symlink-install
```

  **Note :**

  For ROS 2 Jazzy, replace `humble` with `jazzy` in the commands above.

### 2.3 Run

Set `host_ip` in `config/param.yaml` to the IP address of the network interface connected to the LiDAR (see 3.1), then:

```shell
source ~/ws/install/setup.bash
ros2 launch c01_driver c01_driver.launch.py
```

Or run the node directly with a parameter file:

```shell
ros2 run c01_driver c01_driver_node --ros-args \
  --params-file ~/ws/src/Skylandx_ros_driver/config/param.yaml
```

### 2.4 Published topics

| Topic              | Type                          | Rate     | Description                                        |
| ------------------ | ----------------------------- | -------- | -------------------------------------------------- |
| `/Skylandx/lidar`  | `sensor_msgs/PointCloud2`     | 10 Hz    | Point cloud; fields x/y/z/intensity/timestamp      |
| `/Skylandx/imu`    | `sensor_msgs/Imu`             | ~200 Hz  | Raw IMU data                                       |

The point cloud fields are as follows:

```c
float32 x          # X axis, unit: m
float32 y          # Y axis, unit: m
float32 z          # Z axis, unit: m
float32 intensity  # Reflectivity, 0.0 ~ 255.0
float64 timestamp  # Timestamp of the point, unit: s
```

  **Note :**

  The IMU message contains angular velocity (rad/s) and linear acceleration (m/s²) only. Orientation is not provided, and `orientation_covariance[0]` is set to -1.

  **Note :**

  The IMU module is not mounted at the LiDAR ranging center. The offset is model-specific:

  * C01: **x: 18.90 mm, y: 24.64 mm, z: -53.5 mm** (reference value).
  * D03: refer to the D03 manual or factory calibration.

  Compensate this offset in your system when strict IMU-LiDAR alignment is required.

### 2.5 Package layout

```text
Skylandx_ros_driver/
├── CMakeLists.txt
├── package.xml
├── README.md                   # English README (default)
├── README.zh-CN.md             # Chinese README
├── record_tool.sh              # Interactive recording / playback tool
├── config/
│   └── param.yaml              # Driver parameters
├── launch/
│   └── c01_driver.launch.py    # Launch file (loads param.yaml)
├── src/
│   ├── c01_driver.cpp/.h       # UDP communication and protocol parsing
│   └── c01_driver_node.cpp/.h  # ROS 2 node and data publishing
└── tool/                       # Python helpers for recording / playback
```

## 3. Configuration

### 3.1 Driver parameters

All parameters are defined in `config/param.yaml`:

| Parameter                     | Description                                                         | Default              |
| ----------------------------- | ------------------------------------------------------------------- | -------------------- |
| `lidar_topic`                 | Topic name of the point cloud                                       | `/Skylandx/lidar`    |
| `lidar_frame`                 | Frame ID of the point cloud                                         | `c01_frame`          |
| `imu_topic`                   | Topic name of the IMU data                                          | `/Skylandx/imu`      |
| `imu_frame`                   | Frame ID of the IMU data                                            | `imu_frame`          |
| `lidar_publish_time_interval` | Publishing period of the point cloud, unit: s                       | `0.1`                |
| `host_ip`                     | **IP address of the host network interface connected to the LiDAR** | `192.168.100.150`    |
| `is_topic_name_with_lidar_ip` | Append the LiDAR IP suffix to topic names (multi-LiDAR mode)        | `false`              |

### 3.2 LiDAR IP auto-detection

The driver identifies the LiDAR IP from the source address of the received packets, so the LiDAR IP never has to be configured:

1. At startup, the driver binds two UDP sockets to `host_ip` (the host's own IP):

   * point cloud port: **56301**
   * IMU port: **56401**

2. Once powered on, the LiDAR sends UDP packets from its own IP with fixed source ports:

   * point cloud data: source port **56300**
   * IMU data: source port **56400**

3. The driver receives packets with `async_receive_from` and obtains the `sender_endpoint` (source IP + source port) of each packet. Only packets whose source port is 56300 or 56400 are processed, so unrelated traffic is filtered out.

4. The source IP of the packet, `sender_endpoint.address()`, is passed to the callback as the LiDAR IP. In other words, **the driver does not need to know the LiDAR IP in advance; the first received packet is enough to identify it**.

5. Multi-LiDAR support: the node keeps an `unordered_map` keyed by LiDAR IP, and each LiDAR has its own publishers. When `is_topic_name_with_lidar_ip` is `true`, topic names get an `_ip1_ip2_ip3_ip4` suffix (for example `/Skylandx/lidar_192_168_100_100`) so that data from different LiDARs can be distinguished.

### 3.3 Multi-LiDAR mode

To connect more than one LiDAR to the same host:

1. Make sure every LiDAR can reach `host_ip`, and that the host has a route to each LiDAR.
2. Set `is_topic_name_with_lidar_ip: true` in `config/param.yaml`.
3. Read each LiDAR's data from the topic with the matching IP suffix.

## 4. Data Recording & Playback

`record_tool.sh` is an interactive tool that covers recording and playback. It starts the driver automatically when needed.

```shell
cd ~/ws/src/Skylandx_ros_driver
./record_tool.sh
```

### 4.1 Main menu

```text
 1) Data recording (IMU CSV / point cloud rosbag)
 2) One-click rosbag playback (offline validation)
 3) Start LiDAR driver (background)
 0) Exit
```

  **Note :**

  The interactive menu is printed in Chinese; the block above is its English translation.

All recorded data is saved in the `record/` directory, which is ignored by `.gitignore`.

### 4.2 Recording

The recording menu detects the driver automatically and starts it if it is not running (the log is written to `/tmp/c01_driver_auto.log`). Supported modes:

  * **IMU only** → CSV file, with automatic pose detection written to the file header;
  * **Point cloud only** → rosbag;
  * **Point cloud + IMU** → rosbag;
  * **Pose tag** → optionally mark the device pose (upright / side / upside down) while recording a rosbag. The tag is written to `pose_info.yaml` inside the bag directory, and can also be added afterwards.

### 4.3 rosbag playback

Replay any rosbag in `record/` for offline validation:

  * topic selection: all topics / IMU only / point cloud only;
  * playback rate (0.5×, 2.0×, ...) and loop playback;
  * when the driver is running, topics are remapped to `/Skylandx/bag/*` by default so that playback and live data do not interfere with each other.

### 4.4 Helper scripts

| Script                                      | Description                                                         |
| ------------------------------------------- | ------------------------------------------------------------------- |
| `record_imu_csv.py`                         | Record IMU data to CSV with automatic pose detection                |
| `detect_pose_live.py` / `mark_bag_pose.py`  | Detect the current pose live / add or query a pose tag for a rosbag |
| `pose_utils.py`                             | Shared pose detection helpers                                       |
| `bag_utils.py`                              | rosbag2 reader (sqlite3 + CDR, no extra dependencies)               |

## 5. FAQ

### 5.1 No point cloud is displayed in RViz

Check the "Fixed Frame" field in the RViz "Global Options" panel. Set it to `c01_frame` (or the value of `lidar_frame`), and make sure a `PointCloud2` display is subscribed to `/Skylandx/lidar`.

### 5.2 No data is received from the LiDAR

  * Make sure `host_ip` is the IP address of the network interface connected to the LiDAR, not `127.0.0.1`.
  * Make sure the host and the LiDAR are in the same subnet.
  * Check that UDP ports 56301 (point cloud) and 56401 (IMU) are not blocked by a firewall.

### 5.3 Data from multiple LiDARs is mixed on the same topics

Set `is_topic_name_with_lidar_ip: true` in `config/param.yaml`. Each LiDAR then publishes to its own topics with an `_ip1_ip2_ip3_ip4` suffix, for example `/Skylandx/lidar_192_168_100_100`.

### 5.4 `record_tool.sh` reports that no ROS 2 environment is found

Source a ROS 2 environment before running the script, or make sure ROS 2 is installed in `/opt/ros/humble`, `/opt/ros/jazzy` or `/opt/ros/rolling`.

### 5.5 What is the shape of the LiDAR scan pattern?

The scan stripes are vertical. Some SLAM algorithms assume horizontal scan lines or a specific point-cloud distribution, so they may need targeted adaptation for this vertical pattern.

## 6. License

This project is released under the **MIT License**.

Copyright (C) 2025 Yingjie Huang
Copyright (C) 2026 SCUT-RobotIC

The full license text is available in [LICENSE.txt](LICENSE.txt).

## About us

We are the RobotIC Lab at the Guangzhou International Campus of South China University of Technology (SCUT). Technical freedom and innovation are what keep us resilient and moving forward.

If this toolkit has saved you time or contributed to your research, we would be delighted if you would follow and support our ROBOCON robotics lab — a community sustained by passion and conviction.

<p align="center">
  <img src="docs/lab_contact.png" alt="RobotIC Lab contact information" width="480">
</p>
