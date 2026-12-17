# RoboLidar V65 / V90 ROS 1 / ROS 2 Driver

[**English**](README.md) | [简体中文](README.zh-CN.md)

This lightweight driver for the RoboLidar V65 and RoboLidar V90 solid-state LiDARs **supports both ROS 1 (Noetic) and ROS 2 (Foxy / Humble / Jazzy)**. Both models share the same UDP protocol and packet format, so a single driver binary works with either model without a model-selection parameter. The UDP protocol is implemented directly, so no vendor SDK is required, and point clouds / IMU data are published as standard ROS messages.

  **Features :**

  * One driver for both RoboLidar V65 and V90. No model-specific build or parameter is required.
  * No vendor SDK. UDP communication is implemented directly.
  * Automatic LiDAR IP detection. Only the host IP needs to be configured.
  * Multi-LiDAR support. An optional LiDAR IP suffix distinguishes topic names.
  * Standard `sensor_msgs/PointCloud2` output at 10 Hz and `sensor_msgs/Imu` output at about 200 Hz.
  * Interactive recording and playback tool (`record_tool.sh`) for IMU CSV and rosbag files.

## Compatible LiDAR models

> The model only affects hardware specs, dimensions and the IMU offset. It never affects topic, node or service naming — the public interface always uses `skylandx`.

| Model | FOV (H × V) | Range | Point rate (dual / single) | Frame rate | Size | Weight |
| ----- | ----------- | ----- | -------------------------- | ---------- | ---- | ------ |
| RoboLidar V65 | 360° × 65° (−20°…+45°) | 40 m @10% / 70 m @80% | 216,000 / 108,000 pts/s | up to 30 Hz | 73 × 73.75 × 77.8 mm | 420 g |
| RoboLidar V90 | 360° × 90° (−42°…+48°) | 40 m @10% / 70 m @80% | 300,000 / 150,000 pts/s | 10 Hz typical, up to 30 Hz | 80 × 80 × 89 mm | 420 g |

Both models use a 905 nm Class 1 laser, a 200 Hz IMU (3-axis accelerometer + 3-axis gyroscope), a UDP interface, IP67 protection, 100 klux ambient-light immunity, 12–30 V DC input and 15 W maximum power. Both use non-repetitive scanning.

  **Note :**

  The driver output rate is controlled by `lidar_publish_time_interval` (default `0.1` s, i.e. 10 Hz) and is independent of the LiDAR frame rate. Set it to `0.0333` for approximately 30 Hz output.

## 1. Preparation

### 1.1 Supported ROS versions

| ROS version | Distribution | Official OS | Package location | Build tool |
| ----------- | ------------ | ----------- | ---------------- | ---------- |
| ROS 1 | Noetic | Ubuntu 20.04 | `ros1/` | `catkin_make` |
| ROS 2 | Foxy | Ubuntu 20.04 | repository root | `colcon` |
| ROS 2 | Humble | Ubuntu 22.04 | repository root | `colcon` |
| ROS 2 | Jazzy | Ubuntu 24.04 | repository root | `colcon` |

> ROS 1 Noetic and ROS 2 Foxy both target Ubuntu 20.04 and can be installed side by side on one machine.
> Source them in separate terminals (`/opt/ros/noetic/setup.bash` vs `/opt/ros/foxy/setup.bash`) and
> never source both from the same `~/.bashrc`.

### 1.2 Install ROS

ROS 1 Noetic (Ubuntu 20.04):
[ROS Noetic installation instructions](http://wiki.ros.org/noetic/Installation/Ubuntu)

ROS 2 Foxy (Ubuntu 20.04):
[ROS 2 Foxy installation instructions](https://docs.ros.org/en/foxy/Installation/Ubuntu-Install-Debians.html)

ROS 2 Humble (Ubuntu 22.04):
[ROS 2 Humble installation instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)

ROS 2 Jazzy (Ubuntu 24.04):
[ROS 2 Jazzy installation instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debians.html)

Desktop-Full (ROS 1) / Desktop (ROS 2) installation is recommended.

### 1.3 Install dependencies

  * Asio (required by both ROS 1 and ROS 2):

```shell
sudo apt install libasio-dev
```

  * colcon, the ROS 2 build tool:

```shell
sudo apt install python3-colcon-common-extensions
```

  * Python packages for the recording tool (`rclpy` comes with ROS 2; ROS 2 only):

```shell
pip3 install numpy pyyaml
```

### 1.4 LiDAR connection and host network setup

Out of the box (and in most deployments) the LiDAR sends its data to a fixed address, `192.168.100.150`:

| Data      | Source                    | Destination               |
| --------- | ------------------------- | ------------------------- |
| Point cloud | `192.168.100.200:56300` | `192.168.100.150:56301`   |
| IMU       | `192.168.100.200:56400`   | `192.168.100.150:56401`   |

So the NIC connected to the LiDAR must own `192.168.100.150/24`. In addition, some firmware hard-codes the **destination MAC** (for example `11:22:33:44:55:66`). When that does not match the NIC's own MAC, frames are dropped at layer 2: the link is up but `rx_packets` stays at 0 and the driver receives nothing.

A helper script is provided (run as root):

```shell
sudo bash tool/setup_lidar_net.sh <interface> 192.168.100.150
# without an interface argument it picks an up interface that carries no default route
```

It assigns the static IP, tries to set the NIC MAC to the expected value (falling back to promiscuous mode when the driver refuses), and finally performs a 3-second receive self-check.

Verify the link yourself with:

```shell
sudo tcpdump -i <interface> -nn udp port 56300
# Captured packets confirm arrival at the NIC; check that firewall rules allow UDP receive ports 56301 (pointcloud) and 56401 (IMU), then check the driver topics.
```

These are runtime settings and do not survive a reboot. For a permanent setup use NetworkManager / systemd-networkd for the static IP and add `ip link set <interface> promisc on` to a boot script.

### 1.5 Change the LiDAR IP

The standalone `tool/set_skylandx_lidar_ip/` utility changes a LiDAR's IP address, subnet mask and gateway, then saves the configuration to the device. Connect the host and target LiDAR to the same network, and set the host interface address in `config/param.yaml` (`host_ip`) before running the tool.

Edit `tool/set_skylandx_lidar_ip/config.yaml`:

```yaml
target_lidar_ip: 192.168.100.200 # Current address; leave blank to discover a LiDAR
new_lidar_ip: 192.168.100.201
netmask: 255.255.255.0
gateway: 192.168.100.1
```

Then run:

```shell
bash tool/set_skylandx_lidar_ip/run.sh
```

The script builds the utility with CMake and runs it. To use a different host interface address for this operation, set `HOST_IP`:

```shell
HOST_IP=192.168.100.150 bash tool/set_skylandx_lidar_ip/run.sh
```

When `target_lidar_ip` is blank, the tool discovers a LiDAR and writes its current address back to `config.yaml`; specify the current address when multiple LiDARs are on the network. The tool reports success after the device acknowledges and saves the change. Reboot the LiDAR for the new network settings to take effect, then update the host network and driver `host_ip` as needed.

### Choosing a control tool

Both tools provide the same 29 general query keys and four general writable fields, plus dedicated commands for single and dual line operation.

| Item | C++ tool | Python tool |
|---|---|---|
| Directory | `tool/skylandx_control_cpp` | `tool/skylandx_control_python` |
| Dependencies | C++17, CMake, yaml-cpp | Python 3.8+ standard library |
| Configuration | Named YAML commands and parameters | JSON connection settings and CLI arguments |
| General parameter writes | Invoke configuration, Save and query separately | Automatic query, configure, Save and readback comparison |
| Result checks | ACK and query-field validation | ACK, value readback and device identity validation |
| Receiver values | Supply IP and port; final two bytes are 0 | Change IP or port individually; preserve other bytes |

### 1.6 C++ control tool

The [SkylandX C++ tool](tool/skylandx_control_cpp/README.md) provides 29 parameter queries, state/pointcloud/IMU receiver configuration, IMU enable and Save. Each configuration request writes one key; follow it with Save and readback. YAML side comments describe the values.

```sh
bash tool/skylandx_control_cpp/run.sh --list
bash tool/skylandx_control_cpp/run.sh --list-parameters
bash tool/skylandx_control_cpp/run.sh --command query_network
```

### 1.7 Python parameter configuration tool

The [SkylandX Python tool](tool/skylandx_control_python/README.md) uses Python 3.8+ standard libraries and provides the same 29 query keys and four writable fields. Writes automatically query, configure, Save and compare readback.

```sh
bash tool/skylandx_control_python/run.sh list
bash tool/skylandx_control_python/run.sh query
bash tool/skylandx_control_python/run.sh --dry-run set-imu off
```

The two light channels determine single or dual line operation. C++ provides `query_line_mode`, `set_single_line_0`, `set_single_line_1` and `set_dual_line`. Python provides `query-line-mode` and `set-line-mode`. Both tools read back the configuration after saving and applying it.

Set the host interface and device IP in the corresponding config.yaml or config.json. Receiver addresses describe data destinations; device IP is read only. See tool READMEs for arguments, sequencing and return codes.

## 2. Build & Run (ROS 2: Foxy / Humble / Jazzy)

### 2.1 Clone the source code

```shell
git clone https://github.com/SCUT-RobotIC/Skylandx_ros_driver.git ~/ws/src/skylandx_ros_driver
```

  **Note :**

  The ROS 2 package lives at the repository root. Its name is all lower case — `skylandx_ros_driver` — while the GitHub repository itself is still `Skylandx_ros_driver`. Be sure to clone the source code into a `[work_space]/src/` folder (as shown above), otherwise colcon will not find the package.

### 2.2 Build

```shell
cd ~/ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select skylandx_ros_driver --symlink-install
```

  **Note :**

  Use `foxy`, `humble` or `jazzy` in the `source` command depending on your ROS 2 distribution.
  On ROS 2 Foxy / Ubuntu 20.04 no newer GCC or asio is required: the driver is plain C++17.

### 2.3 Run

Set `host_ip` in `config/param.yaml` to the IP address of the network interface connected to the LiDAR (see 5.1), then:

```shell
source ~/ws/install/setup.bash
ros2 launch skylandx_ros_driver skylandx_ros_driver.launch.py
```

Or run the node directly with a parameter file:

```shell
ros2 run skylandx_ros_driver skylandx_ros_driver_node --ros-args \
  --params-file ~/ws/src/skylandx_ros_driver/config/param.yaml
```

## 3. Build & Run (ROS 1: Noetic)

### 3.1 Layout

The ROS 1 package lives in the `ros1/` sub-directory and keeps the same package name, `skylandx_ros_driver`. It **shares the same UDP protocol implementation** (`skylandx_ros_driver.cpp` / `skylandx_ros_driver.h`) with the ROS 2 package; only the node layer (publishers, parameters, timers) is rewritten with roscpp.

catkin does not support mixed workspaces, so putting the whole repository into `catkin_ws/src` (which also contains the ament package at the root) fails with *"This workspace contains non-catkin packages…"*. Put **only the `ros1/` directory** into the catkin workspace.

### 3.2 Build

```shell
# 1) clone the repository anywhere (NOT inside catkin_ws/src)
git clone https://github.com/SCUT-RobotIC/Skylandx_ros_driver.git ~/skylandx_ros_driver

# 2) link (or copy) only the ros1 sub-directory into the catkin workspace
mkdir -p ~/catkin_ws/src
ln -s ~/skylandx_ros_driver/ros1 ~/catkin_ws/src/skylandx_ros_driver
#    or: cp -r ~/skylandx_ros_driver/ros1 ~/catkin_ws/src/skylandx_ros_driver

# 3) build
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make
```

`ros1/` is a self-contained catkin package (it carries its own copy of `skylandx_ros_driver.cpp` / `skylandx_ros_driver.h`, identical to the ROS 2 one), so it can also be copied to another machine on its own.

### 3.3 Run

```shell
source ~/catkin_ws/devel/setup.bash
roslaunch skylandx_ros_driver skylandx_ros_driver.launch host_ip:=192.168.100.150
```

The launch file loads `ros1/config/param.yaml` into the node's private namespace, and the `host_ip` / `lidar_topic` / `imu_topic` args override the corresponding entries.

Or use `rosrun` with private parameters:

```shell
rosrun skylandx_ros_driver skylandx_ros_driver_node _host_ip:=192.168.100.150 _lidar_topic:=/skylandx/lidar
```

### 3.4 ROS 1 parameter differences

Parameter names are identical to the ROS 2 version (see 5.1). The only differences are:

  * ROS 1 reads `ros1/config/param.yaml` (flat YAML, loaded as private parameters);
  * ROS 2 reads `config/param.yaml` (`/**/ros__parameters` layout, loaded via `--params-file`).

## 4. Published topics

> The public interface is model-agnostic: topics and node names use the `skylandx` namespace without a model identifier. The driver provides no services.

| Topic              | Type                          | Rate     | Description                                        |
| ------------------ | ----------------------------- | -------- | -------------------------------------------------- |
| `/skylandx/lidar`  | `sensor_msgs/PointCloud2`     | 10 Hz    | Point cloud; fields x/y/z/intensity/timestamp      |
| `/skylandx/imu`    | `sensor_msgs/Imu`             | ~200 Hz  | Raw IMU data                                       |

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

  * RoboLidar V65: **x: 18.90 mm, y: 24.64 mm, z: -53.5 mm** (reference value).
  * RoboLidar V90: refer to the model's manual or factory calibration.

  Compensate this offset in your system when strict IMU-LiDAR alignment is required.

## 5. Configuration

### 5.1 Driver parameters

All parameters are defined in `config/param.yaml` (for ROS 1 the file is `ros1/config/param.yaml`; parameter names are identical):

| Parameter                     | Description                                                         | Default              |
| ----------------------------- | ------------------------------------------------------------------- | -------------------- |
| `lidar_topic`                 | Topic name of the point cloud                                       | `/skylandx/lidar`    |
| `lidar_frame`                 | Frame ID of the point cloud                                         | `skylandx_frame`          |
| `imu_topic`                   | Topic name of the IMU data                                          | `/skylandx/imu`      |
| `imu_frame`                   | Frame ID of the IMU data                                            | `imu_frame`          |
| `lidar_publish_time_interval` | Publishing period of the point cloud, unit: s                       | `0.1`                |
| `host_ip`                     | **IP address of the host network interface connected to the LiDAR** | `192.168.100.150`    |
| `is_topic_name_with_lidar_ip` | Append the LiDAR IP suffix to topic names (multi-LiDAR mode)        | `false`              |

### 5.2 LiDAR IP auto-detection

The driver identifies the LiDAR IP from the source address of the received packets, so the LiDAR IP never has to be configured:

1. At startup, the driver binds two UDP sockets to `host_ip` (the host's own IP):

   * point cloud port: **56301**
   * IMU port: **56401**

2. Once powered on, the LiDAR sends UDP packets from its own IP with fixed source ports:

   * point cloud data: source port **56300**
   * IMU data: source port **56400**

3. The driver receives packets with `async_receive_from` and obtains the `sender_endpoint` (source IP + source port) of each packet. Only packets whose source port is 56300 or 56400 are processed, so unrelated traffic is filtered out.

4. The source IP of the packet, `sender_endpoint.address()`, is passed to the callback as the LiDAR IP. In other words, **the driver does not need to know the LiDAR IP in advance; the first received packet is enough to identify it**.

5. Multi-LiDAR support: the node keeps an `unordered_map` keyed by LiDAR IP, and each LiDAR has its own publishers. When `is_topic_name_with_lidar_ip` is `true`, topic names get an `_ip1_ip2_ip3_ip4` suffix (for example `/skylandx/lidar_192_168_100_100`) so that data from different LiDARs can be distinguished.

### 5.3 Multi-LiDAR mode

To connect more than one LiDAR to the same host:

1. Make sure every LiDAR can reach `host_ip`, and that the host has a route to each LiDAR.
2. Set `is_topic_name_with_lidar_ip: true` in `config/param.yaml`.
3. Read each LiDAR's data from the topic with the matching IP suffix.

## 6. Data Recording & Playback

`record_tool.sh` is an interactive tool that covers recording and playback. It starts the driver automatically when needed.

> **`record_tool.sh` currently supports ROS 2 only** (it depends on `rclpy` and `ros2 bag`).
> On ROS 1, use `rosbag record -O skylandx.bag /skylandx/lidar /skylandx/imu` and
> `rosbag play skylandx.bag` instead.

```shell
cd ~/ws/src/skylandx_ros_driver
./record_tool.sh
```

### 6.1 Main menu

```text
 1) Data recording (IMU CSV / point cloud rosbag)
 2) One-click rosbag playback (offline validation)
 3) Start LiDAR driver (background)
 0) Exit
```

  **Note :**

  The interactive menu is printed in Chinese; the block above is its English translation.

All recorded data is saved in the `record/` directory, which is ignored by `.gitignore`.

### 6.2 Recording

The recording menu detects the driver automatically and starts it if it is not running (the log is written to `/tmp/skylandx_ros_driver_auto.log`). Supported modes:

  * **IMU only** → CSV file, with automatic pose detection written to the file header;
  * **Point cloud only** → rosbag;
  * **Point cloud + IMU** → rosbag;
  * **Pose tag** → optionally mark the device pose (upright / side / upside down) while recording a rosbag. The tag is written to `pose_info.yaml` inside the bag directory, and can also be added afterwards.

### 6.3 rosbag playback

Replay any rosbag in `record/` for offline validation:

  * topic selection: all topics / IMU only / point cloud only;
  * playback rate (0.5×, 2.0×, ...) and loop playback;
  * when the driver is running, topics are remapped to `/skylandx/bag/*` by default so that playback and live data do not interfere with each other.

### 6.4 Helper scripts

| Script                                      | Description                                                         |
| ------------------------------------------- | ------------------------------------------------------------------- |
| `record_imu_csv.py`                         | Record IMU data to CSV with automatic pose detection                |
| `detect_pose_live.py` / `mark_bag_pose.py`  | Detect the current pose live / add or query a pose tag for a rosbag |
| `pose_utils.py`                             | Shared pose detection helpers                                       |
| `bag_utils.py`                              | rosbag2 reader (sqlite3 + CDR, no extra dependencies)               |

## 7. FAQ

### 7.1 No point cloud is displayed in RViz

Check the "Fixed Frame" field in the RViz "Global Options" panel. Set it to `skylandx_frame` (or the value of `lidar_frame`), and make sure a `PointCloud2` display is subscribed to `/skylandx/lidar`.

### 7.2 No data is received from the LiDAR

  * Make sure `host_ip` is the IP address of the network interface connected to the LiDAR, not `127.0.0.1`.
  * Make sure the host and the LiDAR are in the same subnet.
  * Check that UDP ports 56301 (point cloud) and 56401 (IMU) are not blocked by a firewall.

### 7.3 Data from multiple LiDARs is mixed on the same topics

Set `is_topic_name_with_lidar_ip: true` in `config/param.yaml`. Each LiDAR then publishes to its own topics with an `_ip1_ip2_ip3_ip4` suffix, for example `/skylandx/lidar_192_168_100_100`.

### 7.4 `record_tool.sh` reports that no ROS 2 environment is found

Source a ROS 2 environment before running the script, or make sure ROS 2 is installed in `/opt/ros/humble`, `/opt/ros/jazzy` or `/opt/ros/rolling`.

### 7.5 What is the shape of the LiDAR scan pattern?

The scan stripes are vertical. Some SLAM algorithms assume horizontal scan lines or a specific point-cloud distribution, so they may need targeted adaptation for this vertical pattern.

### 7.6 ROS 1 build fails with `This workspace contains non-catkin packages`

catkin does not support mixed workspaces. This means the whole repository (including the ROS 2 ament package at the root) was placed in `catkin_ws/src`. Put only the `ros1/` directory there:

```shell
ln -s ~/skylandx_ros_driver/ros1 ~/catkin_ws/src/skylandx_ros_driver
```

### 7.7 The node exits immediately with `bind: Cannot assign requested address`

`host_ip` must be an address that actually exists on the host and is on the same subnet as the LiDAR. Binding the UDP sockets fails when it is set to `127.0.0.1` or to an address the machine does not own. Check `ip addr`, then update `ros1/config/param.yaml` / `config/param.yaml`, or override it via `roslaunch ... host_ip:=...` or `--ros-args -p host_ip:=...`.

Both versions now print a contextual FATAL log and exit with a non-zero code instead of terminating with an uncaught exception, for example:

```text
[FATAL] ... failed to start skylandx driver: bind: Cannot assign requested address
            | host_ip='192.168.100.150' must be an address of a local network interface (check `ip addr`)
```

### 7.8 ROS 2 binary fails with `undefined symbol ... class_loader` on a machine that also has Noetic

The problem is the **build shell**, not the driver. If Noetic is sourced in the terminal where the Foxy workspace is built, colcon records `/opt/ros/noetic` as a chained prefix inside `install/setup.bash`. At runtime ROS 1's `libclass_loader.so` is then loaded first; it lacks the ROS 2 `ClassLoader::getLibraryPath` symbol, so the node aborts at startup.

Fix: open a fresh terminal, source only `/opt/ros/foxy/setup.bash`, then `rm -rf build install && colcon build`. Verify with:

```shell
grep noetic install/setup.bash   # must print nothing
```

The same applies to `catkin_make` for ROS 1: build it in a Noetic-only shell.

## Appendix: package layout

```text
skylandx_ros_driver/
├── CMakeLists.txt              # ROS 2 (ament) build script
├── package.xml                 # ROS 2 package manifest
├── README.md                   # English README (default)
├── README.zh-CN.md             # Chinese README
├── record_tool.sh              # Interactive recording / playback tool (ROS 2)
├── config/
│   └── param.yaml              # ROS 2 driver parameters
├── launch/
│   └── skylandx_ros_driver.launch.py    # ROS 2 launch file
├── src/
│   ├── skylandx_ros_driver.cpp/.h       # UDP communication and protocol parsing (shared)
│   └── skylandx_ros_driver_node.cpp/.h  # ROS 2 node and data publishing
├── ros1/                       # ROS 1 (catkin) package, self-contained
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── config/param.yaml       # ROS 1 driver parameters
│   ├── launch/skylandx_ros_driver.launch
│   └── src/
│       ├── skylandx_ros_driver.cpp/.h   # copy of the shared UDP implementation
│       └── skylandx_ros_driver_node.cpp # ROS 1 node
└── tool/                       # helper scripts
    ├── setup_lidar_net.sh      # configure the host NIC for the LiDAR
    ├── set_skylandx_lidar_ip/  # standalone LiDAR IP configuration utility
    ├── skylandx_control_cpp/ # standalone UDP control tool with YAML commands
    ├── skylandx_control_python/ # parameter configuration with automatic Save/readback
    └── *.py                    # recording / playback helpers
```

## 8. Dataset & Benchmark

We provide a dataset and a benchmark for LiDAR-inertial SLAM on matched scenes. Sequences `03` and `04` were recorded with a RoboLidar V65. See the benchmark for the full experimental setup.

- Dataset: <https://drive.google.com/drive/folders/1mxZHNM4_NCcRS3kTVd6HRsK5EZY6UiQu?usp=sharing>
- Benchmark repository: <https://github.com/jimaoo0222/slam_benchmark_v02>
- Benchmark website: <https://jimaoo0222.github.io/slam_benchmark_v02/>

## 9. License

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
