# SkylandX LiDAR ROS Noetic Driver

This branch provides a ROS 1 Noetic driver for SkylandX C01 and D03 LiDARs. Both models use the same UDP packet format. The driver publishes standard `sensor_msgs/PointCloud2` and `sensor_msgs/Imu` messages and does not require a vendor SDK.

## Requirements

- Ubuntu 20.04 with ROS Noetic (`roscpp`, `sensor_msgs`)
- `libboost-system-dev`
- A wired interface connected to the LiDAR

The driver listens on UDP port `56301` for point-cloud packets and `56401` for IMU packets. It accepts packets from source ports `56300` and `56400` respectively.

## Network setup

The host interface and LiDAR must be in the same `192.168.100.0/24` network. Choose an unused host address, for example `192.168.100.150`, and configure the wired connection as root:

```bash
nmcli connection show
sudo nmcli connection modify "有线连接 2" \
  ipv4.method manual ipv4.addresses 192.168.100.150/24 \
  ipv4.never-default yes
sudo nmcli connection up "有线连接 2"
ip -4 addr show
```

Replace the connection name and address for the actual machine. Set the same host address in `config/param.yaml`. The LiDAR address is detected from incoming packet source addresses; it is not a parameter.

## Build

Place the repository under a catkin workspace and build it with ROS Noetic:

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone -b noetic https://github.com/SCUT-RobotIC/Skylandx_ros_driver.git
cd ..
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

If the system CMake is newer than the version bundled with Noetic, add `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` to `catkin_make`.

## Run

Set `host_ip` in `config/param.yaml` to the address on the wired interface, then run:

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch c01_driver c01_driver.launch
```

The equivalent direct command is:

```bash
rosrun c01_driver c01_driver_node _host_ip:=192.168.100.150
```

Check output with:

```bash
rostopic list
rostopic hz /Skylandx/lidar
rostopic echo -n 1 /Skylandx/lidar
rostopic echo -n 1 /Skylandx/imu
```

The default topics are `/Skylandx/lidar` and `/Skylandx/imu`. Point-cloud output is controlled by `lidar_publish_time_interval` (default `0.1` seconds). Point fields are `x`, `y`, `z`, `intensity` (`float32`) and per-point `timestamp` (`float64`). The IMU message contains angular velocity in rad/s and acceleration in m/s²; orientation is unavailable and `orientation_covariance[0]` is `-1`.

## Parameters

All parameters are in `config/param.yaml`:

| Parameter | Default | Description |
| --- | --- | --- |
| `lidar_topic` | `/Skylandx/lidar` | Point-cloud topic |
| `lidar_frame` | `c01_frame` | Point-cloud frame |
| `imu_topic` | `/Skylandx/imu` | IMU topic |
| `imu_frame` | `imu_frame` | IMU frame |
| `lidar_publish_time_interval` | `0.1` | Point-cloud publish period in seconds |
| `host_ip` | `192.168.100.150` | Host address bound to UDP sockets |
| `is_topic_name_with_lidar_ip` | `false` | Append `_a_b_c_d` to topics for multiple LiDARs |

## Validation

The Noetic port has been compiled with catkin on this machine. Synthetic C01 point-cloud and IMU UDP datagrams sent to the local loopback address verified socket handling, protocol parsing, metre conversion, the `PointCloud2` field layout, and IMU unit conversion. This was not a test with the physical LiDAR; real LiDAR packet reception has not yet been verified. Configure the wired interface with a `192.168.100.x` address before performing that test.

## Recording, playback, and pose tools

`record_tool.sh` and the Python helpers under `tool/` now target ROS Noetic. Source ROS and the workspace, then run the menu from the repository directory:

```bash
source /opt/ros/noetic/setup.bash
source ~/Skylandx_noetic_ws/devel/setup.bash  # adjust the workspace path
./record_tool.sh
```

The menu records IMU CSV files, point-cloud or point-cloud+IMU ROS1 `.bag` files, plays bags, and marks the device pose. Pose metadata is stored beside a bag as `<bag>.pose.yaml` and does not modify the bag. The helpers can also be called directly:

```bash
python3 tool/record_imu_csv.py --imu-topic /Skylandx/imu \
  --duration-min 1 --output record/imu.csv
python3 tool/detect_pose_live.py --imu-topic /Skylandx/imu --seconds 3
python3 tool/mark_bag_pose.py --bag record/lidar_imu_YYYYMMDD_HHMMSS.bag --auto
```

The scripts use `rospy`, `rosbag`, and `sensor_msgs` from ROS Noetic plus `numpy` and `pyyaml`. ROS1 does not provide the ROS2-style per-topic `--remap` option for `rosbag play`; the menu's isolation mode uses `rosbag play --prefix /Skylandx/bag`, so the replay topics are `/Skylandx/bag/Skylandx/lidar` and `/Skylandx/bag/Skylandx/imu`.
