# SkylandX 雷达 ROS Noetic 驱动

本分支将 SkylandX C01/D03 雷达驱动移植到 ROS 1 Noetic。两种型号使用同一套 UDP 协议，驱动直接解析协议，不依赖厂商 SDK，并发布标准 `sensor_msgs/PointCloud2` 和 `sensor_msgs/Imu` 消息。

## 环境要求

- Ubuntu 20.04 + ROS Noetic（`roscpp`、`sensor_msgs`）
- `libboost-system-dev`
- 与雷达相连的有线网卡

驱动监听点云 UDP `56301` 和 IMU UDP `56401`，分别接收雷达源端口 `56300` 和 `56400` 的数据。

## 配置网卡

主机和雷达必须处于 `192.168.100.0/24`。先选择一个未占用的主机地址，例如 `192.168.100.150`，然后以 root 配置实际有线连接：

```bash
nmcli connection show
sudo nmcli connection modify "有线连接 2" \
  ipv4.method manual ipv4.addresses 192.168.100.150/24 \
  ipv4.never-default yes
sudo nmcli connection up "有线连接 2"
ip -4 addr show
```

将命令中的连接名称和地址替换为本机实际值，并在 `config/param.yaml` 中设置同一个 `host_ip`。雷达 IP 会从收到的数据包源地址自动识别，不需要单独填写。

## 编译

将仓库放入 catkin 工作空间：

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

如果系统 CMake 版本高于 Noetic 自带版本，使用 `catkin_make -DCMAKE_POLICY_VERSION_MINIMUM=3.5`。

## 运行与检查

把 `config/param.yaml` 的 `host_ip` 改成有线网卡地址，然后运行：

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch c01_driver c01_driver.launch
```

也可以直接指定参数：

```bash
rosrun c01_driver c01_driver_node _host_ip:=192.168.100.150
```

检查话题和点云：

```bash
rostopic list
rostopic hz /Skylandx/lidar
rostopic echo -n 1 /Skylandx/lidar
rostopic echo -n 1 /Skylandx/imu
```

默认话题是 `/Skylandx/lidar` 和 `/Skylandx/imu`。点云发布周期由 `lidar_publish_time_interval` 控制，默认 `0.1` 秒。点云字段为 `x`、`y`、`z`、`intensity`（`float32`）和点级 `timestamp`（`float64`）；坐标单位为米。IMU 角速度单位为 rad/s、线加速度单位为 m/s²；雷达不提供姿态，因此 `orientation_covariance[0]` 为 `-1`。

## 参数

参数位于 `config/param.yaml`：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `lidar_topic` | `/Skylandx/lidar` | 点云话题 |
| `lidar_frame` | `c01_frame` | 点云坐标系 |
| `imu_topic` | `/Skylandx/imu` | IMU 话题 |
| `imu_frame` | `imu_frame` | IMU 坐标系 |
| `lidar_publish_time_interval` | `0.1` | 点云发布周期（秒） |
| `host_ip` | `192.168.100.150` | UDP socket 绑定的主机地址 |
| `is_topic_name_with_lidar_ip` | `false` | 多雷达时在话题名后附加 `_a_b_c_d` |

## 已完成验证

本分支已在当前机器的 ROS Noetic 环境中通过 catkin 编译。此前使用本机脚本构造的 C01 UDP 点云数据报和 IMU 数据报，在 `127.0.0.1` 回环地址上验证了端口监听、协议解析、米制坐标转换、`PointCloud2` 字段布局和 IMU 单位换算。该测试不是连接真实雷达的测试；当前还没有完成真实雷达收包验证。真实验证需要先给有线网卡配置 `192.168.100.x` 地址，再观察 `/Skylandx/lidar` 的实际输出。

## 录制、回放与姿态工具

`record_tool.sh` 及 `tool/` 下的 Python 辅助脚本已适配 ROS Noetic。先加载环境，再从仓库目录运行：

```bash
source /opt/ros/noetic/setup.bash
source ~/Skylandx_noetic_ws/devel/setup.bash  # 按实际工作空间路径修改
./record_tool.sh
```

菜单支持 IMU CSV、点云或点云+IMU 的 ROS1 `.bag` 录制、回放和姿态标记。录制的姿态标记保存在同目录的 `<bag>.pose.yaml`，不会修改 bag 内容。也可以直接调用工具：

```bash
python3 tool/record_imu_csv.py --imu-topic /Skylandx/imu \
  --duration-min 1 --output record/imu.csv
python3 tool/detect_pose_live.py --imu-topic /Skylandx/imu --seconds 3
python3 tool/mark_bag_pose.py --bag record/lidar_imu_YYYYMMDD_HHMMSS.bag --auto
```

这些脚本依赖 ROS Noetic 提供的 `rospy`、`rosbag`、`sensor_msgs`，以及 `numpy` 和 `pyyaml`。回放时 ROS1 不支持 ROS2 风格的逐话题 `--remap`；菜单的隔离模式使用 `rosbag play --prefix /Skylandx/bag`，实际话题名为 `/Skylandx/bag/Skylandx/lidar` 和 `/Skylandx/bag/Skylandx/imu`。
