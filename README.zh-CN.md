# SkylandX 雷达 ROS Noetic 驱动

[English](README.md) | [**简体中文**](README.zh-CN.md)

本分支提供 SkylandX C01 和 D03 固态激光雷达的 ROS 1 Noetic 驱动。两种型号共用同一套 UDP 数据包格式，因此无需型号选择参数即可使用同一个驱动。驱动直接实现 UDP 协议，不依赖厂商 SDK。

驱动发布标准的 `sensor_msgs/PointCloud2` 和 `sensor_msgs/Imu` 消息，并从收到的数据包源地址自动识别雷达 IP；只需要配置连接雷达的主机网卡地址。

## 主要特性

- 同时支持 C01 和 D03。
- 直接 UDP 通信，不依赖雷达 SDK。
- 自动识别雷达 IP。
- 支持多雷达话题 IP 后缀。
- 发布标准点云和 IMU 消息。
- 提供 ROS1 录制、回放、CSV 和姿态工具。

## 支持的型号

| 型号 | 视场角（水平 x 垂直） | 测距 | 点频（双线 / 单线） | 帧率 | 尺寸 | 重量 |
| ---- | ---------------------- | ---- | -------------------- | ---- | ---- | ---- |
| C01 | 360 deg x 65 deg（-20...+45 deg） | 40 m @10% / 70 m @80% | 216,000 / 108,000 pts/s | 最高 30 Hz | 73 x 73.75 x 77.8 mm | 420 g |
| D03 | 360 deg x 90 deg（-42...+48 deg） | 40 m @10% / 70 m @80% | 300,000 / 150,000 pts/s | 典型 10 Hz，最高 30 Hz | 80 x 80 x 89 mm | 420 g |

两种型号均使用 905 nm Class 1 激光、200 Hz IMU、UDP 接口、IP67 防护和 12-30 V DC 供电，采用非重复扫描。

ROS 点云输出周期由 `lidar_publish_time_interval` 控制，与雷达自身帧率无关。默认值为 `0.1` 秒（约 10 Hz）；设为 `0.0333` 可得到约 30 Hz 输出。

## 1. 准备工作

### 1.1 系统要求

- Ubuntu 20.04 + ROS Noetic。
- ROS Noetic 提供的 `roscpp`、`sensor_msgs`、`rospy` 和 `rosbag`。
- `libboost-system-dev`。
- 与雷达相连的有线网卡。

驱动监听点云 UDP 端口 `56301` 和 IMU UDP 端口 `56401`，分别处理雷达源端口 `56300` 和 `56400` 的数据。

### 1.2 Python 依赖

辅助脚本使用 Python 3、NumPy 和 PyYAML。Ubuntu/ROS Noetic 下可安装：

```bash
sudo apt install python3-numpy python3-yaml
```

## 2. 编译与运行

### 2.1 获取源码

ROS 包名为 `c01_driver`，仓库名为 `Skylandx_ros_driver`。源码必须放在 catkin 工作空间的 `src/` 目录下。

```bash
mkdir -p ~/Skylandx_noetic_ws/src
cd ~/Skylandx_noetic_ws/src
git clone -b noetic https://github.com/SCUT-RobotIC/Skylandx_ros_driver.git
```

### 2.2 编译

```bash
cd ~/Skylandx_noetic_ws
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

如果系统 CMake 报告已移除低于 3.5 的兼容性，可使用：

```bash
catkin_make -DCMAKE_POLICY_VERSION_MINIMUM=3.5
```

### 2.3 运行

把 `config/param.yaml` 中的 `host_ip` 设置为连接雷达的有线网卡地址，然后运行：

```bash
source ~/Skylandx_noetic_ws/devel/setup.bash
roslaunch c01_driver c01_driver.launch
```

也可以直接运行节点：

```bash
rosrun c01_driver c01_driver_node _host_ip:=192.168.100.150
```

### 2.4 发布的话题

| 话题 | 类型 | 典型频率 | 说明 |
| ---- | ---- | -------- | ---- |
| `/Skylandx/lidar` | `sensor_msgs/PointCloud2` | 10 Hz | 点云 |
| `/Skylandx/imu` | `sensor_msgs/Imu` | 约 200 Hz | IMU 数据 |

点云字段：

```text
float32 x          # X 轴，单位：m
float32 y          # Y 轴，单位：m
float32 z          # Z 轴，单位：m
float32 intensity  # 反射率，0.0 到 255.0
float64 timestamp  # 点时间戳，单位：s
```

IMU 角速度单位为 rad/s，线加速度单位为 m/s²。雷达不提供姿态，因此 `orientation_covariance[0]` 为 `-1`。C01 IMU 相对测距中心的参考偏移为 x=18.90 mm、y=24.64 mm、z=-53.5 mm；D03 请以产品手册或实际标定结果为准。

检查输出：

```bash
rostopic list
rostopic hz /Skylandx/lidar
rostopic hz /Skylandx/imu
rostopic echo -n 1 /Skylandx/lidar
rostopic echo -n 1 /Skylandx/imu
```

### 2.5 目录结构

```text
Skylandx_ros_driver/
├── CMakeLists.txt
├── package.xml
├── README.md
├── README.zh-CN.md
├── record_tool.sh              # ROS1 交互式录制 / 回放工具
├── config/
│   └── param.yaml              # 驱动参数
├── launch/
│   └── c01_driver.launch       # ROS1 launch 文件，加载 param.yaml
├── src/
│   ├── c01_driver.cpp/.h       # UDP 通信与协议解析
│   └── c01_driver_node.cpp/.h  # ROS1 节点与消息发布
└── tool/                       # ROS1 录制 / 姿态辅助脚本
```

## 3. 配置说明

### 3.1 配置网卡

主机网卡和雷达必须处于同一个 `192.168.100.0/24` 网段。选择一个未占用的主机地址，例如 `192.168.100.150`：

```bash
nmcli connection show
sudo nmcli connection modify "有线连接 2" \
  ipv4.method manual ipv4.addresses 192.168.100.150/24 \
  ipv4.never-default yes
sudo nmcli connection up "有线连接 2"
ip -4 addr show
```

请按本机实际情况替换连接名称和地址，并在 `config/param.yaml` 中填写相同地址。连接实体雷达时不能使用 `127.0.0.1`。

### 3.2 驱动参数

所有参数均在 `config/param.yaml` 中定义：

| 参数 | 说明 | 默认值 |
| ---- | ---- | ------ |
| `lidar_topic` | 点云话题 | `/Skylandx/lidar` |
| `lidar_frame` | 点云坐标系 | `c01_frame` |
| `imu_topic` | IMU 话题 | `/Skylandx/imu` |
| `imu_frame` | IMU 坐标系 | `imu_frame` |
| `lidar_publish_time_interval` | 点云发布周期（秒） | `0.1` |
| `host_ip` | UDP socket 绑定的主机网卡地址 | `192.168.100.150` |
| `is_topic_name_with_lidar_ip` | 是否在话题名后附加雷达 IP | `false` |

### 3.3 雷达 IP 自动识别

雷达 IP 不需要预先配置：

1. 节点将 `host_ip` 绑定到 UDP 端口 `56301` 和 `56401`。
2. 雷达从源端口 `56300` 和 `56400` 发送点云与 IMU 数据。
3. 节点按源端口过滤数据，并从数据包源地址获取雷达 IP。

当 `is_topic_name_with_lidar_ip` 为 `true` 时，每台雷达会获得类似 `/Skylandx/lidar_192_168_100_200` 和 `/Skylandx/imu_192_168_100_200` 的话题名。

### 3.4 多雷达模式

连接多台雷达时，确保每台雷达都能访问主机地址，将 `is_topic_name_with_lidar_ip: true` 写入配置，并订阅对应 IP 后缀的话题。

## 4. 录制、回放与姿态工具

`record_tool.sh` 是 ROS1 交互式录制和回放工具。当检测不到 `/Skylandx/lidar` 话题时，它会自动启动驱动。请从包目录运行：

```bash
cd ~/Skylandx_noetic_ws/src/Skylandx_ros_driver
source /opt/ros/noetic/setup.bash
source ~/Skylandx_noetic_ws/devel/setup.bash
./record_tool.sh
```

菜单支持：

- 仅录制 IMU 到 CSV，并在 CSV 文件头写入自动识别的姿态；
- 仅录制点云或录制点云 + IMU 到 ROS1 `.bag`；
- 选择回放话题、回放速率、循环回放和前缀隔离；
- 自动或手动标记 rosbag 姿态。

录制文件保存在 `record/`，该目录已被 `.gitignore` 忽略。姿态元数据保存在 bag 旁边的 `<bag>.pose.yaml`，不会修改 bag 内容。

也可以直接调用辅助脚本：

```bash
python3 tool/record_imu_csv.py \
  --imu-topic /Skylandx/imu --duration-min 1 --output record/imu.csv
python3 tool/detect_pose_live.py --imu-topic /Skylandx/imu --seconds 3
python3 tool/mark_bag_pose.py \
  --bag record/lidar_imu_YYYYMMDD_HHMMSS.bag --auto
python3 tool/mark_bag_pose.py \
  --bag record/lidar_imu_YYYYMMDD_HHMMSS.bag --query
```

| 脚本 | 说明 |
| ---- | ---- |
| `record_imu_csv.py` | 录制 IMU CSV，并自动识别姿态 |
| `detect_pose_live.py` | 根据实时 IMU 识别当前姿态 |
| `mark_bag_pose.py` | 添加、自动识别或查询 rosbag 姿态标记 |
| `pose_utils.py` | 共享的 NumPy 姿态识别工具 |
| `bag_utils.py` | 读取 ROS1 `.bag` 中的 IMU 数据 |

驱动运行时，回放菜单默认使用 `rosbag play --prefix /Skylandx/bag`，隔离后的话题为 `/Skylandx/bag/Skylandx/lidar` 和 `/Skylandx/bag/Skylandx/imu`。


## 5. 常见问题

### 5.1 RViz 中没有点云

将 RViz 的 `Fixed Frame` 设置为 `c01_frame`（或配置中的 `lidar_frame`），并添加订阅 `/Skylandx/lidar` 的 `PointCloud2` 显示。

### 5.2 雷达没有数据

- 确认 `host_ip` 是连接雷达的有线网卡地址。
- 确认主机和雷达处于同一网段。
- 确认 UDP 端口 `56301` 和 `56401` 未被防火墙阻止。
- 先执行 `rostopic list`，再检查 `rostopic hz /Skylandx/lidar` 和 `rostopic hz /Skylandx/imu`。

### 5.3 多台雷达数据混在同一话题

将 `is_topic_name_with_lidar_ip: true` 写入 `config/param.yaml`。之后每台雷达会发布到带有自身 `_ip1_ip2_ip3_ip4` 后缀的话题。

### 5.4 `catkin_make` 报 CMake 兼容性错误

使用 `catkin_make -DCMAKE_POLICY_VERSION_MINIMUM=3.5`，或在顶层 `CMakeLists.txt` 中更新 CMake 最低版本。

### 5.5 雷达扫描线是什么形状

扫描条纹为竖直方向。假设水平扫描线或特定点云分布的算法可能需要针对该扫描模式适配。

## 6. 许可证

本项目采用 **MIT License**，详见 [LICENSE.txt](LICENSE.txt)。

Copyright (C) 2025 Yingjie Huang
Copyright (C) 2026 SCUT-RobotIC

## 关于我们

我们是华南理工大学广州国际校区 RobotIC 实验室。

<p align="center">
  <img src="docs/lab_contact.png" alt="RobotIC Lab 联系方式" width="480">
</p>
