# SkylandX 雷达 ROS2 驱动

[English](README.md) | [**简体中文**](README.zh-CN.md)

SkylandX C01 / D03 ROS2 驱动是面向 SkylandX C01 与 D03 固态激光雷达的轻量级 ROS2 驱动包。两款雷达共用同一套 UDP 协议与数据包格式,同一份驱动无需型号选择参数即可直接使用。驱动直接实现 UDP 协议,不依赖任何厂商 SDK,点云与 IMU 数据均以标准 ROS2 消息发布。

  **特性:**

  * 一份驱动同时支持 C01 与 D03,无需按型号编译或配置。
  * 不依赖雷达 SDK,直接实现 UDP 通信。
  * 自动识别雷达 IP,只需配置主机 IP。
  * 支持多雷达,可选在话题名后附加雷达 IP 后缀。
  * 点云以标准 `sensor_msgs/PointCloud2` 发布,10 Hz;IMU 以 `sensor_msgs/Imu` 发布,约 200 Hz。
  * 交互式录制与回放工具 `record_tool.sh`,支持 IMU CSV 与 rosbag 录制。

## 支持的型号

| 型号 | 视场角(水平 × 垂直) | 测距 | 点频(双线 / 单线) | 帧率 | 尺寸 | 重量 |
| ---- | -------------------- | ---- | ------------------ | ---- | ---- | ---- |
| C01 | 360° × 65°(−20°…+45°) | 40 m @10% / 70 m @80% | 216,000 / 108,000 pts/s | 最高 30 Hz | 73 × 73.75 × 77.8 mm | 420 g |
| D03 | 360° × 90°(−42°…+48°) | 40 m @10% / 70 m @80% | 300,000 / 150,000 pts/s | 典型 10 Hz,最高 30 Hz | 80 × 80 × 89 mm | 420 g |

两款雷达均采用 905 nm Class 1 激光、200 Hz IMU(3 轴加速度 + 3 轴角速度)、UDP 接口、IP67 防护、100 klux 抗强光、12–30 V DC 供电,最大功率 15 W,均为非重复扫描。

  **注意:**

  驱动输出频率由 `lidar_publish_time_interval` 控制(默认 `0.1` s,即 10 Hz),与雷达自身帧率无关。如需约 30 Hz 输出,可将其设为 `0.0333`。

## 1. 准备工作

### 1.1 系统要求

  * Ubuntu 22.04,对应 ROS2 Humble;
  * Ubuntu 24.04,对应 ROS2 Jazzy;

  **提示:**

  Colcon 是 ROS2 使用的编译工具。

  Colcon 安装方法:[Colcon installation instructions](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html)

### 1.2 安装 ROS2

ROS2 Humble 安装请参考:
[ROS2 Humble installation instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)

ROS2 Jazzy 安装请参考:
[ROS2 Jazzy installation instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debians.html)

推荐安装 Desktop-Full 版本。

### 1.3 安装依赖

  * Asio:

```shell
sudo apt install libasio-dev
```

  * 录制工具所需的 Python 包(`rclpy` 随 ROS2 一起安装):

```shell
pip3 install numpy pyyaml
```

## 2. 编译与运行

### 2.1 克隆源码

```shell
git clone https://github.com/SCUT-RobotIC/Skylandx_ros_driver.git ~/ws/src/Skylandx_ros_driver
```

  **注意:**

  ROS 包名仍为 `c01_driver`,仓库名为 `Skylandx_ros_driver`。请务必将源码克隆到 '[工作空间]/src/' 目录下(如上所示),否则 colcon 将无法找到该包。

### 2.2 编译

```shell
cd ~/ws
source /opt/ros/humble/setup.bash
colcon build --packages-select c01_driver --symlink-install
```

  **注意:**

  使用 ROS2 Jazzy 时,请将上述命令中的 `humble` 替换为 `jazzy`。

### 2.3 运行

先将 `config/param.yaml` 中的 `host_ip` 修改为与雷达相连网卡的 IP(见 3.1),然后:

```shell
source ~/ws/install/setup.bash
ros2 launch c01_driver c01_driver.launch.py
```

或直接指定参数文件运行节点:

```shell
ros2 run c01_driver c01_driver_node --ros-args \
  --params-file ~/ws/src/Skylandx_ros_driver/config/param.yaml
```

### 2.4 发布的话题

| 话题               | 类型                       | 频率     | 说明                                      |
| ------------------ | -------------------------- | -------- | ----------------------------------------- |
| `/Skylandx/lidar`  | `sensor_msgs/PointCloud2`  | 10 Hz    | 点云,字段 x/y/z/intensity/timestamp      |
| `/Skylandx/imu`    | `sensor_msgs/Imu`          | ~200 Hz  | 原始 IMU 数据                             |

点云字段如下:

```c
float32 x          # X 轴,单位:m
float32 y          # Y 轴,单位:m
float32 z          # Z 轴,单位:m
float32 intensity  # 反射率,0.0 ~ 255.0
float64 timestamp  # 点时间戳,单位:s
```

  **注意:**

  IMU 消息仅包含角速度(rad/s)与线加速度(m/s²),不提供姿态,`orientation_covariance[0]` 固定为 -1。

  **注意:**

  IMU 模块未安装在激光测距中心位置,偏移随型号不同:

  * C01:**x: 18.90 mm,y: 24.64 mm,z: -53.5 mm**(参考值)。
  * D03:请以 D03 手册或出厂标定为准。

  在需要 IMU 与激光严格对齐的场景中,请务必在系统中补偿该偏移。

### 2.5 目录结构

```text
Skylandx_ros_driver/
├── CMakeLists.txt
├── package.xml
├── README.md                   # 英文 README(GitHub 默认显示)
├── README.zh-CN.md             # 中文 README
├── record_tool.sh              # 交互式录制 / 回放工具
├── config/
│   └── param.yaml              # 驱动参数
├── launch/
│   └── c01_driver.launch.py    # launch 文件(加载 param.yaml)
├── src/
│   ├── c01_driver.cpp/.h       # UDP 通信与协议解析
│   └── c01_driver_node.cpp/.h  # ROS2 节点与数据发布
└── tool/                       # 录制 / 回放辅助 Python 脚本
```

## 3. 配置说明

### 3.1 驱动参数

所有参数均在 `config/param.yaml` 中定义:

| 参数                          | 说明                                                   | 默认值               |
| ----------------------------- | ------------------------------------------------------ | -------------------- |
| `lidar_topic`                 | 点云话题名                                             | `/Skylandx/lidar`    |
| `lidar_frame`                 | 点云坐标系                                             | `c01_frame`          |
| `imu_topic`                   | IMU 话题名                                             | `/Skylandx/imu`      |
| `imu_frame`                   | IMU 坐标系                                             | `imu_frame`          |
| `lidar_publish_time_interval` | 点云发布周期,单位:s                                   | `0.1`                |
| `host_ip`                     | **与雷达相连网卡的主机 IP**                            | `192.168.100.150`    |
| `is_topic_name_with_lidar_ip` | 话题名是否附加雷达 IP 后缀(多雷达)                    | `false`              |

### 3.2 雷达 IP 自动检测

驱动通过数据包的源地址识别雷达 IP,因此无需预先配置雷达 IP:

1. 驱动启动时,将两个 UDP socket 绑定到 `host_ip`(主机自己的 IP)的以下端口:

   * 点云端口:**56301**
   * IMU 端口:**56401**

2. 雷达上电后,会从自身的 IP、以固定源端口持续向主机发送 UDP 数据:

   * 点云数据:源端口 **56300**
   * IMU 数据:源端口 **56400**

3. 驱动使用 `async_receive_from` 接收数据包,同时获取数据包的 `sender_endpoint`(源 IP + 源端口)。只有源端口为 56300 / 56400 的数据包才会被处理,从而过滤掉无关流量。

4. 驱动将 `sender_endpoint.address()`(即数据包的源 IP,也就是雷达的 IP)作为雷达 IP 传入回调。也就是说,**驱动不需要预先知道雷达 IP,收到的第一帧数据即可自动识别**。

5. 多雷达支持:节点以雷达 IP 为 key 维护一个 `unordered_map`,每台雷达对应一个独立的发布者。若开启 `is_topic_name_with_lidar_ip`,话题名会自动附加 `_ip1_ip2_ip3_ip4` 后缀(如 `/Skylandx/lidar_192_168_100_100`),以区分多台雷达的数据。

### 3.3 多雷达模式

在同一主机上连接多台雷达时:

1. 确保每台雷达都能访问 `host_ip`,且主机到每台雷达均有路由。
2. 在 `config/param.yaml` 中设置 `is_topic_name_with_lidar_ip: true`。
3. 通过带有对应 IP 后缀的话题读取各雷达的数据。

## 4. 数据录制与回放

`record_tool.sh` 是覆盖录制与回放的交互式工具,需要时会自动启动驱动。

```shell
cd ~/ws/src/Skylandx_ros_driver
./record_tool.sh
```

### 4.1 主菜单

```text
 1) 数据录制(IMU CSV / 点云 rosbag)
 2) rosbag 一键播放(离线回放验证)
 3) 启动雷达驱动(后台运行)
 0) 退出
```

录制数据统一保存在 `record/` 目录(已被 `.gitignore` 忽略)。

### 4.2 数据录制

进入录制菜单时自动检测雷达驱动,未运行则自动拉起(日志见 `/tmp/c01_driver_auto.log`)。支持:

  * **仅 IMU** → CSV 文件,自动识别姿态并写入文件头;
  * **仅点云** → rosbag;
  * **点云 + IMU** → rosbag;
  * **姿态标记** → 录制 rosbag 时可选标记设备摆放姿态(正放/侧放/倒放),写入 bag 目录的 `pose_info.yaml`,也可事后补标记。

### 4.3 rosbag 回放

回放 `record/` 中的 rosbag,用于离线验证:

  * 话题选择:全部 / 仅 IMU / 仅点云;
  * 倍速播放(0.5×、2.0× 等)与循环播放;
  * 驱动运行时自动将话题重映射到 `/Skylandx/bag/*`,与实时数据并存且互不干扰。

### 4.4 工具脚本

| 脚本                                       | 说明                                               |
| ------------------------------------------ | -------------------------------------------------- |
| `record_imu_csv.py`                        | 录制 IMU 到 CSV,自动识别并标记姿态                |
| `detect_pose_live.py` / `mark_bag_pose.py` | 实时识别姿态 / 为 rosbag 补写或查询姿态标记        |
| `pose_utils.py`                            | 姿态识别公共函数                                   |
| `bag_utils.py`                             | rosbag2 读取(纯 sqlite3 + CDR 解析,无额外依赖)    |

## 5. 常见问题

### 5.1 RViz 中没有点云显示

检查 RViz "Global Options" 面板中的 "Fixed Frame" 是否设置为 `c01_frame`(或 `lidar_frame` 的值),并确认已添加订阅 `/Skylandx/lidar` 的 `PointCloud2` 显示项。

### 5.2 收不到雷达数据

  * 确认 `host_ip` 是与雷达相连网卡的 IP,而不是 `127.0.0.1`;
  * 确认主机与雷达处于同一网段;
  * 检查防火墙是否拦截了 UDP 端口 56301(点云)与 56401(IMU)。

### 5.3 多台雷达的数据混在同一话题

在 `config/param.yaml` 中设置 `is_topic_name_with_lidar_ip: true`。此后每台雷达分别发布到带 `_ip1_ip2_ip3_ip4` 后缀的话题,例如 `/Skylandx/lidar_192_168_100_100`。

### 5.4 `record_tool.sh` 提示未找到 ROS2 环境

运行脚本前先 source ROS2 环境,或确认 ROS2 安装在 `/opt/ros/humble`、`/opt/ros/jazzy`、`/opt/ros/rolling` 之一。

### 5.5 这个雷达的扫描条纹是什么形状的?

扫描条纹是竖直的。部分 SLAM 算法默认假设水平扫描线或特定的点云分布,使用前可能需要针对这种竖直条纹做适配。

## 6. 许可证

本项目遵循 **MIT License**。

Copyright (C) 2025 Yingjie Huang
Copyright (C) 2026 SCUT-RobotIC

许可证全文见 [LICENSE.txt](LICENSE.txt)。

## 关于我们

我们来自华南理工大学广州国际校区 RobotIC 实验室。技术自由与创新，是我们保持韧性、不断前行的动力。

如果这个工具包为你节省了时间，或对你的研究有所助益，欢迎关注并支持这个由热爱与信念支撑的 ROBOCON 机器人实验室团队。

<p align="center">
  <img src="docs/lab_contact.png" alt="RobotIC 实验室联系方式" width="480">
</p>
