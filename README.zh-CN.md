# RoboLidar V65 / V90 ROS 1 / ROS 2 驱动

[English](README.md) | [**简体中文**](README.zh-CN.md)

开发参考：[通信协议（按实现整理）](docs/communication-protocol.zh-CN.md) · [18 笔提交审查](docs/change-review.zh-CN.md)

本驱动适用于 RoboLidar V65 和 RoboLidar V90 固态激光雷达，**同时提供 ROS 1 (Noetic) 与 ROS 2 (Foxy / Humble / Jazzy) 两个版本**。两款雷达共用同一套 UDP 协议与数据包格式，同一份驱动无需型号选择参数即可直接使用。驱动直接实现 UDP 协议，不依赖任何厂商 SDK，点云与 IMU 数据均以标准 ROS 消息发布。

  **特性:**

  * 一份驱动同时支持 RoboLidar V65 和 V90，无需按型号编译或配置。
  * 不依赖雷达 SDK,直接实现 UDP 通信。
  * 自动识别雷达 IP,只需配置主机 IP。
  * 支持多雷达,可选在话题名后附加雷达 IP 后缀。
  * 点云以标准 `sensor_msgs/PointCloud2` 发布,10 Hz;IMU 以 `sensor_msgs/Imu` 发布,约 200 Hz。
  * 交互式录制与回放工具 `record_tool.sh`,支持 IMU CSV 与 rosbag 录制。

## 兼容的雷达型号

> 型号只影响硬件参数、安装尺寸与 IMU 偏移，**不影响**话题、节点与服务命名——驱动对外接口始终使用 `skylandx`。

| 型号 | 视场角(水平 × 垂直) | 测距 | 点频(双线 / 单线) | 帧率 | 尺寸 | 重量 |
| ---- | -------------------- | ---- | ------------------ | ---- | ---- | ---- |
| RoboLidar V65 | 360° × 65°(−20°…+45°) | 40 m @10% / 70 m @80% | 216,000 / 108,000 pts/s | 最高 30 Hz | 73 × 73.75 × 77.8 mm | 420 g |
| RoboLidar V90 | 360° × 90°(−42°…+48°) | 40 m @10% / 70 m @80% | 300,000 / 150,000 pts/s | 典型 10 Hz,最高 30 Hz | 80 × 80 × 89 mm | 420 g |

两款雷达均采用 905 nm Class 1 激光、200 Hz IMU(3 轴加速度 + 3 轴角速度)、UDP 接口、IP67 防护、100 klux 抗强光、12–30 V DC 供电,最大功率 15 W,均为非重复扫描。

  **注意:**

  驱动输出频率由 `lidar_publish_time_interval` 控制(默认 `0.1` s,即 10 Hz),与雷达自身帧率无关。如需约 30 Hz 输出,可将其设为 `0.0333`。

## 1. 准备工作

### 1.1 支持的 ROS 版本

| ROS 版本 | 发行版 | 官方系统 | 包所在目录 | 编译工具 |
| -------- | ------ | -------- | ---------- | -------- |
| ROS 1 | Noetic | Ubuntu 20.04 | `ros1/` | `catkin_make` |
| ROS 2 | Foxy | Ubuntu 20.04 | 仓库根目录 | `colcon` |
| ROS 2 | Humble | Ubuntu 22.04 | 仓库根目录 | `colcon` |
| ROS 2 | Jazzy | Ubuntu 24.04 | 仓库根目录 | `colcon` |

> ROS 1 Noetic 与 ROS 2 Foxy 都以 Ubuntu 20.04 为官方平台，可以安装在同一台机器上共存。
> 使用时在不同终端分别 `source /opt/ros/noetic/setup.bash` 与 `source /opt/ros/foxy/setup.bash`即可，
> 不要把两者写进同一个 `~/.bashrc`。

### 1.2 安装 ROS

ROS 1 Noetic（Ubuntu 20.04）：
[ROS Noetic installation instructions](http://wiki.ros.org/noetic/Installation/Ubuntu)

ROS 2 Foxy（Ubuntu 20.04）：
[ROS 2 Foxy installation instructions](https://docs.ros.org/en/foxy/Installation/Ubuntu-Install-Debians.html)

ROS 2 Humble（Ubuntu 22.04）：
[ROS 2 Humble installation instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)

ROS 2 Jazzy（Ubuntu 24.04）：
[ROS 2 Jazzy installation instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debians.html)

推荐安装 Desktop-Full（ROS 1）/ Desktop（ROS 2）版本。

### 1.3 安装依赖

  * Asio（ROS 1 / ROS 2 都需要）：

```shell
sudo apt install libasio-dev
```

  * ROS 2 的编译工具 colcon：

```shell
sudo apt install python3-colcon-common-extensions
```

  * 录制工具所需的 Python 包（`rclpy` 随 ROS 2 一起安装，仅 ROS 2 版本工具需要）：

```shell
pip3 install numpy pyyaml
```

### 1.4 连接雷达与主机网络配置

雷达出厂/常见配置是把数据固定发往 `192.168.100.150`：

| 数据 | 源 | 目的 |
| ---- | -- | ---- |
| 点云 | `192.168.100.200:56300` | `192.168.100.150:56301` |
| IMU | `192.168.100.200:56400` | `192.168.100.150:56401` |

因此接雷达的网卡要配置成 `192.168.100.150/24`。另外，部分固件把**目的 MAC 写死**（例如 `11:22:33:44:55:66`），当它与网卡自身 MAC 不一致时，数据包会在二层被直接丢弃——现象是“网口灯亮、链路 up，但 `rx_packets` 一直是 0”，驱动自然收不到任何数据。

仓库提供了配置脚本（`sudo` 运行）：

```shell
sudo bash tool/setup_lidar_net.sh <网卡名> 192.168.100.150
# 不指定网卡名时会自动挑选一个 up 且不承载默认路由的接口
```

脚本会：设置静态 IP → 尝试把网卡 MAC 改成雷达期望值（改不了则自动打开混杂模式）→ 做 3 秒收包自检。

验证网络是否通：

```shell
sudo tcpdump -i <网卡名> -nn udp port 56300
# 看到数据包表示雷达流量已到达网卡；建议检查防火墙规则是否放行 UDP 接收端口 56301（点云）和 56401（IMU），随后检查驱动话题输出
```

以上是运行时配置，重启后失效。需要长期生效请用 NetworkManager / systemd-networkd 固化静态 IP，并把 `ip link set <网卡名> promisc on` 加入开机脚本。

### 1.5 修改雷达 IP

独立工具 `tool/set_skylandx_lidar_ip/` 可修改雷达的 IP 地址、子网掩码和网关，并将配置保存到设备。运行前请确保主机与目标雷达接入同一网络，并在 `config/param.yaml` 的 `host_ip` 中配置主机所连接网卡的地址。

编辑 `tool/set_skylandx_lidar_ip/config.yaml`：

```yaml
target_lidar_ip: 192.168.100.200 # 雷达当前地址；留空则自动发现一台雷达
new_lidar_ip: 192.168.100.201
netmask: 255.255.255.0
gateway: 192.168.100.1
```

然后运行：

```shell
bash tool/set_skylandx_lidar_ip/run.sh
```

脚本会使用 CMake 编译并启动工具。如需指定本次操作使用的主机网卡地址，可设置 `HOST_IP`：

```shell
HOST_IP=192.168.100.150 bash tool/set_skylandx_lidar_ip/run.sh
```

`target_lidar_ip` 留空时，工具会自动发现一台雷达，并将其当前地址写回 `config.yaml`；网络中有多台雷达时，请填写目标雷达当前地址。工具收到设备确认并成功保存后会报告成功。新网络配置需重启雷达后生效，之后还需按需更新主机网络和驱动的 `host_ip`。

### 控制工具选择

两种工具提供相同的 29 项通用查询和 4 个通用可写字段，并支持独立的单双线切换命令。

| 项目 | C++ 工具 | Python 工具 |
|---|---|---|
| 目录 | `tool/skylandx_control_cpp` | `tool/skylandx_control_python` |
| 依赖 | C++17、CMake、yaml-cpp | Python 3.8+ 标准库 |
| 配置方式 | YAML命令名与参数 | JSON连接配置、命令行参数 |
| 通用参数设置流程 | 分别调用配置、Save 和查询 | 自动查询、配置、Save、读回比较 |
| 结果校验 | ACK及查询字段校验 | ACK校验及设置前后值、设备身份核对 |
| 接收地址 | IP与端口同时填写，末两字节为0 | IP或端口可单独填写，其余字节沿用原值 |

### 1.6 C++ 控制工具

[SkylandX C++工具](tool/skylandx_control_cpp/README.zh-CN.md) 提供29项参数查询、状态/点云/IMU接收地址配置、IMU使能和Save。配置字段见YAML旁注，每次设置一个Key，随后保存和读回。

```sh
bash tool/skylandx_control_cpp/run.sh --list
bash tool/skylandx_control_cpp/run.sh --list-parameters
bash tool/skylandx_control_cpp/run.sh --command query_network
```

### 1.7 Python 参数配置工具

[SkylandX Python工具](tool/skylandx_control_python/README.zh-CN.md) 使用Python 3.8+标准库，提供相同的29项查询和4个可写字段，配置自动执行“查询 → 设置 → Save → 读回核对”。

```sh
bash tool/skylandx_control_python/run.sh list
bash tool/skylandx_control_python/run.sh query
bash tool/skylandx_control_python/run.sh --dry-run set-imu off
```

单双线模式由两个出光通道开关决定。C++ 工具提供 `query_line_mode`、`set_single_line_0`、`set_single_line_1` 和 `set_dual_line`。Python 工具提供 `query-line-mode` 和 `set-line-mode`。两个工具都会在保存和执行后读回核对。

在相应工具的config.yaml或config.json中填写主机网卡IP和雷达IP。接收地址描述数据接收端，雷达自身IP为只读字段。各命令、组合顺序和返回码见工具README。

## 2. 编译与运行（ROS 2：Foxy / Humble / Jazzy）

### 2.1 克隆源码

```shell
git clone https://github.com/SCUT-RobotIC/Skylandx_ros_driver.git ~/ws/src/skylandx_ros_driver
```

  **注意:**

  ROS 2 包位于仓库根目录,包名为全小写的 `skylandx_ros_driver`(GitHub 仓库名仍为 `Skylandx_ros_driver`)。请务必将源码克隆到 `[工作空间]/src/` 目录下(如上所示),否则 colcon 将无法找到该包。

### 2.2 编译

```shell
cd ~/ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select skylandx_ros_driver --symlink-install
```

  **注意:**

  Foxy 用 `foxy`、Humble 用 `humble`、Jazzy 用 `jazzy`，替换上面 `source` 命令中的发行版名即可。
  ROS 2 Foxy 与 Ubuntu 20.04 组合下不需要额外升级 GCC 或 asio，驱动使用 C++17 编写。

### 2.3 运行

先将 `config/param.yaml` 中的 `host_ip` 修改为与雷达相连网卡的 IP(见 5.1),然后:

```shell
source ~/ws/install/setup.bash
ros2 launch skylandx_ros_driver skylandx_ros_driver.launch.py
```

或直接指定参数文件运行节点:

```shell
ros2 run skylandx_ros_driver skylandx_ros_driver_node --ros-args \
  --params-file ~/ws/src/skylandx_ros_driver/config/param.yaml
```

## 3. 编译与运行（ROS 1：Noetic）

### 3.1 目录说明

ROS 1 包位于仓库的 `ros1/` 子目录，包名同样为 `skylandx_ros_driver`。它与 ROS 2 版本**共用同一套 UDP 协议实现**（`skylandx_ros_driver.cpp` / `skylandx_ros_driver.h`），只有节点层（话题发布、参数读取、定时器）用 roscpp 重写。

由于 catkin 不支持“混合工作空间”（同一 `src/` 下同时存在 catkin 包与 ament 包会直接报错
*“This workspace contains non-catkin packages…”*），**不要把整个仓库直接放进 catkin 工作空间的 `src/`**，只放 `ros1/` 目录即可。

### 3.2 编译

```shell
# 1) 克隆仓库到任意位置（不要放在 catkin_ws/src 里）
git clone https://github.com/SCUT-RobotIC/Skylandx_ros_driver.git ~/skylandx_ros_driver

# 2) 只把 ros1 子目录链接（或复制）进 catkin 工作空间
mkdir -p ~/catkin_ws/src
ln -s ~/skylandx_ros_driver/ros1 ~/catkin_ws/src/skylandx_ros_driver
#   也可以直接复制：cp -r ~/skylandx_ros_driver/ros1 ~/catkin_ws/src/skylandx_ros_driver

# 3) 编译
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make
```

`ros1/` 是自包含的 catkin 包（内含一份与 ROS 2 版本一致的 `skylandx_ros_driver.cpp` / `skylandx_ros_driver.h`），因此也可以单独复制到其他机器使用。

### 3.3 运行

```shell
source ~/catkin_ws/devel/setup.bash
roslaunch skylandx_ros_driver skylandx_ros_driver.launch host_ip:=192.168.100.150
```

`launch` 文件会把 `ros1/config/param.yaml` 加载到节点的私有命名空间，并用 `host_ip` / `lidar_topic` / `imu_topic` 三个 arg 覆盖其中对应项。

也可以直接用 `rosrun` 传私有参数：

```shell
rosrun skylandx_ros_driver skylandx_ros_driver_node _host_ip:=192.168.100.150 _lidar_topic:=/skylandx/lidar
```

### 3.4 ROS 1 参数差异

参数名与 ROS 2 版本完全一致（见 5.1），区别只是：

  * ROS 1 使用 `ros1/config/param.yaml`（扁平 YAML，作为节点私有参数加载）；
  * ROS 2 使用 `config/param.yaml`（`/**/ros__parameters` 结构，通过 `--params-file` 加载）。

## 4. 发布的话题

> 驱动的对外接口与雷达型号无关：话题、节点名统一使用 `skylandx` 命名空间，不含型号字样；本驱动不提供 service。

| 话题               | 类型                       | 频率     | 说明                                      |
| ------------------ | -------------------------- | -------- | ----------------------------------------- |
| `/skylandx/lidar`  | `sensor_msgs/PointCloud2`  | 10 Hz    | 点云,字段 x/y/z/intensity/timestamp      |
| `/skylandx/imu`    | `sensor_msgs/Imu`          | ~200 Hz  | 原始 IMU 数据                             |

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

  * RoboLidar V65：**x: 18.90 mm, y: 24.64 mm, z: -53.5 mm**（参考值）。
  * RoboLidar V90：请以该型号手册或出厂标定为准。

  在需要 IMU 与激光严格对齐的场景中,请务必在系统中补偿该偏移。

## 5. 配置说明

### 5.1 驱动参数

所有参数均在 `config/param.yaml` 中定义（ROS 1 版本对应 `ros1/config/param.yaml`，参数名完全相同）:

| 参数                          | 说明                                                   | 默认值               |
| ----------------------------- | ------------------------------------------------------ | -------------------- |
| `lidar_topic`                 | 点云话题名                                             | `/skylandx/lidar`    |
| `lidar_frame`                 | 点云坐标系                                             | `skylandx_frame`          |
| `imu_topic`                   | IMU 话题名                                             | `/skylandx/imu`      |
| `imu_frame`                   | IMU 坐标系                                             | `imu_frame`          |
| `lidar_publish_time_interval` | 点云发布周期,单位:s                                   | `0.1`                |
| `host_ip`                     | **与雷达相连网卡的主机 IP**                            | `192.168.100.150`    |
| `is_topic_name_with_lidar_ip` | 话题名是否附加雷达 IP 后缀(多雷达)                    | `false`              |

### 5.2 雷达 IP 自动检测

驱动通过数据包的源地址识别雷达 IP,因此无需预先配置雷达 IP:

1. 驱动启动时,将两个 UDP socket 绑定到 `host_ip`(主机自己的 IP)的以下端口:

   * 点云端口:**56301**
   * IMU 端口:**56401**

2. 雷达上电后,会从自身的 IP、以固定源端口持续向主机发送 UDP 数据:

   * 点云数据:源端口 **56300**
   * IMU 数据:源端口 **56400**

3. 驱动使用 `async_receive_from` 接收数据包,同时获取数据包的 `sender_endpoint`(源 IP + 源端口)。只有源端口为 56300 / 56400 的数据包才会被处理,从而过滤掉无关流量。

4. 驱动将 `sender_endpoint.address()`(即数据包的源 IP,也就是雷达的 IP)作为雷达 IP 传入回调。也就是说,**驱动不需要预先知道雷达 IP,收到的第一帧数据即可自动识别**。

5. 多雷达支持:节点以雷达 IP 为 key 维护一个 `unordered_map`,每台雷达对应一个独立的发布者。若开启 `is_topic_name_with_lidar_ip`,话题名会自动附加 `_ip1_ip2_ip3_ip4` 后缀(如 `/skylandx/lidar_192_168_100_100`),以区分多台雷达的数据。

### 5.3 多雷达模式

在同一主机上连接多台雷达时:

1. 确保每台雷达都能访问 `host_ip`,且主机到每台雷达均有路由。
2. 在 `config/param.yaml` 中设置 `is_topic_name_with_lidar_ip: true`。
3. 通过带有对应 IP 后缀的话题读取各雷达的数据。

## 6. 数据录制与回放

`record_tool.sh` 是覆盖录制与回放的交互式工具,需要时会自动启动驱动。

> **注意：`record_tool.sh` 目前只支持 ROS 2**（依赖 `rclpy` 与 `ros2 bag`）。
> ROS 1 下请直接用 `rosbag record -O skylandx.bag /skylandx/lidar /skylandx/imu` 录制，
> `rosbag play skylandx.bag` 回放。

```shell
cd ~/ws/src/skylandx_ros_driver
./record_tool.sh
```

### 6.1 主菜单

```text
 1) 数据录制(IMU CSV / 点云 rosbag)
 2) rosbag 一键播放(离线回放验证)
 3) 启动雷达驱动(后台运行)
 0) 退出
```

录制数据统一保存在 `record/` 目录(已被 `.gitignore` 忽略)。

### 6.2 数据录制

进入录制菜单时自动检测雷达驱动,未运行则自动拉起(日志见 `/tmp/skylandx_ros_driver_auto.log`)。支持:

  * **仅 IMU** → CSV 文件,自动识别姿态并写入文件头;
  * **仅点云** → rosbag;
  * **点云 + IMU** → rosbag;
  * **姿态标记** → 录制 rosbag 时可选标记设备摆放姿态(正放/侧放/倒放),写入 bag 目录的 `pose_info.yaml`,也可事后补标记。

### 6.3 rosbag 回放

回放 `record/` 中的 rosbag,用于离线验证:

  * 话题选择:全部 / 仅 IMU / 仅点云;
  * 倍速播放(0.5×、2.0× 等)与循环播放;
  * 驱动运行时自动将话题重映射到 `/skylandx/bag/*`,与实时数据并存且互不干扰。

### 6.4 工具脚本

| 脚本                                       | 说明                                               |
| ------------------------------------------ | -------------------------------------------------- |
| `record_imu_csv.py`                        | 录制 IMU 到 CSV,自动识别并标记姿态                |
| `detect_pose_live.py` / `mark_bag_pose.py` | 实时识别姿态 / 为 rosbag 补写或查询姿态标记        |
| `pose_utils.py`                            | 姿态识别公共函数                                   |
| `bag_utils.py`                             | rosbag2 读取(纯 sqlite3 + CDR 解析,无额外依赖)    |

## 7. 常见问题

### 7.1 RViz 中没有点云显示

检查 RViz "Global Options" 面板中的 "Fixed Frame" 是否设置为 `skylandx_frame`(或 `lidar_frame` 的值),并确认已添加订阅 `/skylandx/lidar` 的 `PointCloud2` 显示项。

### 7.2 收不到雷达数据

  * 确认 `host_ip` 是与雷达相连网卡的 IP,而不是 `127.0.0.1`;
  * 确认主机与雷达处于同一网段;
  * 检查防火墙是否拦截了 UDP 端口 56301(点云)与 56401(IMU)。

### 7.3 多台雷达的数据混在同一话题

在 `config/param.yaml` 中设置 `is_topic_name_with_lidar_ip: true`。此后每台雷达分别发布到带 `_ip1_ip2_ip3_ip4` 后缀的话题,例如 `/skylandx/lidar_192_168_100_100`。

### 7.4 `record_tool.sh` 提示未找到 ROS2 环境

运行脚本前先 source ROS2 环境,或确认 ROS2 安装在 `/opt/ros/humble`、`/opt/ros/jazzy`、`/opt/ros/rolling` 之一。

### 7.5 这个雷达的扫描条纹是什么形状的?

扫描条纹是竖直的。部分 SLAM 算法默认假设水平扫描线或特定的点云分布,使用前可能需要针对这种竖直条纹做适配。

### 7.6 ROS 1 编译报 `This workspace contains non-catkin packages`

catkin 不支持混合工作空间。说明整个仓库（含根目录的 ROS 2 ament 包）被放进了 `catkin_ws/src`。请只把 `ros1/` 目录放进 catkin 工作空间：

```shell
ln -s ~/skylandx_ros_driver/ros1 ~/catkin_ws/src/skylandx_ros_driver
```

### 7.7 节点启动即退出 / 报 `bind: Cannot assign requested address`

`host_ip` 必须是主机真实存在、且与雷达同网卡的 IP；填成 `127.0.0.1` 或未配置的地址时，UDP socket 绑定会失败。用 `ip addr` 确认网卡地址后再修改 `ros1/config/param.yaml` / `config/param.yaml`，或通过 `roslaunch ... host_ip:=...`、`--ros-args -p host_ip:=...` 覆盖。

两个版本都会打印带上下文的 FATAL 日志并以非零码退出（不再直接 terminate / core dump），例如：

```text
[FATAL] ... failed to start skylandx driver: bind: Cannot assign requested address
            | host_ip='192.168.100.150' must be an address of a local network interface (check `ip addr`)
```

### 7.8 同时装了 Noetic 的机器上，ROS 2 版本运行时报 `undefined symbol ... class_loader`

原因不在驱动，而在**构建时的终端环境**：如果编译 Foxy 版本的终端里还 source 着 Noetic，colcon 会把 `/opt/ros/noetic` 作为 chained prefix 写进 `install/setup.bash`。运行时 ROS 1 的 `libclass_loader.so` 会先被加载，而它没有 ROS 2 需要的 `ClassLoader::getLibraryPath`，于是启动即报符号错误。

解决：新开一个终端，只 `source /opt/ros/foxy/setup.bash` 后重新 `colcon build`（可先 `rm -rf build install`）。检查方法：

```shell
grep noetic install/setup.bash   # 应该没有任何输出
```

同理，ROS 1 的 `catkin_make` 也应在只 source Noetic 的终端里进行。

## 附录：目录结构

```text
skylandx_ros_driver/
├── CMakeLists.txt              # ROS 2 (ament) 构建脚本
├── package.xml                 # ROS 2 包描述
├── README.md                   # 英文 README(GitHub 默认显示)
├── README.zh-CN.md             # 中文 README
├── record_tool.sh              # 交互式录制 / 回放工具(ROS 2)
├── config/
│   └── param.yaml              # ROS 2 驱动参数
├── launch/
│   └── skylandx_ros_driver.launch.py    # ROS 2 launch 文件
├── src/
│   ├── skylandx_ros_driver.cpp/.h       # UDP 通信与协议解析(两个版本共用同一套实现)
│   └── skylandx_ros_driver_node.cpp/.h  # ROS 2 节点与数据发布
├── ros1/                       # ROS 1 (catkin) 包,自包含
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── config/param.yaml       # ROS 1 驱动参数
│   ├── launch/skylandx_ros_driver.launch
│   └── src/
│       ├── skylandx_ros_driver.cpp/.h   # 与上面一致的 UDP 实现副本
│       └── skylandx_ros_driver_node.cpp # ROS 1 节点
└── tool/                       # 辅助脚本
    ├── setup_lidar_net.sh      # 配置主机网卡以接收雷达数据
    ├── set_skylandx_lidar_ip/  # 独立的雷达 IP 配置工具
    ├── skylandx_control_cpp/ # 独立 UDP 消息工具及 YAML 命令配置
    ├── skylandx_control_python/ # 参数配置、自动 Save 和读回（Python 3）
    └── *.py                    # 录制 / 回放辅助脚本
```

## 8. 数据集与 Benchmark

我们提供数据集及同场景 LiDAR 惯性 SLAM benchmark。序列 `03`、`04` 由 RoboLidar V65 录制，完整实验说明见 benchmark。

- 数据集：<https://drive.google.com/drive/folders/1mxZHNM4_NCcRS3kTVd6HRsK5EZY6UiQu?usp=sharing>
- Benchmark 仓库：<https://github.com/jimaoo0222/slam_benchmark_v02>
- Benchmark 网站：<https://jimaoo0222.github.io/slam_benchmark_v02/>

## 9. 许可证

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
