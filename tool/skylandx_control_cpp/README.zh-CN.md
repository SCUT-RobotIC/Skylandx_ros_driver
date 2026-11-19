# SkylandX C++ 控制工具

[English](README.md)

通过 YAML 定义参数查询、数据接收地址配置、IMU 使能和 Save。依赖 C++17、CMake、yaml-cpp。

## 与另一工具的区别

两种工具提供相同的 29 项通用查询和 4 个通用可写字段。单双线切换通过独立命令完成。

| 项目 | C++ 工具 | Python 工具 |
|---|---|---|
| 目录 | `tool/skylandx_control_cpp` | `tool/skylandx_control_python` |
| 依赖 | C++17、CMake、yaml-cpp | Python 3.8+ 标准库 |
| 配置方式 | YAML命令名与参数 | JSON连接配置、命令行参数 |
| 通用参数设置流程 | 分别调用配置、Save 和查询 | 自动查询、配置、Save、读回比较 |
| 结果校验 | ACK及查询字段校验 | ACK校验及设置前后值、设备身份核对 |
| 接收地址 | IP与端口同时填写，末两字节为0 | IP或端口可单独填写，其余字节沿用原值 |

[另一工具说明](../skylandx_control_python/README.zh-CN.md)。

## 构建与连接配置

```sh
sudo apt install build-essential cmake libyaml-cpp-dev
bash tool/skylandx_control_cpp/run.sh --help
bash tool/skylandx_control_cpp/run.sh --list
bash tool/skylandx_control_cpp/run.sh --list-parameters
```

在 `config.yaml` 的 `connection` 中填写主机网卡地址 `host_ip` 和雷达地址 `target_ip`。`command_port` 默认56100，`local_port` 默认56001，端口范围1–65535；`timeout_ms` 默认1500，范围1–60000毫秒。`--config PATH` 指定其他配置文件。

## 命令名与参数

`--command NAME` 选择 YAML 中的一个命令；名称可自定义，`type` 决定编码。

| 命令名 | type | 参数与可选项 |
|---|---|---|
| `query_network` | `query` | 网络配置与IMU使能Key列表 |
| `query_all` | `query` | `keys: all`，29项 |
| `query_control` | `query` | `keys: control`，14项 |
| `query_status` | `query` | `keys: status`，15项 |
| `set_state_receiver` | `set_network` | `state: {ip: IPv4, host_port: 1..65535}` |
| `set_pointcloud_receiver` | `set_network` | `pointcloud: {ip: IPv4, host_port: 1..65535}` |
| `set_imu_receiver` | `set_network` | `imu: {ip: IPv4, host_port: 1..65535}` |
| `imu_on` | `set_imu_send` | `enabled: true`，编码1 |
| `imu_off` | `set_imu_send` | `enabled: false`，编码0 |
| `set_parameters` | `set_parameters` | `parameters`包含下表一个可写字段 |
| `save` | `save` | 空请求体 |
| `query_line_mode` | `query_line_mode` | 读取两个出光通道 |
| `set_single_line_0` | `set_line_mode` | `channel0: true`，`channel1: false` |
| `set_single_line_1` | `set_line_mode` | `channel0: false`，`channel1: true` |
| `set_dual_line` | `set_line_mode` | `channel0: true`，`channel1: true` |

查询命令使用 `0x0101`；配置命令使用 `0x0100`；保存命令使用 `0x0210`。`query.keys` 接受 `all/control/status` 或参数名/数值Key列表。接收地址编码为IPv4四字节、主机端口u16、末尾两字节0。修改接收端地址不改变雷达自身IP。

### 单双线切换

在 YAML 中填写主机和雷达 IP。出光命令默认绑定本机 UDP 56101，可在命令内用 `local_port` 覆盖。查询会暂时开启上行光通信，读取两个开关后关闭。设置须明确填写 `channel0` 和 `channel1`。单线只开启一个通道，双线开启两个通道。

```sh
bash tool/skylandx_control_cpp/run.sh --command query_line_mode
bash tool/skylandx_control_cpp/run.sh --command set_single_line_1 --dry-run
bash tool/skylandx_control_cpp/run.sh --command set_single_line_1
```

工具读取顶部参数 0，仅修改 bit 6 和 bit 7，再写入并保存第 0 块，执行后读回并关闭上行光通信。Save 的超时下限为 10 秒。两个开关读回匹配且通信已关闭时报告 `saved_and_read_back`。若失败，工具会标明失败步骤，并在通信可能已经开启时尝试关闭。

做临时写入测试前，先查询并记录两路基线。测试结束后用对应的设置命令恢复基线，并核对 `readback`。如果基线为两路关闭，可定义两个值均为 `false` 的 `set_line_mode` 命令。读回确认配置值，实际出光和点云效果以设备观察为准。

顶部参数 ACK 同时校验外层 CRC 和内层字节和，兼容实测固件在外层重复计入末字节、内层少计一字节的方式。无内层帧的短错误应答通过外层 CRC 校验后报告失败。

### 可写字段

| parameters字段 | Key | 参数 |
|---|---|---|
| `state_receiver` | `0x0005` | `{ip: IPv4, host_port: 1..65535}` |
| `pointcloud_receiver` | `0x0006` | `{ip: IPv4, host_port: 1..65535}` |
| `imu_receiver` | `0x0007` | `{ip: IPv4, host_port: 1..65535}` |
| `imu_send` | `0x001C` | `true=1 / false=0` |

### 查询目录

| 参数名 | Key | 字节数 | 可写 |
|---|---|---:|---|
| `point_format` | `0x0000` | 1 | 否 |
| `scan_pattern` | `0x0001` | 1 | 否 |
| `lidar_network` | `0x0004` | 12 | 否 |
| `state_receiver` | `0x0005` | 8 | 是 |
| `pointcloud_receiver` | `0x0006` | 8 | 是 |
| `imu_receiver` | `0x0007` | 8 | 是 |
| `installation` | `0x0012` | 24 | 否 |
| `fov0` | `0x0015` | 20 | 否 |
| `fov1` | `0x0016` | 20 | 否 |
| `fov_enable` | `0x0017` | 1 | 否 |
| `detect_mode` | `0x0018` | 1 | 否 |
| `function_io` | `0x0019` | 4 | 否 |
| `work_mode` | `0x001a` | 1 | 否 |
| `imu_send` | `0x001c` | 1 | 是 |
| `serial_number` | `0x8000` | 16 | 否 |
| `firmware_version` | `0x8002` | 4 | 否 |
| `loader_version` | `0x8003` | 4 | 否 |
| `hardware_version` | `0x8004` | 4 | 否 |
| `mac_address` | `0x8005` | 6 | 否 |
| `current_work_state` | `0x8006` | 1 | 否 |
| `core_temperature` | `0x8007` | 4 | 否 |
| `power_up_count` | `0x8008` | 4 | 否 |
| `local_time` | `0x8009` | 8 | 否 |
| `last_sync_time` | `0x800a` | 8 | 否 |
| `time_offset` | `0x800b` | 8 | 否 |
| `time_sync_type` | `0x800c` | 1 | 否 |
| `diagnostic_status` | `0x800e` | 2 | 否 |
| `firmware_type` | `0x8010` | 1 | 否 |
| `health_codes` | `0x8011` | 32 | 否 |

## 命令组合与返回码

每个配置请求设置一个Key。多个设置按顺序组合，每次设置后执行Save与查询：

```sh
set -e
bash tool/skylandx_control_cpp/run.sh --command set_imu_receiver
bash tool/skylandx_control_cpp/run.sh --command save
bash tool/skylandx_control_cpp/run.sh --command query_network
bash tool/skylandx_control_cpp/run.sh --command imu_on
bash tool/skylandx_control_cpp/run.sh --command save
bash tool/skylandx_control_cpp/run.sh --command query_network
```

`--dry-run` 输出离线报文预览。每次请求的ACK通过命令ID和序号匹配，返回体多字节整数为小端：

| 命令 | ACK响应体 |
|---|---|
| 配置0x0100 | `ret_code:u8 + error_key:u16`，两者0为成功 |
| 查询0x0101 | `ret_code:u8 + key_count:u16 + KeyValue[]` |
| Save0x0210 | `ret_code:u8` |

常见返回码：0x00成功、0x01失败、0x20参数不支持（十进制32）。Save的返回码独立于配置返回码。`error_key`定位配置失败参数。进程退出码0为成功或离线操作成功，1为网络/响应错误，2为参数/配置错误。

## 测试

```sh
cmake -S tool/skylandx_control_cpp -B /tmp/skylandx-control-cpp-build -DBUILD_TESTING=ON
cmake --build /tmp/skylandx-control-cpp-build -j2
ctest --test-dir /tmp/skylandx-control-cpp-build --output-on-failure
```

设备的 `0x0102` 状态主动推送已取得抓包证据；它不是主机发送命令。
