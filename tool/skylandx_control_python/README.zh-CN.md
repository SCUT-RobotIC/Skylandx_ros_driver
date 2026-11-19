# SkylandX Python 控制工具

[English](README.md)

使用 Python 3.8+ 标准库，通过 UDP 查询和配置雷达参数。配置命令自动执行 Save 与读回核对，输出 JSON。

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

[另一工具说明](../skylandx_control_cpp/README.zh-CN.md)。

## 连接配置

在 `config.json` 中填写主机网卡地址和雷达地址。以下为示例地址，请替换为部署网络中的地址：

```json
{
  "host_ip": "192.0.2.10",
  "target_ip": "192.0.2.20",
  "command_port": 56100,
  "local_port": 56001,
  "timeout_seconds": 1.5
}
```

| 字段 | 含义 |
|---|---|
| `host_ip` | 连接雷达的主机网卡 IPv4 地址 |
| `target_ip` | 雷达 IPv4 地址 |
| `command_port` | 雷达控制端口 |
| `local_port` | 主机控制端口 |
| `timeout_seconds` | 单次请求超时，单位秒 |

全局选项放在子命令之前。`--host`、`--target`、`--command-port`、`--local-port`、`--timeout` 可覆盖配置文件中的值：

```sh
bash tool/skylandx_control_python/run.sh --host 192.0.2.10 --target 192.0.2.20 query
bash tool/skylandx_control_python/run.sh --config /path/to/config.json query
```

脚本支持从任意工作目录调用；默认配置文件位于工具目录，显式指定的相对路径按调用目录解析。

## 命令

在仓库根目录运行：

```sh
bash tool/skylandx_control_python/run.sh --help
bash tool/skylandx_control_python/run.sh list
bash tool/skylandx_control_python/run.sh query
bash tool/skylandx_control_python/run.sh info
```

| 子命令 | 功能 | 命令 / Key |
|---|---|---|
| `query` | 查询参数，默认 `network` 分组 | `0x0101` |
| `info` | 查询序列号、版本、MAC 和状态 | `0x0101` |
| `set-receiver state` | 设置状态接收地址 | `0x0100` / `0x0005` |
| `set-receiver pointcloud` | 设置点云接收地址 | `0x0100` / `0x0006` |
| `set-receiver imu` | 设置 IMU 接收地址 | `0x0100` / `0x0007` |
| `set-imu on/off` | 设置 IMU 使能，1 为开启、0 为关闭 | `0x0100` / `0x001C` |
| `save` | 保存配置 | `0x0210` |
| `query-line-mode` | 读取两个出光通道 | 顶部参数 0 |
| `set-line-mode` | 设置两个通道，保存、执行并读回 | 顶部参数 0 |
| `list` | 列出命令、参数及读写属性 | 离线操作 |

工具包含 29 个查询字段和 4 个可写字段。Key `0x0004` 表示雷达 IP、掩码和网关，读写属性为只读；Key `0x0005/6/7` 表示数据接收端地址。

## 单双线切换

在连接配置中填写主机和雷达 IP。出光命令使用本机 UDP 56101，可在子命令前传入 `--local-port 56101`，或在连接配置中设置端口。查询会暂时开启上行光通信，读取两个开关后关闭。设置时两路都用 `on` 或 `off` 明确填写。单线只开启一个通道，双线开启两个通道。

```sh
bash tool/skylandx_control_python/run.sh --local-port 56101 query-line-mode
bash tool/skylandx_control_python/run.sh --local-port 56101 --dry-run set-line-mode --channel0 off --channel1 on
bash tool/skylandx_control_python/run.sh --local-port 56101 set-line-mode --channel0 off --channel1 on
```

工具只修改顶部参数 0 的 bit 6 和 bit 7，写入并保存第 0 块，执行后读回并关闭上行光通信。Save 的超时下限为 10 秒。JSON 提供 `before`、`requested` 和 `readback`，读回匹配且通信关闭后才报告 `saved_and_read_back`。若失败，工具会标明失败步骤，并在通信可能已经开启时尝试关闭。

做临时写入测试前，先查询并记录两路基线。测试结束后，用 `set-line-mode` 传回两个原值，再核对 `readback`。读回确认配置值，实际出光和点云效果以设备观察为准。

顶部参数 ACK 同时校验外层 CRC 和内层字节和，兼容实测固件在外层重复计入末字节、内层少计一字节的方式。无内层帧的短错误应答通过外层 CRC 校验后报告失败。

## 查询参数

```sh
bash tool/skylandx_control_python/run.sh query --keys network
bash tool/skylandx_control_python/run.sh query --keys control
bash tool/skylandx_control_python/run.sh query --keys status
bash tool/skylandx_control_python/run.sh query --keys all
bash tool/skylandx_control_python/run.sh query --keys device_network,imu_enabled,0x8000
```

`network` 包含网络配置和 IMU 使能，`control` 包含 14 项控制字段，`status` 包含 15 项身份和状态字段。`--keys` 接受逗号分隔的参数名、十进制 Key 或十六进制 Key，名称与读写属性通过 `list` 查看。

结果以 JSON 输出。IP、端口和 MAC 采用对应格式，版本、温度和时间字段保留协议原始字节或整数。

## 设置参数

接收地址命令支持 `--ip` 和 `--port`，至少填写一项；其余字节沿用查询值：

```sh
bash tool/skylandx_control_python/run.sh set-receiver pointcloud --ip 192.0.2.10 --port 56301
bash tool/skylandx_control_python/run.sh set-receiver imu --port 56401
bash tool/skylandx_control_python/run.sh set-receiver state --ip 192.0.2.10 --port 56201
bash tool/skylandx_control_python/run.sh set-imu off
bash tool/skylandx_control_python/run.sh set-imu on
bash tool/skylandx_control_python/run.sh save
```

`set-*` 命令的发送顺序为：

```text
查询参数与序列号 → 配置单个字段 → Save → 读回参数与序列号
0x0101         → 0x0100        → 0x0210 → 0x0101
```

配置请求发出后，下一条请求为 Save。配置请求执行一次；各步骤的返回码和读回比较结果包含在 JSON 中。成功状态为 `saved_and_read_back`，单独保存成功状态为 `acknowledged`，执行失败状态为 `failed`。

## 报文预览与退出码

```sh
bash tool/skylandx_control_python/run.sh --dry-run set-imu off
bash tool/skylandx_control_python/run.sh --dry-run set-receiver pointcloud --port 56301
```

`--dry-run` 输出离线执行计划。接收地址的完整配置值在执行时由查询结果与指定字段合并生成。

| 退出码 | 含义 |
|---|---|
| 0 | 执行成功或离线操作成功 |
| 2 | 命令行用法错误 |
| 3 | 配置、网络、设备响应或读回核对失败 |
| 130 | 执行中断 |

响应校验包括来源地址、端口、序号、角色、长度、CRC16 和 CRC32；查询响应还校验 Key、数量及参数长度。

## 测试

```sh
python3 -B -m unittest discover -s tool/skylandx_control_python/tests -v
```

测试使用合成报文与回环 UDP 服务，覆盖协议校验、保存流程、读回比较、错误处理和接收地址字段合并。

## 每条命令的参数

全局参数置于子命令前：`--config PATH`、`--host IPv4`、`--target IPv4`、`--command-port 1..65535`、`--local-port 1..65535`、`--timeout (0,60]秒`、`--dry-run`、`--help`。

| 子命令 | 参数 | 默认值 / 选项 |
|---|---|---|
| `query` | `--keys` | network (default) / control / status / all / comma-separated names or keys |
| `info` | `—` | status group |
| `set-receiver` | `stream; --ip IPv4; --port 1..65535` | stream: state / pointcloud / imu; --ip or --port required |
| `set-imu` | `state` | on / off (required) |
| `save` | `—` | — |
| `query-line-mode` | `—` | — |
| `set-line-mode` | `--channel0`、`--channel1` | 两个通道都必填，各用 `on/off` |
| `list` | `—` | — |

### 全部查询字段

| 参数名 | Key | 字节数 | 访问 |
|---|---|---:|---|
| `scan_pattern` | `0x0001` | 1 | 只读 |
| `device_network` | `0x0004` | 12 | 只读 |
| `state_receiver` | `0x0005` | 8 | 读写 |
| `pointcloud_receiver` | `0x0006` | 8 | 读写 |
| `imu_receiver` | `0x0007` | 8 | 读写 |
| `installation` | `0x0012` | 24 | 只读 |
| `fov_region_0` | `0x0015` | 20 | 只读 |
| `fov_region_1` | `0x0016` | 20 | 只读 |
| `fov_enabled` | `0x0017` | 1 | 只读 |
| `detect_mode` | `0x0018` | 1 | 只读 |
| `function_io` | `0x0019` | 4 | 只读 |
| `work_mode` | `0x001A` | 1 | 只读 |
| `imu_enabled` | `0x001C` | 1 | 读写 |
| `serial_number` | `0x8000` | 16 | 只读 |
| `application_version` | `0x8002` | 4 | 只读 |
| `loader_version` | `0x8003` | 4 | 只读 |
| `hardware_version` | `0x8004` | 4 | 只读 |
| `mac_address` | `0x8005` | 6 | 只读 |
| `current_work_state` | `0x8006` | 1 | 只读 |
| `core_temperature_raw` | `0x8007` | 4 | 只读 |
| `power_up_count` | `0x8008` | 4 | 只读 |
| `local_time_raw` | `0x8009` | 8 | 只读 |
| `last_sync_time_raw` | `0x800A` | 8 | 只读 |
| `time_offset_raw` | `0x800B` | 8 | 只读 |
| `time_sync_type` | `0x800C` | 1 | 只读 |
| `diagnostic_status` | `0x800E` | 2 | 只读 |
| `firmware_type` | `0x8010` | 1 | 只读 |
| `diagnostic_codes` | `0x8011` | 32 | 只读 |

## 组合方式

查询可合并多个 Key：

```sh
bash tool/skylandx_control_python/run.sh query --keys device_network,imu_enabled,0x8000
```

`set-receiver` 可同时指定 IP 和端口，它们属于同一个 Key。每个 Python 设置命令配置一个 Key，并自动 Save、读回；多个设置按命令顺序执行，各自完成保存流程：

```sh
set -e
bash tool/skylandx_control_python/run.sh set-receiver imu --ip 192.0.2.10 --port 56401
bash tool/skylandx_control_python/run.sh set-imu on
```

两个工具均采用单 Key 配置，多个设置按上述顺序组合。`config.json` 只保存连接设置，YAML 工具读取 `config.yaml`。

## 返回码与 ACK


返回码属于单次请求，通过控制头的 `cmd_id` 和 `seq_num` 与请求关联。`ret_code` 使用通用状态值，响应体的结构和附加字段按命令解释，以下多字节整数均为小端序。

| 命令 | ACK 响应体布局 | 判断 |
|---|---|---|
| `0x0100` 配置 | `ret_code:u8 + error_key:u16` | 两者为 0 表示成功；`error_key` 标识出错的参数 Key |
| `0x0101` 查询 | `ret_code:u8 + key_count:u16 + KeyValue[]` | `ret_code=0` 后解析参数列表 |
| `0x0210` Save | `ret_code:u8` | `ret_code=0` 表示本次保存请求成功 |

常见 `ret_code`：`0x00` 成功、`0x01` 执行失败、`0x20` 参数不支持。工具可能打印十进制，例如 `32` 就是 `0x20`。其他值按设备命令定义解释。

例如，配置 ACK 的命令体 `20 02 00` 表示 `ret_code=0x20`、`error_key=0x0002`；Save ACK `00` 表示这一次 Save 成功。这是两个独立结果，Save 的返回码不覆盖前面的配置返回码。


设备 `ret_code` 与进程退出码是两层结果。Python 的配置和 Save ACK 均成功，但读回值不匹配时，进程仍退出 3，JSON 的 `errors` 包含 `readback_mismatch`。JSON 的 `status/errors` 是工具执行状态，不是设备返回码。

设备的 `0x0102` 状态主动推送已取得抓包证据；它不是主机发送命令。
