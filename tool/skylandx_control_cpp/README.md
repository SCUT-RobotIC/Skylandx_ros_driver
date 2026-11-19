# SkylandX C++ control tool

[中文说明](README.zh-CN.md)

Define parameter queries, receiver destinations, IMU enable and Save in YAML. Requires C++17, CMake and yaml-cpp.

## Comparison with the other tool

Both tools provide the same 29 general query keys and four general writable fields. Dedicated commands handle single and dual line operation.

| Item | C++ tool | Python tool |
|---|---|---|
| Directory | `tool/skylandx_control_cpp` | `tool/skylandx_control_python` |
| Dependencies | C++17, CMake, yaml-cpp | Python 3.8+ standard library |
| Configuration | Named YAML commands and parameters | JSON connection settings and CLI arguments |
| General parameter writes | Invoke configuration, Save and query separately | Automatic query, configure, Save and readback comparison |
| Result checks | ACK and query-field validation | ACK, value readback and device identity validation |
| Receiver values | Supply IP and port; final two bytes are 0 | Change IP or port individually; preserve other bytes |

[Other tool documentation](../skylandx_control_python/README.md).

## Build and connection

```sh
sudo apt install build-essential cmake libyaml-cpp-dev
bash tool/skylandx_control_cpp/run.sh --help
bash tool/skylandx_control_cpp/run.sh --list
bash tool/skylandx_control_cpp/run.sh --list-parameters
```

Set `connection.host_ip` to the host interface and `target_ip` to the device address in `config.yaml`. `command_port` defaults to 56100, `local_port` to 56001 (range 1–65535); `timeout_ms` defaults to 1500 (range 1–60000ms). Use `--config PATH` for another file.

## Command names and arguments

`--command NAME` selects one YAML entry; custom names use the following types.

| Name | type | Arguments / choices |
|---|---|---|
| `query_network` | `query` | Network and IMU enable keys |
| `query_all` | `query` | `keys: all`, 29 fields |
| `query_control` | `query` | `keys: control`, 14 fields |
| `query_status` | `query` | `keys: status`, 15 fields |
| `set_state_receiver` | `set_network` | `state: {ip: IPv4, host_port: 1..65535}` |
| `set_pointcloud_receiver` | `set_network` | `pointcloud: {ip: IPv4, host_port: 1..65535}` |
| `set_imu_receiver` | `set_network` | `imu: {ip: IPv4, host_port: 1..65535}` |
| `imu_on` | `set_imu_send` | `enabled: true`,encoded 1 |
| `imu_off` | `set_imu_send` | `enabled: false`,encoded 0 |
| `set_parameters` | `set_parameters` | One writable field under `parameters` |
| `save` | `save` | Empty payload |
| `query_line_mode` | `query_line_mode` | Read both light channel switches |
| `set_single_line_0` | `set_line_mode` | `channel0: true`, `channel1: false` |
| `set_single_line_1` | `set_line_mode` | `channel0: false`, `channel1: true` |
| `set_dual_line` | `set_line_mode` | `channel0: true`, `channel1: true` |

Queries use `0x0101`, configuration uses `0x0100`, and Save uses `0x0210`. Query keys accept `all/control/status` or a list of names/numeric keys. Receivers encode IPv4, a little-endian u16 host port and two zero bytes. Receiver changes leave the device IP unchanged.

### Single and dual line operation

Set the host and device IPs in YAML. Light channel commands bind to local UDP port 56101 by default. Override it with `local_port` on the command if needed. Query temporarily opens the optical uplink, reads both switches and closes the uplink. Set both booleans explicitly. Turn on one channel for single line operation or both for dual line operation.

```sh
bash tool/skylandx_control_cpp/run.sh --command query_line_mode
bash tool/skylandx_control_cpp/run.sh --command set_single_line_1 --dry-run
bash tool/skylandx_control_cpp/run.sh --command set_single_line_1
```

The tool reads upper parameter 0, changes only bits 6 and 7, then writes and saves block 0. It applies the settings, reads the switches back and closes the uplink. Save has a timeout of at least 10 seconds. The tool reports `saved_and_read_back` after both switches match and the uplink closes. On failure it identifies the step and attempts to close an uplink that may have opened.

For temporary testing, query and record both switches first. Restore that baseline using the same setting workflow and check `readback`. For a baseline with both channels off, define a `set_line_mode` command with both booleans set to `false`. Observe the sensor to verify actual emission or point cloud changes.

Upper parameter ACKs are checked against both checksums. The tool also accepts firmware replies that count the final byte twice in the outer CRC and omit one byte from the inner sum. It validates the outer CRC of short error replies and reports them as failures.

### Writable fields

| parameters field | Key | Value |
|---|---|---|
| `state_receiver` | `0x0005` | `{ip: IPv4, host_port: 1..65535}` |
| `pointcloud_receiver` | `0x0006` | `{ip: IPv4, host_port: 1..65535}` |
| `imu_receiver` | `0x0007` | `{ip: IPv4, host_port: 1..65535}` |
| `imu_send` | `0x001C` | `true=1 / false=0` |

### Query catalog

| Name | Key | Bytes | Writable |
|---|---|---:|---|
| `point_format` | `0x0000` | 1 | false |
| `scan_pattern` | `0x0001` | 1 | false |
| `lidar_network` | `0x0004` | 12 | false |
| `state_receiver` | `0x0005` | 8 | true |
| `pointcloud_receiver` | `0x0006` | 8 | true |
| `imu_receiver` | `0x0007` | 8 | true |
| `installation` | `0x0012` | 24 | false |
| `fov0` | `0x0015` | 20 | false |
| `fov1` | `0x0016` | 20 | false |
| `fov_enable` | `0x0017` | 1 | false |
| `detect_mode` | `0x0018` | 1 | false |
| `function_io` | `0x0019` | 4 | false |
| `work_mode` | `0x001a` | 1 | false |
| `imu_send` | `0x001c` | 1 | true |
| `serial_number` | `0x8000` | 16 | false |
| `firmware_version` | `0x8002` | 4 | false |
| `loader_version` | `0x8003` | 4 | false |
| `hardware_version` | `0x8004` | 4 | false |
| `mac_address` | `0x8005` | 6 | false |
| `current_work_state` | `0x8006` | 1 | false |
| `core_temperature` | `0x8007` | 4 | false |
| `power_up_count` | `0x8008` | 4 | false |
| `local_time` | `0x8009` | 8 | false |
| `last_sync_time` | `0x800a` | 8 | false |
| `time_offset` | `0x800b` | 8 | false |
| `time_sync_type` | `0x800c` | 1 | false |
| `diagnostic_status` | `0x800e` | 2 | false |
| `firmware_type` | `0x8010` | 1 | false |
| `health_codes` | `0x8011` | 32 | false |

## Composition and return codes

Each configuration request writes one key. Sequence operations with Save and query after each write:

```sh
set -e
bash tool/skylandx_control_cpp/run.sh --command set_imu_receiver
bash tool/skylandx_control_cpp/run.sh --command save
bash tool/skylandx_control_cpp/run.sh --command query_network
bash tool/skylandx_control_cpp/run.sh --command imu_on
bash tool/skylandx_control_cpp/run.sh --command save
bash tool/skylandx_control_cpp/run.sh --command query_network
```

`--dry-run` prints an offline packet preview. ACKs match command ID and sequence. Multi-byte response fields are little endian:

| Command | ACK body |
|---|---|
| Configuration 0x0100 | `ret_code:u8 + error_key:u16`; both 0 indicate success |
| Query 0x0101 | `ret_code:u8 + key_count:u16 + KeyValue[]` |
| Save 0x0210 | `ret_code:u8` |

Common return codes: 0x00 success, 0x01 failure, 0x20 unsupported parameter(decimal 32). Save has its own result; it does not replace the configuration result. `error_key` identifies the failing configuration key. Process exits: 0 success/offline operation, 1 network/response error, 2 argument/configuration error.

## Tests

```sh
cmake -S tool/skylandx_control_cpp -B /tmp/skylandx-control-cpp-build -DBUILD_TESTING=ON
cmake --build /tmp/skylandx-control-cpp-build -j2
ctest --test-dir /tmp/skylandx-control-cpp-build --output-on-failure
```

Device state pushes (`0x0102`) were observed in packet captures; this is not a host request command.
