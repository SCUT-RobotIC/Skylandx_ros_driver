# SkylandX Python control tool

[中文说明](README.zh-CN.md)

Query and configure LiDAR parameters over UDP using the Python 3.8+ standard library. Configuration commands automatically Save and check readback. Output is JSON.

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

[Other tool documentation](../skylandx_control_cpp/README.md).

## Connection

Set the host interface and device addresses in `config.json`. Replace the documentation addresses below with deployment addresses:

```json
{
  "host_ip": "192.0.2.10",
  "target_ip": "192.0.2.20",
  "command_port": 56100,
  "local_port": 56001,
  "timeout_seconds": 1.5
}
```

`host_ip` selects the host interface; `target_ip` identifies the device. `command_port` is the device control port, `local_port` is the host control port, and `timeout_seconds` is the request timeout.

Global options precede the subcommand. Override connection fields with `--host`, `--target`, `--command-port`, `--local-port` and `--timeout`:

```sh
bash tool/skylandx_control_python/run.sh --host 192.0.2.10 --target 192.0.2.20 query
bash tool/skylandx_control_python/run.sh --config /path/to/config.json query
```

The launcher works from any directory. The default configuration is in the tool directory; explicit relative paths resolve against the calling directory.

## Commands

Run from the repository root:

```sh
bash tool/skylandx_control_python/run.sh --help
bash tool/skylandx_control_python/run.sh list
bash tool/skylandx_control_python/run.sh query
bash tool/skylandx_control_python/run.sh info
```

| Command | Operation | Command / Key |
|---|---|---|
| `query` | Query parameters; defaults to the `network` group | `0x0101` |
| `info` | Query serial, versions, MAC and status | `0x0101` |
| `set-receiver state` | Set the state data destination | `0x0100` / `0x0005` |
| `set-receiver pointcloud` | Set the pointcloud destination | `0x0100` / `0x0006` |
| `set-receiver imu` | Set the IMU destination | `0x0100` / `0x0007` |
| `set-imu on/off` | Set IMU enable: 1 for on, 0 for off | `0x0100` / `0x001C` |
| `save` | Save configuration | `0x0210` |
| `query-line-mode` | Read both light channel switches | Upper parameter 0 |
| `set-line-mode` | Set both switches, Save, apply and read back | Upper parameter 0 |
| `list` | List commands, parameters and access attributes | Offline |

The tool provides 29 query fields and four writable fields. Device IP, netmask and gateway are read-only Key `0x0004`. Keys `0x0005/6/7` describe data destinations.

## Single and dual line operation

Set the host and device IPs in the connection configuration. Use local UDP port 56101 for light channel commands, either in the configuration or with `--local-port 56101` before the subcommand. Query temporarily opens the optical uplink, reads both switches and closes the uplink. Set both channels explicitly with `on` or `off`. Turn on one for single line operation or both for dual line operation.

```sh
bash tool/skylandx_control_python/run.sh --local-port 56101 query-line-mode
bash tool/skylandx_control_python/run.sh --local-port 56101 --dry-run set-line-mode --channel0 off --channel1 on
bash tool/skylandx_control_python/run.sh --local-port 56101 set-line-mode --channel0 off --channel1 on
```

The tool changes only bits 6 and 7 of upper parameter 0, then writes and saves block 0. It applies the settings, reads the switches back and closes the uplink. Save has a timeout of at least 10 seconds. JSON includes `before`, `requested` and `readback`. It reports `saved_and_read_back` after both switches match and the uplink closes. On failure it identifies the step and attempts to close an uplink that may have opened.

For temporary testing, query and record both switches first. Restore those values with `set-line-mode` and check `readback`. Observe the sensor to verify actual emission or point cloud changes.

Upper parameter ACKs are checked against both checksums. The tool also accepts firmware replies that count the final byte twice in the outer CRC and omit one byte from the inner sum. It validates the outer CRC of short error replies and reports them as failures.

## Query parameters

```sh
bash tool/skylandx_control_python/run.sh query --keys network
bash tool/skylandx_control_python/run.sh query --keys control
bash tool/skylandx_control_python/run.sh query --keys status
bash tool/skylandx_control_python/run.sh query --keys all
bash tool/skylandx_control_python/run.sh query --keys device_network,imu_enabled,0x8000
```

`network` includes network configuration and IMU enable; `control` includes 14 control fields; `status` includes 15 identity/status fields. `--keys` accepts comma-separated names or decimal/hexadecimal keys. Use `list` for names and access attributes.

JSON output formats IP addresses, ports and MAC addresses. Version, temperature and time fields retain protocol bytes or integers. 

## Configure parameters

Receiver commands accept `--ip`, `--port`, or both. Unspecified bytes retain their queried values:

```sh
bash tool/skylandx_control_python/run.sh set-receiver pointcloud --ip 192.0.2.10 --port 56301
bash tool/skylandx_control_python/run.sh set-receiver imu --port 56401
bash tool/skylandx_control_python/run.sh set-receiver state --ip 192.0.2.10 --port 56201
bash tool/skylandx_control_python/run.sh set-imu off
bash tool/skylandx_control_python/run.sh set-imu on
bash tool/skylandx_control_python/run.sh save
```

Each `set-*` command follows:

```text
Query value and serial → Configure one field → Save → Read back value and serial
0x0101                → 0x0100              → 0x0210 → 0x0101
```

Save is the next request after configuration is sent. Configuration is sent once. JSON includes step return codes and readback comparison results. Successful writes report `saved_and_read_back`; standalone Save reports `acknowledged`; failures report `failed`.

## Preview and exit codes

```sh
bash tool/skylandx_control_python/run.sh --dry-run set-imu off
bash tool/skylandx_control_python/run.sh --dry-run set-receiver pointcloud --port 56301
```

`--dry-run` prints an offline execution plan. Receiver values are assembled from the initial query and requested fields when executed.

Exit codes: 0 for success/offline operations, 2 for CLI usage errors, 3 for configuration/network/device/readback failures, and 130 for interruption. Responses are checked for source address/port, sequence, role, length and both CRCs. Queries also validate keys, counts and value lengths.

## Tests

```sh
python3 -B -m unittest discover -s tool/skylandx_control_python/tests -v
```

Tests use synthetic packets and loopback UDP services to exercise protocol validation, Save ordering, readback comparison, error handling and receiver field merging.

## Arguments for each command

Global options precede the subcommand: `--config PATH`, `--host IPv4`, `--target IPv4`, `--command-port 1..65535`, `--local-port 1..65535`, `--timeout (0,60] seconds`, `--dry-run`, `--help`.

| Subcommand | Arguments | Default / choices |
|---|---|---|
| `query` | `--keys` | network (default) / control / status / all / comma-separated names or keys |
| `info` | `—` | status group |
| `set-receiver` | `stream; --ip IPv4; --port 1..65535` | stream: state / pointcloud / imu; --ip or --port required |
| `set-imu` | `state` | on / off (required) |
| `save` | `—` | — |
| `query-line-mode` | `—` | — |
| `set-line-mode` | `--channel0`, `--channel1` | Both required, each `on/off` |
| `list` | `—` | — |

### All query fields

| Name | Key | Bytes | Access |
|---|---|---:|---|
| `scan_pattern` | `0x0001` | 1 | read |
| `device_network` | `0x0004` | 12 | read |
| `state_receiver` | `0x0005` | 8 | read/write |
| `pointcloud_receiver` | `0x0006` | 8 | read/write |
| `imu_receiver` | `0x0007` | 8 | read/write |
| `installation` | `0x0012` | 24 | read |
| `fov_region_0` | `0x0015` | 20 | read |
| `fov_region_1` | `0x0016` | 20 | read |
| `fov_enabled` | `0x0017` | 1 | read |
| `detect_mode` | `0x0018` | 1 | read |
| `function_io` | `0x0019` | 4 | read |
| `work_mode` | `0x001A` | 1 | read |
| `imu_enabled` | `0x001C` | 1 | read/write |
| `serial_number` | `0x8000` | 16 | read |
| `application_version` | `0x8002` | 4 | read |
| `loader_version` | `0x8003` | 4 | read |
| `hardware_version` | `0x8004` | 4 | read |
| `mac_address` | `0x8005` | 6 | read |
| `current_work_state` | `0x8006` | 1 | read |
| `core_temperature_raw` | `0x8007` | 4 | read |
| `power_up_count` | `0x8008` | 4 | read |
| `local_time_raw` | `0x8009` | 8 | read |
| `last_sync_time_raw` | `0x800A` | 8 | read |
| `time_offset_raw` | `0x800B` | 8 | read |
| `time_sync_type` | `0x800C` | 1 | read |
| `diagnostic_status` | `0x800E` | 2 | read |
| `firmware_type` | `0x8010` | 1 | read |
| `diagnostic_codes` | `0x8011` | 32 | read |

## Combining operations

Combine query keys in one request:

```sh
bash tool/skylandx_control_python/run.sh query --keys device_network,imu_enabled,0x8000
```

`set-receiver` combines IP and port within one key. Each Python write configures one key and automatically Saves and reads back. Sequence separate writes as follows, with each write completing its own Save workflow:

```sh
set -e
bash tool/skylandx_control_python/run.sh set-receiver imu --ip 192.0.2.10 --port 56401
bash tool/skylandx_control_python/run.sh set-imu on
```

Both tools configure one key per request; combine operations sequentially as above. `config.json` stores connection settings; the YAML tool reads `config.yaml`.

## Return codes and ACKs


A return code belongs to one request, associated through header `cmd_id` and `seq_num`. `ret_code` uses common status values; the body layout and additional fields depend on the command. Multi-byte integers below are little endian.

| Command | Response body | Interpretation |
|---|---|---|
| `0x0100` configuration | `ret_code:u8 + error_key:u16` | Both zero indicate success; `error_key` identifies a failing parameter |
| `0x0101` query | `ret_code:u8 + key_count:u16 + KeyValue[]` | Parse the values after a zero return code |
| `0x0210` Save | `ret_code:u8` | Zero indicates success of this Save request |

Common values: `0x00` success, `0x01` execution failure, `0x20` unsupported parameter. Decimal output `32` equals hexadecimal `0x20`. Interpret other values using the device command definition.

Configuration body `20 02 00` means `ret_code=0x20`, `error_key=0x0002`. A subsequent Save body `00` reports success of that Save request; it does not replace the configuration result.


Device return codes and process exit codes are distinct. In Python, successful configuration and Save ACKs followed by a mismatching readback still produce exit 3 and `readback_mismatch` in JSON `errors`. JSON `status/errors` describe tool execution, not device return codes.

Device state pushes (`0x0102`) were observed in packet captures; this is not a host request command.
