#!/usr/bin/env python3
"""SkylandX parameter control commands. Python 3.8+, standard library only."""

import argparse
import binascii
import errno
import ipaddress
import json
import math
from pathlib import Path
import secrets
import select
import socket
import struct
import sys
import time

QUERY, CONFIGURE, SAVE = 0x0101, 0x0100, 0x0210
UPPER_CONTROL = 0x9000
UPLINK_KEY = 0x0043
UPPER_WRITE, UPPER_READ, UPPER_SAVE, UPPER_APPLY = 0, 1, 2, 6
UPPER_HEADER_SIZE, UPPER_PARAMETER_SIZE = 29, 512
UPPER_ACK_SIZES = {UPPER_WRITE: 34, UPPER_READ: 545, UPPER_SAVE: 34, UPPER_APPLY: 32}
LIGHT_MASK = 0x00C0
MAX_PACKET = 1400
# 参数名称及响应值长度。
PARAMETERS = {
    0x0000: ("point_format", 1),
    0x0001: ("scan_pattern", 1),
    0x0004: ("device_network", 12),
    0x0005: ("state_receiver", 8),
    0x0006: ("pointcloud_receiver", 8),
    0x0007: ("imu_receiver", 8),
    0x0012: ("installation", 24),
    0x0015: ("fov_region_0", 20),
    0x0016: ("fov_region_1", 20),
    0x0017: ("fov_enabled", 1),
    0x0018: ("detect_mode", 1),
    0x0019: ("function_io", 4),
    0x001A: ("work_mode", 1),
    0x001C: ("imu_enabled", 1),
    0x8000: ("serial_number", 16),
    0x8002: ("application_version", 4),
    0x8003: ("loader_version", 4),
    0x8004: ("hardware_version", 4),
    0x8005: ("mac_address", 6),
    0x8006: ("current_work_state", 1),
    0x8007: ("core_temperature_raw", 4),
    0x8008: ("power_up_count", 4),
    0x8009: ("local_time_raw", 8),
    0x800A: ("last_sync_time_raw", 8),
    0x800B: ("time_offset_raw", 8),
    0x800C: ("time_sync_type", 1),
    0x800E: ("diagnostic_status", 2),
    0x8010: ("firmware_type", 1),
    0x8011: ("diagnostic_codes", 32),
}
RECEIVERS = {"state": 5, "pointcloud": 6, "imu": 7}
WRITABLE = {5, 6, 7, 0x1C}
GROUPS = {
    "network": [4, 5, 6, 7, 0x1C],
    "control": [k for k in PARAMETERS if k < 0x8000],
    "status": [k for k in PARAMETERS if k >= 0x8000],
    "all": list(PARAMETERS),
}


class ToolError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def require(condition, code, message):
    if not condition:
        raise ToolError(code, message)


def ipv4(text):
    require(isinstance(text, str), "invalid_address", "Expected an IPv4 address string")
    try:
        address = ipaddress.IPv4Address(text)
    except (ValueError, TypeError):
        raise ToolError("invalid_address", "Expected an IPv4 unicast address")
    require(not address.is_multicast and int(address) not in (0, 0xFFFFFFFF),
            "invalid_address", "Expected an IPv4 unicast address")
    return str(address)


# 组装控制报文 / Build a control packet.
def packet(command, payload, sequence):
    require(command in (QUERY, CONFIGURE, SAVE, UPPER_CONTROL), "invalid_command", "Command not enabled")
    require(len(payload) + 24 <= MAX_PACKET, "packet_size", "Control packet exceeds limit")
    header = struct.pack("<BBHIHBB6s", 0xAA, 0, 24 + len(payload), sequence,
                         command, 0, 0, b"\0" * 6)
    return header + struct.pack("<HI", binascii.crc_hqx(header, 0xFFFF),
                                binascii.crc32(payload) & 0xFFFFFFFF) + payload


def valid_upper_ack_header(body):
    return (len(body) in UPPER_ACK_SIZES.values() and
            body[:4] == b"\x02" * 4 and int.from_bytes(body[4:6], "little") == len(body) and
            UPPER_ACK_SIZES.get(body[28]) == len(body))


def upper_checksum_matches(body, single_byte_short=False):
    excluded = 3 if single_byte_short else 2
    return int.from_bytes(body[-2:], "little") == (sum(body[:-excluded]) & 0xFFFF)


# 验证头部与校验码 / Validate the header and CRCs.
def unpack_packet(raw):
    require(24 <= len(raw) <= MAX_PACKET, "invalid_packet", "Invalid packet size")
    sof, version, size, seq, cmd, kind, sender, _, crc16, crc32 = struct.unpack_from(
        "<BBHIHBB6sHI", raw)
    require((sof, version, size) == (0xAA, 0, len(raw)),
            "invalid_packet", "Invalid control header")
    require(crc16 == binascii.crc_hqx(raw[:18], 0xFFFF), "invalid_packet", "Control header checksum mismatch")
    body = raw[24:]
    if crc32 != binascii.crc32(body):
        # 实测顶部 ACK 的 CRC32 加入最后一个字节两次，内层求和少算一个字节。
        valid_upper = ((valid_upper_ack_header(body) and upper_checksum_matches(body, True)) or
                       upper_error(body) is not None)
        require((cmd, kind, sender) == (UPPER_CONTROL, 1, 1) and valid_upper and
                crc32 == binascii.crc32(body + body[-1:]),
                "invalid_packet", "Control payload checksum mismatch")
    return seq, cmd, kind, sender, body


# 编码查询 Key 列表 / Encode the query key list.
def query_payload(keys):
    require(keys and len(keys) == len(set(keys)) and all(k in PARAMETERS for k in keys),
            "invalid_keys", "Unsupported query key")
    return struct.pack("<HH", len(keys), 0) + struct.pack("<" + "H" * len(keys), *keys)


# 编码配置参数 / Encode a configuration parameter.
def configure_payload(key, value):
    require(key in WRITABLE, "read_only", "This parameter is not enabled for writing")
    require(len(value) == PARAMETERS[key][1], "invalid_value", "Invalid parameter length")
    if key == 0x1C:
        require(value in (b"\0", b"\1"), "invalid_value", "IMU value must be 0 or 1")
    else:
        ipv4(str(ipaddress.IPv4Address(value[:4])))
        require(0 < int.from_bytes(value[4:6], "little") <= 65535,
                "invalid_value", "Receiver port must be between 1 and 65535")
    return struct.pack("<HHHH", 1, 0, key, len(value)) + value


# 解析查询结果 / Parse query results.
def parse_query(body, keys):
    require(len(body) >= 3, "invalid_reply", "Short query response")
    require(body[0] == 0, "device_rejected", "Query rejected: ret_code=0x%02X" % body[0])
    count = int.from_bytes(body[1:3], "little")
    offset, values = 3, {}
    for _ in range(count):
        require(offset + 4 <= len(body), "invalid_reply", "Truncated parameter header")
        key, size = struct.unpack_from("<HH", body, offset)
        offset += 4
        require(key in keys and key not in values and size == PARAMETERS[key][1]
                and offset + size <= len(body), "invalid_reply", "Unexpected parameter or length")
        values[key] = body[offset:offset + size]
        offset += size
    require(offset == len(body) and set(values) == set(keys),
            "invalid_reply", "Query response does not match requested keys")
    return values


def display_value(key, value):
    result = {"hex": value.hex(" ")}
    if key == 4:
        result.update(ip=str(ipaddress.IPv4Address(value[:4])),
                      netmask=str(ipaddress.IPv4Address(value[4:8])),
                      gateway=str(ipaddress.IPv4Address(value[8:12])))
    elif key in (5, 6, 7):
        result.update(ip=str(ipaddress.IPv4Address(value[:4])),
                      port=int.from_bytes(value[4:6], "little"),
                      trailing_bytes=value[6:].hex(" "))
    elif key == 0x8000:
        result["text"] = value.rstrip(b"\0").decode("ascii", errors="replace")
    elif key == 0x8005:
        result["mac"] = value.hex(":")
    elif len(value) in (1, 2, 4, 8):
        result["unsigned_le"] = int.from_bytes(value, "little")
    return result


def display_parameters(values, keys):
    return [{"key": "0x%04X" % k, "name": PARAMETERS[k][0],
             "value": display_value(k, values[k])} for k in keys]


# 收发 UDP 请求与响应 / Exchange UDP requests and replies.
class Client:
    def __init__(self, connection):
        self.connection = connection
        self.sequence = secrets.randbelow(0xFFFF)
        self.transmitted = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind((connection["host_ip"], connection["local_port"]))
            self.sock.setblocking(False)
        except OSError as exc:
            self.sock.close()
            if exc.errno == errno.EADDRNOTAVAIL:
                raise ToolError("host_address_unavailable", "Host IP %s is not assigned; check the interface and --host" % connection["host_ip"]) from exc
            if exc.errno == errno.EADDRINUSE:
                raise ToolError("local_port_in_use", "Host UDP port is occupied; select another --local-port") from exc
            raise
        except BaseException:
            self.sock.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.sock.close()

    def exchange(self, command, payload=b"", timeout_seconds=None):
        self.sequence = (self.sequence + 1) & 0xFFFF
        raw = packet(command, payload, self.sequence)
        destination = (self.connection["target_ip"], self.connection["command_port"])
        sent = self.sock.sendto(raw, destination)
        require(sent == len(raw), "send_failed", "Incomplete UDP send")
        self.transmitted += 1
        timeout = self.connection["timeout_seconds"] if timeout_seconds is None else timeout_seconds
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            ready, _, _ = select.select([self.sock], [], [], max(0, deadline - time.monotonic()))
            if not ready:
                break
            received, peer = self.sock.recvfrom(MAX_PACKET + 1)
            if peer != destination:
                continue
            try:
                seq, cmd, kind, sender, body = unpack_packet(received)
            except ToolError:
                continue
            if (seq, cmd, kind, sender) != (self.sequence, command, 1, 1):
                continue
            result = {"command": "0x%04X" % command, "sequence": seq}
            if command == UPPER_CONTROL:
                return result, body
            require(body, "invalid_reply", "ACK has no return code")
            if command == CONFIGURE:
                require(len(body) == 3, "invalid_reply", "Invalid configuration ACK length")
            elif command == SAVE:
                require(len(body) == 1, "invalid_reply", "Invalid Save ACK length")
            result["ret_code"] = body[0]
            if command == CONFIGURE:
                result["error_key"] = "0x%04X" % int.from_bytes(body[1:3], "little")
            return result, body
        raise ToolError("timeout", "No matching valid ACK for 0x%04X; execution unconfirmed" % command)

    def query(self, keys):
        reply, body = self.exchange(QUERY, query_payload(keys))
        return parse_query(body, keys), reply


# 上行光通信是临时开关。顶部控制帧有自己的长度及 16 位字节和校验。
def uplink_payload(enabled):
    return struct.pack("<HHHHB", 1, 0, UPLINK_KEY, 1, int(enabled))


def upper_payload(method, data=b""):
    header = struct.pack("<4sHBB4s16sB", b"\x02" * 4, UPPER_HEADER_SIZE + len(data) + 2,
                         0, 1, bytes.fromhex("20 24 09 11"), b"\0" * 16, method)
    body = header + data
    return body + struct.pack("<H", sum(body) & 0xFFFF)


def upper_error(body):
    # 固件转发失败时可直接返回单字节状态或截短的超时文本，没有内层帧。
    if len(body) == 1:
        return "Upper command returned status 0x%02X" % body[0]
    if body in (b"RECEIVE TIMEOU", b"RECEIVE TIMEOUT"):
        return "Device reported an upper receive timeout"
    return None


def upper_reply(body, data_size):
    error = upper_error(body)
    require(error is None, "upper_command_failed", error)
    require(len(body) == UPPER_HEADER_SIZE + data_size + 2, "invalid_reply", "Invalid upper ACK length")
    require(valid_upper_ack_header(body), "invalid_reply", "Invalid upper ACK header")
    require(upper_checksum_matches(body) or upper_checksum_matches(body, True),
            "invalid_reply", "Upper ACK checksum mismatch")
    return body[UPPER_HEADER_SIZE:-2]


def channel_state(enables):
    return {"channel0": bool(enables & 0x0040), "channel1": bool(enables & 0x0080)}


def light_channels(client, desired=None):
    steps, errors = [], []
    before, readback = None, None

    def uplink(enabled):
        reply, _ = client.exchange(CONFIGURE, uplink_payload(enabled))
        steps.append({"step": "open_uplink" if enabled else "close_uplink", **reply})
        require(reply["ret_code"] == 0 and reply["error_key"] == "0x0000",
                "device_rejected", "Device rejected the uplink switch")

    def upper(method, step, data, reply_size):
        timeout = max(10, client.connection["timeout_seconds"]) if method == UPPER_SAVE else None
        reply, body = client.exchange(UPPER_CONTROL, upper_payload(method, data), timeout_seconds=timeout)
        decoded = upper_reply(body, reply_size)
        require(body[28] == method, "invalid_reply", "Unexpected upper ACK method")
        steps.append({"step": step, **reply})
        return decoded

    def read():
        data = upper(UPPER_READ, "read_parameter_0", b"\0\0", 2 + UPPER_PARAMETER_SIZE)
        require(data[:2] == b"\0\0", "invalid_reply", "Unexpected upper parameter number")
        return data[2:]

    phase = "open_uplink"
    before_open = client.transmitted
    close_uplink = True
    try:
        uplink(True)
        phase = "read_baseline" if desired is not None else "read_channels"
        original = read()
        enables = int.from_bytes(original[:2], "little")
        before = channel_state(enables)
        if desired is None:
            readback = before
        else:
            # 只改第 6、7 位，回写刚读到的完整 512 字节参数。
            requested = (enables & ~LIGHT_MASK) | (int(desired["channel0"]) << 6) | (int(desired["channel1"]) << 7)
            phase = "write_parameter_0"
            data = struct.pack("<HH", 0, requested) + original[2:]
            require(upper(UPPER_WRITE, phase, data, 3) == b"\0\0\1",
                    "device_rejected", "Upper parameter 0 write was rejected")
            # 出光设置只修改顶部参数 0，因此只提交这一块。
            phase = "save_parameter_0"
            require(upper(UPPER_SAVE, phase, b"\0\0", 3) == b"\0\0\1",
                    "device_rejected", "Upper parameter 0 Save was rejected")
            phase = "apply_parameters"
            require(upper(UPPER_APPLY, phase, b"", 1) == b"\1",
                    "device_rejected", "Applying upper parameters was rejected")
            phase = "readback"
            readback = channel_state(int.from_bytes(read()[:2], "little"))
            require(readback == desired, "readback_mismatch", "Readback differs from requested light switches")
    except (ToolError, OSError) as exc:
        code = exc.code if isinstance(exc, ToolError) else "network_error"
        errors.append({"step": phase, "code": code, "message": str(exc)})
        if phase == "open_uplink" and code == "device_rejected":
            close_uplink = False
    finally:
        if close_uplink and client.transmitted > before_open:
            try:
                uplink(False)
            except (ToolError, OSError) as exc:
                code = exc.code if isinstance(exc, ToolError) else "network_error"
                errors.append({"step": "close_uplink", "code": code, "message": str(exc)})
    status = "failed" if errors else "saved_and_read_back" if desired is not None else "ok"
    return {"status": status, "before": before, "requested": desired,
            "readback": readback, "steps": steps, "errors": errors}, 3 if errors else 0


# 执行设置、保存和读回 / Configure, Save and read back.
def verified_write(client, key, build_value):
    # 写前读回保留未修改的字节，并用序列号核对写前/写后是同一设备。
    before, before_reply = client.query([key, 0x8000])
    value = build_value(before[key])
    payload = configure_payload(key, value)
    steps = [before_reply]
    errors = []
    count_before = client.transmitted
    try:
        try:
            reply, _ = client.exchange(CONFIGURE, payload)
            steps.append(reply)
            if reply["ret_code"] != 0 or reply["error_key"] != "0x0000":
                errors.append("configuration_rejected")
        except (ToolError, OSError) as exc:
            errors.append("configuration_unconfirmed: " + str(exc))
    finally:
        # 已发送的配置后，下一条发包必为 Save；失败也不重发配置。
        if client.transmitted > count_before:
            try:
                reply, _ = client.exchange(SAVE)
                steps.append(reply)
                if reply["ret_code"] != 0:
                    errors.append("save_rejected")
            except (ToolError, OSError) as exc:
                errors.append("save_unconfirmed: " + str(exc))
    after = None
    try:
        after_values, reply = client.query([key, 0x8000])
        steps.append(reply)
        require(after_values[0x8000] == before[0x8000], "identity_changed",
                "Device identity changed between queries")
        after = after_values[key]
        if after != value:
            errors.append("readback_mismatch")
    except (ToolError, OSError) as exc:
        errors.append("readback_unconfirmed: " + str(exc))
    result = {"status": "failed" if errors else "saved_and_read_back",
              "key": "0x%04X" % key, "name": PARAMETERS[key][0],
              "before": display_value(key, before[key]),
              "requested": display_value(key, value),
              "readback": display_value(key, after) if after is not None else None,
              "steps": steps, "errors": errors}
    return result, 3 if errors else 0


def parse_keys(text):
    names = {name: key for key, (name, _) in PARAMETERS.items()}
    result = []
    for part in text.split(","):
        part = part.strip().lower()
        if part in GROUPS:
            keys = GROUPS[part]
        elif part in names:
            keys = [names[part]]
        else:
            try:
                key = int(part, 16 if part.startswith("0x") else 10)
            except ValueError:
                raise ToolError("invalid_keys", "Unknown query name or key")
            require(key in PARAMETERS, "invalid_keys", "Unsupported query key")
            keys = [key]
        result.extend(k for k in keys if k not in result)
    return result


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        require(key not in result, "invalid_config", "Duplicate configuration field: " + key)
        result[key] = value
    return result


# 合并文件与命令行配置 / Merge file and CLI settings.
def connection(args):
    try:
        with Path(args.config).open(encoding="utf-8") as source:
            value = json.load(source, object_pairs_hook=unique_object)
    except (OSError, ValueError) as exc:
        raise ToolError("invalid_config", "Cannot read connection configuration: " + str(exc))
    fields = {"host_ip", "target_ip", "command_port", "local_port", "timeout_seconds"}
    require(isinstance(value, dict) and set(value) == fields,
            "invalid_config", "Configuration must contain exactly: " + ", ".join(sorted(fields)))
    for name in fields:
        override = getattr(args, name, None)
        if override is not None:
            value[name] = override
    value["host_ip"], value["target_ip"] = ipv4(value["host_ip"]), ipv4(value["target_ip"])
    require(value["host_ip"] != value["target_ip"], "invalid_config", "Host and device IP must differ")
    for name in ("command_port", "local_port"):
        require(type(value[name]) is int and 1 <= value[name] <= 65535,
                "invalid_config", name + " must be between 1 and 65535")
    timeout = value["timeout_seconds"]
    require(type(timeout) in (int, float) and math.isfinite(timeout) and 0 < timeout <= 60,
            "invalid_config", "timeout_seconds must be greater than 0 and at most 60")
    return value


# 定义命令行参数 / Define CLI arguments.
def parser():
    p = argparse.ArgumentParser(description="SkylandX Python parameter control tool; JSON output")
    p.add_argument("--config", default=str(Path(__file__).resolve().with_name("config.json")))
    p.add_argument("--host", dest="host_ip", help="Local interface IPv4")
    p.add_argument("--target", dest="target_ip", help="Current device IPv4")
    p.add_argument("--command-port", type=int)
    p.add_argument("--local-port", type=int)
    p.add_argument("--timeout", dest="timeout_seconds", type=float)
    p.add_argument("--dry-run", action="store_true", help="Print the plan without creating sockets")
    sub = p.add_subparsers(dest="action")
    sub.add_parser("list", help="List enabled commands and query keys; no networking")
    q = sub.add_parser("query", help="Query parameter keys")
    q.add_argument("--keys", default="network", help="network/control/status/all or comma-separated names/keys")
    sub.add_parser("info", help="Query identity and status")
    r = sub.add_parser("set-receiver", help="Change a data destination; automatically Save and verify")
    r.add_argument("stream", choices=sorted(RECEIVERS))
    r.add_argument("--ip", help="Receiver computer IPv4; omitted means preserve current value")
    r.add_argument("--port", dest="receiver_port", type=int, help="Receiver UDP port; omitted means preserve")
    i = sub.add_parser("set-imu", help="Change the IMU enable value; automatically Save and verify")
    i.add_argument("state", choices=("on", "off"))
    sub.add_parser("query-line-mode", help="Read both upper light channel switches")
    light = sub.add_parser("set-line-mode", help="Set both light channels, Save, apply, and read back")
    light.add_argument("--channel0", choices=("on", "off"), required=True)
    light.add_argument("--channel1", choices=("on", "off"), required=True)
    sub.add_parser("save", help="Send a standalone Save request")
    return p


# 分发命令 / Dispatch commands.
def run(args):
    if args.action == "list":
        return {"status": "ok", "commands": ["query", "info", "set-receiver", "set-imu", "save",
                                              "query-line-mode", "set-line-mode"],
                "parameters": [{"key": "0x%04X" % k, "name": n,
                                "writable": k in WRITABLE} for k, (n, _) in PARAMETERS.items()]}, 0
    c = connection(args)
    if args.action in ("query-line-mode", "set-line-mode"):
        desired = None
        if args.action == "set-line-mode":
            desired = {"channel0": args.channel0 == "on", "channel1": args.channel1 == "on"}
        if args.dry_run:
            steps = ["open_uplink", "read_parameter_0"]
            if desired is not None:
                steps += ["write_parameter_0", "save_parameter_0", "apply_parameters", "readback"]
            steps.append("close_uplink")
            return {"status": "dry_run", "network_io": False, "connection": c,
                    "requested": desired, "steps": steps,
                    "uplink_open_body_hex": uplink_payload(True).hex(" ")}, 0
        with Client(c) as client:
            return light_channels(client, desired)
    key, build_value, changes = None, None, None
    if args.action in ("query", "info"):
        keys = GROUPS["status"] if args.action == "info" else parse_keys(args.keys)
    elif args.action == "set-receiver":
        require(args.ip is not None or args.receiver_port is not None,
                "invalid_value", "Specify at least --ip or --port")
        address = socket.inet_aton(ipv4(args.ip)) if args.ip is not None else None
        if args.receiver_port is not None:
            require(1 <= args.receiver_port <= 65535, "invalid_value", "Receiver port must be between 1 and 65535")
        key = RECEIVERS[args.stream]
        changes = {"ip": args.ip, "port": args.receiver_port}

        def build_value(old):
            return ((address if address is not None else old[:4]) +
                    (struct.pack("<H", args.receiver_port) if args.receiver_port is not None else old[4:6]) + old[6:])
    elif args.action == "set-imu":
        key = 0x1C
        changes = {"enabled": args.state == "on"}
        build_value = lambda old: bytes([int(args.state == "on")])
    if args.dry_run:
        if key is not None:
            steps = [{"command": "0x0101", "keys": ["0x%04X" % key, "0x8000"]},
                     {"command": "0x0100", "key": "0x%04X" % key, "changes": changes,
                      "preserve": "Unspecified bytes are copied from the initial query"},
                     {"command": "0x0210", "body_hex": ""},
                     {"command": "0x0101", "keys": ["0x%04X" % key, "0x8000"]}]
        elif args.action == "save":
            steps = [{"command": "0x0210", "body_hex": ""}]
        else:
            steps = [{"command": "0x0101", "keys": ["0x%04X" % k for k in keys],
                      "body_hex": query_payload(keys).hex(" ")}]
        return {"status": "dry_run", "network_io": False, "connection": c, "steps": steps}, 0
    with Client(c) as client:
        if key is not None:
            return verified_write(client, key, build_value)
        if args.action == "save":
            reply, _ = client.exchange(SAVE)
            ok = reply["ret_code"] == 0
            return {"status": "acknowledged" if ok else "failed", "steps": [reply]}, 0 if ok else 3
        values, reply = client.query(keys)
        return {"status": "ok", "parameters": display_parameters(values, keys), "steps": [reply]}, 0


# 程序入口 / Program entry point.
def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    if args.action is None:
        p.print_help()
        return 0
    try:
        result, code = run(args)
    except ToolError as exc:
        result, code = {"status": "failed", "error": exc.code, "message": str(exc)}, 3
    except OSError as exc:
        result, code = {"status": "failed", "error": "network_error", "message": str(exc)}, 3
    except KeyboardInterrupt:
        result, code = {"status": "unconfirmed", "error": "interrupted"}, 130
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return code


if __name__ == "__main__":
    sys.exit(main())
