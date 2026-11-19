"""Exercise both light channel CLIs with a synthetic loopback device."""

import binascii
import json
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import unittest

CPP_BINARY = str(Path(sys.argv.pop(1)).resolve())
PYTHON_TOOL = Path(__file__).resolve().parents[1] / "skylandx_control_python" / "control.py"
OPEN = bytes.fromhex("01 00 00 00 43 00 01 00 01")
CLOSE = OPEN[:-1] + b"\0"
BASELINE = bytes.fromhex("d5 a7") + bytes(range(255)) * 2
READ_ONLY = ["open", "read", "close"]
WRITE = ["open", "read", "write", "save_0", "apply", "read", "close"]


def frame(sequence, command, body, role, device_checksum=False):
    header = struct.pack("<BBHIHBB6s", 0xAA, 0, 24 + len(body), sequence, command, role, role, bytes(6))
    crc_input = body + body[-1:] if device_checksum else body
    return header + struct.pack("<HI", binascii.crc_hqx(header, 0xFFFF), binascii.crc32(crc_input)) + body


def upper(method, data, reply=False, device_checksum=False):
    routes = b"\x01\0" if reply else b"\0\x01"
    prefix = (bytes.fromhex("02 02 02 02") + struct.pack("<H", 31 + len(data)) + routes
              + bytes.fromhex("20 24 09 11") + bytes(16) + bytes([method]) + data)
    checksum_input = prefix[:-1] if device_checksum else prefix
    return prefix + struct.pack("<H", sum(checksum_input) % 65536)


class Radar:
    def __init__(self, fault):
        self.fault = fault
        self.parameter = BASELINE
        self.pending = None
        self.uplink = False
        self.steps = []
        self.error = None
        self.stop = threading.Event()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.2", 0))
        self.sock.settimeout(0.05)
        self.thread = threading.Thread(target=self.serve, daemon=True)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *_):
        self.stop.set()
        self.thread.join(timeout=2)
        self.sock.close()
        if self.error:
            raise self.error

    def serve(self):
        try:
            while not self.stop.is_set():
                try:
                    request, peer = self.sock.recvfrom(1401)
                except socket.timeout:
                    continue
                sequence, command = struct.unpack_from("<IH", request, 4)
                body = request[24:]
                assert peer[0] == "127.0.0.1"
                assert request == frame(sequence, command, body, 0)
                if command == 0x0100:
                    assert body in (OPEN, CLOSE)
                    self.uplink = body == OPEN
                    self.steps.append("open" if self.uplink else "close")
                    if self.uplink and self.fault == "lost_open_ack":
                        continue
                    response = b"\0\0\0"
                else:
                    assert self.uplink and command == 0x9000
                    method, data = body[28], body[29:-2]
                    assert body == upper(method, data)
                    response = self.top_response(method, data)
                device_checksum = command == 0x9000 and self.fault in (
                    "device_checksum", "bad_device_checksum", "short_save_status", "upper_timeout")
                if device_checksum and len(response) >= 29:
                    response = upper(method, response[29:-2], reply=True, device_checksum=True)
                ack = frame(sequence, command, response, 1, device_checksum=device_checksum)
                if device_checksum and self.fault == "bad_device_checksum":
                    # 破坏末尾参数字节，它虽不参与内层求和，仍必须受外层 CRC 保护。
                    ack = ack[:-3] + bytes([ack[-3] ^ 1]) + ack[-2:]
                self.sock.sendto(ack, peer)
        except Exception as error:
            self.error = error

    def top_response(self, method, data):
        if method == 1:
            assert data == b"\0\0"
            self.steps.append("read")
            if self.fault == "upper_timeout":
                return b"RECEIVE TIMEOU"
            reply = upper(method, data + self.parameter, reply=True)
            if self.fault == "bad_checksum":
                reply = reply[:-1] + bytes([reply[-1] ^ 1])
            return reply
        if method == 0:
            assert len(data) == 514 and data[:2] == b"\0\0"
            self.pending = data[2:]
            assert ((self.pending[0] ^ self.parameter[0]) & ~0xC0) == 0
            assert self.pending[1:] == self.parameter[1:]
            self.steps.append("write")
            return upper(method, b"\0\0\1", reply=True)
        if method == 2:
            index, = struct.unpack("<H", data)
            assert index == 0
            self.steps.append("save_%d" % index)
            if self.fault == "short_save_status":
                return b"\x07"
            state = 0 if self.fault == "save_rejected" else 1
            return upper(method, data + bytes([state]), reply=True)
        assert method == 6 and data == b""
        assert self.steps[-2:] == ["write", "save_0"]
        self.steps.append("apply")
        if self.fault != "ignored_write":
            self.parameter, self.pending = self.pending, None
        return upper(method, b"\1", reply=True)


class LightChannelTests(unittest.TestCase):
    def invoke(self, tool, port, desired=None, dry=False):
        with tempfile.TemporaryDirectory() as directory, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as local:
            local.bind(("127.0.0.1", 0))
            connection = {"host_ip": "127.0.0.1", "target_ip": "127.0.0.2",
                          "command_port": port, "local_port": local.getsockname()[1]}
            config = Path(directory) / "config"
            if tool == "cpp":
                cmd = {"type": "query_line_mode" if desired is None else "set_line_mode",
                       "local_port": connection["local_port"]}
                if desired is not None:
                    cmd.update(channel0=desired[0], channel1=desired[1])
                config.write_text(json.dumps({"connection": {**connection, "timeout_ms": 250},
                                              "commands": {"test": cmd}}))
                args = [CPP_BINARY, "--config", str(config), "--command", "test"]
                if dry:
                    args.append("--dry-run")
            else:
                config.write_text(json.dumps({**connection, "timeout_seconds": 0.25}))
                args = [sys.executable, str(PYTHON_TOOL), "--config", str(config)]
                if dry:
                    args.append("--dry-run")
                if desired is None:
                    args.append("query-line-mode")
                else:
                    args += ["set-line-mode", "--channel0", "on" if desired[0] else "off",
                             "--channel1", "on" if desired[1] else "off"]
            # Keep the local port occupied during previews so accidental socket binding fails.
            if not dry:
                local.close()
            return subprocess.run(args, capture_output=True, text=True, timeout=5)

    def test_switch_and_restore_baseline(self):
        for tool in ("cpp", "python"):
            with self.subTest(tool=tool), Radar(None) as radar:
                port = radar.sock.getsockname()[1]
                query = self.invoke(tool, port)
                self.assertEqual(query.returncode, 0, query.stderr + query.stdout)
                self.assertEqual(radar.steps, READ_ONLY)
                self.assertFalse(radar.uplink)
                for desired, first_byte in [((False, True), 0x95), ((True, False), 0x55), ((True, True), 0xD5)]:
                    radar.steps.clear()
                    result = self.invoke(tool, port, desired)
                    self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
                    self.assertIn("saved_and_read_back", result.stdout)
                    self.assertEqual(radar.steps, WRITE)
                    self.assertEqual(radar.parameter, bytes([first_byte]) + BASELINE[1:])
                    self.assertFalse(radar.uplink)
                self.assertEqual(radar.parameter, BASELINE)

    def test_write_failures_close_the_uplink(self):
        cases = [
            ("lost_open_ack", ["open", "close"], "open_uplink"),
            ("bad_checksum", READ_ONLY, "checksum"),
            ("bad_device_checksum", READ_ONLY, "timeout"),
            ("save_rejected", WRITE[:4] + ["close"], "save_parameter_0"),
            ("short_save_status", WRITE[:4] + ["close"], "status 0x07"),
            ("upper_timeout", READ_ONLY, "Device reported an upper receive timeout"),
            ("ignored_write", WRITE, "Readback differs"),
        ]
        for tool in ("cpp", "python"):
            for fault, steps, message in cases:
                with self.subTest(tool=tool, fault=fault), Radar(fault) as radar:
                    result = self.invoke(tool, radar.sock.getsockname()[1], (False, True))
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn(message, result.stderr + result.stdout)
                    self.assertEqual(radar.steps, steps)
                    self.assertFalse(radar.uplink)

    def test_device_checksum_variant(self):
        for tool in ("cpp", "python"):
            with self.subTest(tool=tool), Radar("device_checksum") as radar:
                port = radar.sock.getsockname()[1]
                for desired in ((False, True), (True, True)):
                    result = self.invoke(tool, port, desired)
                    self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
                    self.assertIn("saved_and_read_back", result.stdout)
                self.assertEqual(radar.parameter, BASELINE)
                self.assertEqual(radar.steps, WRITE * 2)

    def test_preview_sends_nothing(self):
        for tool in ("cpp", "python"):
            with self.subTest(tool=tool), Radar(None) as radar:
                result = self.invoke(tool, radar.sock.getsockname()[1], (False, True), dry=True)
                self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
                self.assertIn("readback", result.stdout)
                self.assertEqual(radar.steps, [])


if __name__ == "__main__":
    unittest.main()
