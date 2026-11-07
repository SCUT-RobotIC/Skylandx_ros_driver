"""Protocol and workflow tests using only loopback UDP and synthetic data."""
import binascii
import contextlib
import errno
import importlib.util
import io
import json
from pathlib import Path
import socket
import struct
import sys
import tempfile
import threading
import unittest
from unittest import mock

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("skylandx_control_python", ROOT / "control.py")
control = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(control)


def ack(command, sequence, body, sender=1, kind=1):
    header = struct.pack("<BBHIHBB6s", 0xAA, 0, 24 + len(body), sequence,
                         command, kind, sender, b"\0" * 6)
    return header + struct.pack("<HI", binascii.crc_hqx(header, 65535),
                                binascii.crc32(body) & 0xFFFFFFFF) + body


def query_reply(keys, values):
    return b"\0" + struct.pack("<H", len(keys)) + b"".join(
        struct.pack("<HH", key, len(values[key])) + values[key] for key in reversed(keys))


class Radar:
    """A server on 127.0.0.2; no packets are sent to the hardware network."""
    def __init__(self, mode="normal"):
        self.mode = mode
        self.values = {k: bytes(size) for k, (_, size) in control.PARAMETERS.items()}
        self.values[0x8000] = b"SKY0000000000001".ljust(16, b"\0")
        self.values[5] = socket.inet_aton("192.168.100.5") + struct.pack("<H", 56201) + b"\x34\x12"
        self.values[6] = socket.inet_aton("192.168.100.150") + struct.pack("<H", 56301) + b"\x56\x78"
        self.values[7] = socket.inet_aton("192.168.100.150") + struct.pack("<H", 56401) + b"\x00\x00"
        self.values[0x1C] = b"\1"
        self.pending = {}
        self.rows = []
        self.errors = []
        self.stop = threading.Event()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.2", 0))
        self.sock.settimeout(0.05)
        self.port = self.sock.getsockname()[1]
        local = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        local.bind(("127.0.0.1", 0))
        self.local_port = local.getsockname()[1]
        local.close()
        self.thread = threading.Thread(target=self.serve, daemon=True)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *_):
        self.stop.set()
        self.thread.join(timeout=2)
        self.sock.close()
        if self.errors:
            raise self.errors[0]

    def connection(self):
        return {"host_ip": "127.0.0.1", "target_ip": "127.0.0.2",
                "command_port": self.port, "local_port": self.local_port,
                "timeout_seconds": 0.15}

    def serve(self):
        try:
            while not self.stop.is_set():
                try:
                    raw, peer = self.sock.recvfrom(2000)
                except socket.timeout:
                    continue
                seq, command, kind, sender, body = control.unpack_packet(raw)
                assert (kind, sender) == (0, 0)
                self.rows.append((command, body))
                if command == control.QUERY:
                    count, reserved = struct.unpack_from("<HH", body)
                    assert reserved == 0 and len(body) == 4 + count * 2
                    keys = list(struct.unpack_from("<" + "H" * count, body, 4))
                    if self.mode == "query_rejected":
                        reply = b"\x20\0\0"
                    else:
                        reply = query_reply(keys, self.values)
                        if self.mode == "changed_identity" and len(self.rows) > 1:
                            different = dict(self.values)
                            different[0x8000] = b"OTHER".ljust(16, b"\0")
                            reply = query_reply(keys, different)
                elif command == control.CONFIGURE:
                    count, reserved, key, size = struct.unpack_from("<HHHH", body)
                    assert count == 1 and reserved == 0 and size == len(body) - 8
                    if self.mode == "configure_rejected":
                        reply = b"\x20" + struct.pack("<H", key)
                    else:
                        self.pending[key] = body[8:]
                        reply = b"\0\0\0"
                    if self.mode == "configure_timeout":
                        continue
                elif command == control.SAVE:
                    assert body == b""
                    if self.mode == "save_rejected":
                        reply = b"\1"
                    else:
                        if self.mode != "ignored_write":
                            self.values.update(self.pending)
                        reply = b"\0"
                else:
                    raise AssertionError("Unexpected request")
                if self.mode == "noise":
                    # 坏校验、错序号、错误角色、其他源端口均不能被当作成功ACK。
                    bad = bytearray(ack(command, seq, reply));bad[-1] ^= 1
                    self.sock.sendto(bad, peer)
                    self.sock.sendto(ack(command, seq + 1, reply), peer)
                    self.sock.sendto(ack(command, seq, reply, sender=0), peer)
                    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other:
                        other.bind(("127.0.0.2", 0))
                        other.sendto(ack(command, seq, reply), peer)
                self.sock.sendto(ack(command, seq, reply), peer)
        except BaseException as exc:
            self.errors.append(exc)


class ProtocolTests(unittest.TestCase):
    def test_crc_and_command_vectors(self):
        self.assertEqual(binascii.crc_hqx(b"123456789", 65535), 0x29B1)
        self.assertEqual(binascii.crc32(b"123456789"), 0xCBF43926)
        raw = control.packet(control.SAVE, b"", 17)
        self.assertEqual(len(raw), 24)
        self.assertEqual(control.unpack_packet(raw), (17, control.SAVE, 0, 0, b""))
        self.assertEqual(control.configure_payload(0x1C, b"\0").hex(), "010000001c00010000")

    def test_reject_unverified_writes_and_queries(self):
        for key in [0, 1, 2, 3, 4, 0x12, 0x1A, 0x24]:
            with self.assertRaises(control.ToolError):
                control.configure_payload(key, b"\0")
        for key in [2, 3, 0x8001, 0x800D]:
            with self.assertRaises(control.ToolError):
                control.query_payload([key])
        self.assertEqual(len(control.parse_keys("all")), 29)
        self.assertEqual(control.parse_keys("network,0x0004"), [4, 5, 6, 7, 0x1C])

    def test_query_parser_rejects_duplicate_missing_or_truncated_values(self):
        values = {0x1C: b"\1"}
        good = query_reply([0x1C], values)
        self.assertEqual(control.parse_query(good, [0x1C]), values)
        for bad in [good[:-1], good + b"\0", b"\0\0\0",
                    b"\0\2\0" + good[3:] * 2]:
            with self.assertRaises(control.ToolError):
                control.parse_query(bad, [0x1C])

    def test_dry_run_no_network_and_input_validation(self):
        for argv in [["--dry-run", "query", "--keys", "all"],
                     ["--dry-run", "set-receiver", "pointcloud", "--port", "56311"],
                     ["--dry-run", "set-imu", "off"], ["--dry-run", "save"], ["list"]]:
            with mock.patch.object(socket, "socket", side_effect=AssertionError("Unexpected socket")):
                with contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(control.main(["--host", "127.0.0.1", "--target", "127.0.0.2"] + argv), 0)
                result = json.loads(output.getvalue())
                if argv[0] == "--dry-run":
                    self.assertFalse(result["network_io"])
        for argv in [["--dry-run", "query", "--keys", "0x0002"],
                     ["--dry-run", "set-receiver", "state"],
                     ["--dry-run", "set-receiver", "state", "--port", "0"],
                     ["--dry-run", "set-receiver", "state", "--ip", "239.1.2.3"],
                     ["--timeout", "nan", "--dry-run", "save"]]:
            with mock.patch.object(socket, "socket", side_effect=AssertionError("Unexpected socket")):
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertNotEqual(control.main(["--host", "127.0.0.1", "--target", "127.0.0.2"] + argv), 0)

    def test_duplicate_config_fields_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            path.write_text('{"host_ip":"127.0.0.1","host_ip":"127.0.0.2"}')
            args = control.parser().parse_args(["--config", str(path), "--dry-run", "save"])
            with self.assertRaises(control.ToolError):
                control.run(args)

    def test_local_address_and_port_errors_close_socket(self):
        connection = {"host_ip": "192.168.100.150", "local_port": 56001}
        for number, expected in [(errno.EADDRNOTAVAIL, "host_address_unavailable"),
                                 (errno.EADDRINUSE, "local_port_in_use")]:
            fake = mock.Mock()
            fake.bind.side_effect = OSError(number, "test bind failure")
            with mock.patch.object(socket, "socket", return_value=fake):
                with self.assertRaises(control.ToolError) as caught:
                    control.Client(connection)
                self.assertEqual(caught.exception.code, expected)
                fake.close.assert_called_once()
        for value in [1, True, None, "255.255.255.255", "0.0.0.0"]:
            with self.assertRaises(control.ToolError):
                control.ipv4(value)


class NetworkTests(unittest.TestCase):
    def write_imu(self, radar):
        with control.Client(radar.connection()) as client:
            return control.verified_write(client, 0x1C, lambda old: b"\0")

    def test_write_requires_save_and_matching_readback(self):
        with Radar() as radar:
            result, code = self.write_imu(radar)
            self.assertEqual(code, 0)
            self.assertEqual(result["status"], "saved_and_read_back")
            self.assertEqual(radar.values[0x1C], b"\0")
            self.assertEqual([cmd for cmd, _ in radar.rows], [control.QUERY, control.CONFIGURE, control.SAVE, control.QUERY])

    def test_ignored_write_is_failure_despite_successful_acks(self):
        with Radar("ignored_write") as radar:
            result, code = self.write_imu(radar)
            self.assertNotEqual(code, 0)
            self.assertIn("readback_mismatch", result["errors"])

    def test_rejected_configuration_still_gets_save_but_is_failure(self):
        with Radar("configure_rejected") as radar:
            result, code = self.write_imu(radar)
            self.assertNotEqual(code, 0)
            self.assertIn("configuration_rejected", result["errors"])
            self.assertEqual(result["steps"][1]["error_key"], "0x001C")
            self.assertEqual([cmd for cmd, _ in radar.rows], [control.QUERY, control.CONFIGURE, control.SAVE, control.QUERY])

    def test_timeout_after_send_still_gets_save_without_write_retry(self):
        with Radar("configure_timeout") as radar:
            result, code = self.write_imu(radar)
            self.assertNotEqual(code, 0)
            self.assertTrue(any("configuration_unconfirmed" in x for x in result["errors"]))
            self.assertEqual([cmd for cmd, _ in radar.rows], [control.QUERY, control.CONFIGURE, control.SAVE, control.QUERY])

    def test_save_rejection_and_identity_change_are_failures(self):
        for mode in ["save_rejected", "changed_identity"]:
            with self.subTest(mode=mode), Radar(mode) as radar:
                result, code = self.write_imu(radar)
                self.assertNotEqual(code, 0)
                self.assertTrue(result["errors"])

    def test_bad_baseline_never_writes(self):
        with Radar("query_rejected") as radar:
            with self.assertRaises(control.ToolError):
                self.write_imu(radar)
            self.assertEqual([cmd for cmd, _ in radar.rows], [control.QUERY])

    def test_noise_cannot_be_mistaken_for_ack(self):
        with Radar("noise") as radar:
            result, code = self.write_imu(radar)
            self.assertEqual(code, 0)
            self.assertEqual(result["readback"]["unsigned_le"], 0)

    def test_receiver_cli_preserves_unspecified_bytes(self):
        for stream, key in control.RECEIVERS.items():
            for option in ["port", "ip"]:
                with self.subTest(stream=stream, option=option), Radar() as radar:
                    old = radar.values[key]
                    with tempfile.TemporaryDirectory() as directory:
                        path = Path(directory) / "config.json"
                        path.write_text(json.dumps(radar.connection()))
                        argv = ["--config", str(path), "set-receiver", stream]
                        argv += ["--port", "58000"] if option == "port" else ["--ip", "192.168.100.151"]
                        with contextlib.redirect_stdout(io.StringIO()):
                            self.assertEqual(control.main(["--host", "127.0.0.1", "--target", "127.0.0.2"] + argv), 0)
                    expected = old[:4] + struct.pack("<H", 58000) + old[6:] if option == "port" else socket.inet_aton("192.168.100.151") + old[4:]
                    self.assertEqual(radar.values[key], expected)
                    self.assertEqual([cmd for cmd, _ in radar.rows], [control.QUERY, control.CONFIGURE, control.SAVE, control.QUERY])

    def test_info_and_standalone_save(self):
        with Radar() as radar, tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            path.write_text(json.dumps(radar.connection()))
            with contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(control.main(["--config", str(path), "info"]), 0)
            result = json.loads(output.getvalue())
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(control.main(["--config", str(path), "save"]), 0)
            self.assertEqual([cmd for cmd, _ in radar.rows], [control.QUERY, control.SAVE])


if __name__ == "__main__":
    unittest.main()
