#!/usr/bin/env python3
"""Offline protocol vectors and loopback-only device simulations (standard library)."""

import binascii
import copy
import json
from pathlib import Path
import re
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import unittest
import zlib


BINARY = str(Path(sys.argv.pop(1)).resolve())
SOURCE = Path(__file__).resolve().parents[1]


def frame(command, payload=b"", sequence=1, kind=0, sender=0):
    header = b"\xaa\x00" + struct.pack(
        "<HIHBB6s", 24 + len(payload), sequence, command, kind, sender, b"\0" * 6
    )
    return header + struct.pack(
        "<HI", binascii.crc_hqx(header, 0xFFFF), zlib.crc32(payload) if payload else 0
    ) + payload


def reply(request, payload=b"\0", **overrides):
    fields = {
        "command": struct.unpack_from("<H", request, 8)[0],
        "sequence": struct.unpack_from("<I", request, 4)[0],
        "kind": 1,
        "sender": 1,
    }
    fields.update(overrides)
    return frame(payload=payload, **fields)


def item(key, value):
    return struct.pack("<HH", key, len(value)) + value


def free_port(ip="127.0.0.1"):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((ip, 0))
        return sock.getsockname()[1]


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="skylandx-control-test-")
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / "config.yaml"
        self.config = {
            "connection": {
                "host_ip": "127.0.0.1",
                "target_ip": "127.0.0.2",
                "command_port": 56100,
                "local_port": free_port(),
                "timeout_ms": 180,
            },
            "commands": {"selected": {"type": "query"}},
        }

    def invoke(self, selected=None, dry=True, config=None, contents=None, extra=()):
        document = copy.deepcopy(self.config if config is None else config)
        if selected is not None:
            document["commands"]["selected"] = selected
        before = json.dumps(document) if contents is None else contents
        self.path.write_text(before)
        args = [BINARY, "--config", str(self.path), "--command", "selected", *extra]
        if dry:
            args.append("--dry-run")
        result = subprocess.run(args, cwd="/tmp", capture_output=True, text=True, timeout=5)
        self.assertEqual(self.path.read_text(), before, "Tool rewrote its YAML")
        return result

    def packet(self, command):
        result = self.invoke(command)
        self.assertEqual(result.returncode, 0, result.stderr)
        match = re.search(r"^packet_hex: (.*)$", result.stdout, re.MULTILINE)
        self.assertIsNotNone(match, result.stdout)
        return bytes.fromhex(match[1])

    def exchange(self, command, handler):
        errors = []
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
            server.bind(("127.0.0.2", 0))
            server.settimeout(2)
            self.config["connection"]["command_port"] = server.getsockname()[1]

            def worker():
                try:
                    request, peer = server.recvfrom(65536)
                    self.assertEqual(peer[0], "127.0.0.1")
                    # Independently check all outbound bytes, including CRC coverage.
                    self.assertEqual(
                        request,
                        frame(struct.unpack_from("<H", request, 8)[0], request[24:],
                              struct.unpack_from("<I", request, 4)[0]),
                    )
                    handler(server, request, peer)
                except Exception as error:
                    errors.append(error)

            thread = threading.Thread(target=worker, daemon=True)
            thread.start()
            result = self.invoke(command, dry=False)
            thread.join(3)
            self.assertFalse(thread.is_alive(), "Simulator did not finish")
            if errors:
                raise errors[0]
        return result

    def test_confirmed_catalog_and_groups(self):
        result=subprocess.run([BINARY,"--list-parameters"],capture_output=True,text=True,check=True)
        self.assertEqual(len(result.stdout.splitlines()),29)
        self.assertEqual(result.stdout.count("write=configurable"),4)
        self.assertEqual(result.stdout.count("write=query-only"),25)
        for group,count in [("all",29),("control",14),("status",15)]:
            body=self.packet({"type":"query","keys":group})[24:]
            self.assertEqual(struct.unpack_from("<H",body)[0],count)

    def test_supported_single_key_writes(self):
        for name,key in [("state_receiver",5),("pointcloud_receiver",6),("imu_receiver",7)]:
            params={name:{"ip":"192.0.2.10","host_port":58000}}
            value=socket.inet_aton("192.0.2.10")+struct.pack("<HH",58000,0)
            self.assertEqual(self.packet({"type":"set_parameters","parameters":params})[24:],
                             struct.pack("<HH",1,0)+item(key,value))
        for enabled in [False,True]:
            self.assertEqual(self.packet({"type":"set_imu_send","enabled":enabled})[-1],int(enabled))

    def test_excluded_commands_and_fields(self):
        for kind in ["discover","reboot","raw","set_point_send","set_work_mode","set_point_format"]:
            self.assertEqual(self.invoke({"type":kind}).returncode,2)
        for name in ["dual_emit","point_format","work_mode","lidar_network","fov0","frame_rate"]:
            self.assertEqual(self.invoke({"type":"set_parameters","parameters":{name:0}}).returncode,2)
        for key in [2,3,0x8001,0x800D]:
            self.assertEqual(self.invoke({"type":"query","keys":[key]}).returncode,2)
        self.assertEqual(self.invoke({"type":"set_parameters","parameters":{"imu_send":True,"imu_receiver":{"ip":"192.0.2.10","host_port":56401}}}).returncode,2)
        self.assertEqual(self.invoke({"type":"set_network","lidar":{"ip":"192.0.2.20"}}).returncode,2)

    def test_configuration_and_save_ack(self):
        for command,payload in [({"type":"set_imu_send","enabled":True},b"\0\0\0"),({"type":"save"},b"\0")]:
            result=self.exchange(command,lambda server,request,peer:server.sendto(reply(request,payload),peer))
            self.assertEqual(result.returncode,0,result.stderr)
        result=self.exchange({"type":"set_imu_send","enabled":True},lambda s,r,p:s.sendto(reply(r,b"\x20\x1c\0"),p))
        self.assertEqual(result.returncode,1)

    def test_query_checks_keys_lengths_and_crc(self):
        command={"type":"query","keys":[4,0x1C]}
        value=socket.inet_aton("192.0.2.20")+socket.inet_aton("255.255.255.0")+socket.inet_aton("192.0.2.1")
        body=b"\0\2\0"+item(0x1C,b"\1")+item(4,value)
        def handler(server,request,peer):
            bad=bytearray(reply(request,body));bad[-1]^=1
            server.sendto(bad,peer)
            server.sendto(reply(request,body,sequence=999999),peer)
            server.sendto(reply(request,body),peer)
        self.assertEqual(self.exchange(command,handler).returncode,0)
        for payload in [b"\0\1\0"+item(4,value),b"\0\2\0"+item(0x1C,b"\1")+item(4,b"short")]:
            self.assertEqual(self.exchange(command,lambda s,r,p:s.sendto(reply(r,payload),p)).returncode,1)

    def test_timeout_and_invalid_parameters(self):
        self.assertEqual(self.exchange({"type":"query","keys":[4]},lambda s,r,p:None).returncode,1)
        for params in [{"imu_send":"invalid"},{"imu_receiver":{"ip":"239.1.1.1","host_port":1}},
                       {"imu_receiver":{"ip":"192.0.2.10","host_port":0}},
                       {"imu_receiver":{"ip":"192.0.2.10","host_port":1,"lidar_port":56400}}]:
            self.assertEqual(self.invoke({"type":"set_parameters","parameters":params}).returncode,2)


if __name__=="__main__":
    unittest.main()
