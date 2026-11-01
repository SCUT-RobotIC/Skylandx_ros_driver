#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""rosbag2 数据读取工具(不依赖 ROS).

直接解析 rosbag2(sqlite3 存储插件)的 .db3 文件与 CDR 序列化,
无需安装 rosbags 等额外 Python 包。
"""

import glob
import os
import sqlite3
import struct

import numpy as np
import yaml


def _cdr_body_offset(data):
    """跳过 CDR encapsulation 头,返回消息体起始偏移.

    rosbag2 存储的 CDR 数据前 4 字节为封装头:
      CDR_LE: 00 01 00 00(小端,Fast DDS 默认)
      CDR_BE: 00 00 00 00(大端)
    """
    if len(data) < 4:
        return 0
    enc = data[:4]
    if enc == b"\x00\x01\x00\x00":
        return 4
    if enc == b"\x00\x00\x00\x00":
        raise ValueError("CDR_BE(大端)格式暂不支持")
    if enc in (b"\x00\x02\x00\x00", b"\x00\x03\x00\x00"):
        raise ValueError("PL_CDR 格式暂不支持")
    if enc in (b"\x00\x06\x00\x00", b"\x00\x07\x00\x00"):
        raise ValueError("CDR2 格式暂不支持")
    return 0  # 无封装头,直接按 CDR 解析


def parse_imu_cdr(data):
    """按 CDR 小端规则解析 sensor_msgs/msg/Imu.

    不同 rmw 实现中 double 的对齐方式不同(Fast DDS 实测为 4 字节,
    CycloneDDS 等为 8 字节),先按 4 字节对齐解析,若数值不合理再按
    8 字节对齐重试。

    Returns:
        (stamp_sec, (gx, gy, gz), (ax, ay, az))
    """
    for align8 in (False, True):
        try:
            return _parse_imu_cdr(data, align8)
        except (struct.error, ValueError):
            continue
    raise ValueError("无法解析 IMU CDR 数据")


def _parse_imu_cdr(data, align8):
    if len(data) < 320:
        raise ValueError(f"数据长度异常: {len(data)}")
    off = _cdr_body_offset(data)
    # header.stamp: sec (int32) + nanosec (uint32)
    sec, nanosec = struct.unpack_from("<iI", data, off)
    off += 8
    # header.frame_id: uint32 长度 + 字符串(含 null 终止,4 字节对齐)
    (flen,) = struct.unpack_from("<I", data, off)
    off += 4 + flen
    off = (off + 3) & ~3
    if align8:
        off = (off + 7) & ~7
    # orientation (4 x float64) —— 跳过
    off += 32
    # orientation_covariance (9 x float64) —— 跳过
    off += 72
    # angular_velocity (3 x float64)
    av = struct.unpack_from("<3d", data, off)
    off += 24
    # angular_velocity_covariance (9 x float64) —— 跳过
    off += 72
    # linear_acceleration (3 x float64)
    la = struct.unpack_from("<3d", data, off)
    # 合理性校验:静止/常规运动下角速度与加速度不可能超出该范围
    if any(abs(v) > 100.0 for v in av) or any(abs(v) > 500.0 for v in la):
        raise ValueError("解析出的 IMU 数值异常,可能对齐方式不匹配")
    return sec + nanosec * 1e-9, av, la


def extract_imu_from_bag(bag_dir, imu_topic=None):
    """提取 bag 中的 IMU 数据,返回 (stamps, gyro, accel) numpy 数组."""
    meta_path = os.path.join(bag_dir, "metadata.yaml")
    if not os.path.isfile(meta_path):
        raise ValueError(f"目录中未找到 metadata.yaml,不是有效的 rosbag: {bag_dir}")
    with open(meta_path, encoding="utf-8") as f:
        meta = yaml.safe_load(f) or {}
    info = meta.get("rosbag2_bagfile_information", {})
    storage_id = info.get("storage_identifier", "sqlite3")
    if storage_id != "sqlite3":
        raise RuntimeError(
            f"暂不支持存储格式: {storage_id},仅支持默认的 sqlite3/CDR 格式")

    db_files = sorted(glob.glob(os.path.join(bag_dir, "*.db3")))
    if not db_files:
        raise RuntimeError("bag 目录中未找到 .db3 文件")

    stamps, rel_ts, gyro, accel = [], [], [], []
    for db in db_files:
        con = sqlite3.connect(db)
        cur = con.cursor()
        if imu_topic:
            cur.execute("SELECT id FROM topics WHERE name = ?", (imu_topic,))
        else:
            cur.execute(
                "SELECT id, name FROM topics "
                "WHERE type = 'sensor_msgs/msg/Imu' ORDER BY id")
        rows = cur.fetchall()
        if not rows:
            con.close()
            continue
        if not imu_topic and len(rows) > 1:
            print(f"[提示] bag 中有多个 IMU 话题,使用第一个: {rows[0][1]}")
        topic_id = rows[0][0]
        for _, _, ts, data in cur.execute(
                "SELECT id, topic_id, timestamp, data "
                "FROM messages WHERE topic_id = ?", (topic_id,)):
            try:
                s, av, la = parse_imu_cdr(data)
            except Exception:
                continue
            stamps.append(s)
            rel_ts.append(ts)
            gyro.append(av)
            accel.append(la)
        con.close()

    if len(stamps) < 100:
        raise RuntimeError(
            f"bag 中 IMU 样本数太少({len(stamps)}),请确认录制时包含 IMU 话题")

    stamps = np.asarray(stamps, dtype=np.float64)
    # 若 CDR 内的时间戳无效(全部为 0),回退到 bag 内部相对时间戳
    if stamps.max() <= 0.0:
        stamps = np.asarray(rel_ts, dtype=np.float64) * 1e-9
    order = np.argsort(stamps)
    return (stamps[order],
            np.asarray(gyro, dtype=np.float64)[order],
            np.asarray(accel, dtype=np.float64)[order])
