#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS1 rosbag 中的 IMU 数据读取工具.

依赖 ROS Noetic 的 ``rosbag`` 和 ``sensor_msgs`` Python 模块,支持单个
``.bag`` 文件,以及只包含一个 ROS1 bag 的目录。
"""

import glob
import os

import numpy as np
import rosbag


def resolve_bag_path(path):
    """把文件或只含一个 bag 的目录解析为 ROS1 bag 文件路径."""
    path = os.path.abspath(os.path.expanduser(path))
    if os.path.isfile(path):
        if not path.endswith(".bag"):
            raise ValueError(f"不是 ROS1 .bag 文件: {path}")
        return path
    if os.path.isdir(path):
        bags = sorted(glob.glob(os.path.join(path, "*.bag")))
        if len(bags) == 1:
            return bags[0]
        if not bags:
            raise ValueError(f"目录中未找到 ROS1 .bag 文件: {path}")
        raise ValueError(f"目录中有多个 .bag 文件,请直接指定文件: {path}")
    raise ValueError(f"找不到 bag: {path}")


def extract_imu_from_bag(bag_path, imu_topic=None):
    """提取 bag 中的 IMU 数据,返回 ``(stamps, gyro, accel)`` 数组."""
    bag_path = resolve_bag_path(bag_path)
    stamps, gyro, accel = [], [], []
    with rosbag.Bag(bag_path, "r") as bag:
        if imu_topic is None:
            topics = bag.get_type_and_topic_info().topics
            candidates = [name for name, info in topics.items()
                          if info.msg_type == "sensor_msgs/Imu"]
            if not candidates:
                raise RuntimeError("bag 中未找到 sensor_msgs/Imu 话题")
            if len(candidates) > 1:
                print(f"[提示] bag 中有多个 IMU 话题,使用第一个: {candidates[0]}")
            imu_topic = candidates[0]

        found_topic = False
        for _, msg, record_time in bag.read_messages(topics=[imu_topic]):
            found_topic = True
            header_stamp = getattr(getattr(msg, "header", None), "stamp", None)
            stamp = header_stamp.to_sec() if header_stamp else 0.0
            if stamp <= 0.0:
                stamp = record_time.to_sec()
            stamps.append(stamp)
            gyro.append((msg.angular_velocity.x,
                         msg.angular_velocity.y,
                         msg.angular_velocity.z))
            accel.append((msg.linear_acceleration.x,
                          msg.linear_acceleration.y,
                          msg.linear_acceleration.z))

    if not found_topic:
        raise RuntimeError(f"bag 中未找到话题: {imu_topic}")
    if len(stamps) < 10:
        raise RuntimeError(f"bag 中 IMU 样本数太少({len(stamps)})")

    stamps = np.asarray(stamps, dtype=np.float64)
    order = np.argsort(stamps)
    return (stamps[order],
            np.asarray(gyro, dtype=np.float64)[order],
            np.asarray(accel, dtype=np.float64)[order])
