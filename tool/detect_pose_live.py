#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实时订阅 IMU 话题,识别设备当前摆放姿态(正放/侧放/倒放).

用法:
    python3 detect_pose_live.py --imu-topic /skylandx/imu --seconds 3

退出码:
    0  识别成功,打印姿态名(如 z_up / x_down)
    1  无法识别(数据不足或设备在晃动)
    2  话题不可用
"""

import argparse
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from sensor_msgs.msg import Imu

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pose_utils  # noqa: E402


class PoseDetector(Node):
    def __init__(self, imu_topic, seconds):
        super().__init__("skylandx_pose_detector")
        self.seconds = seconds
        self.acc_buffer = []
        self.finished = False
        self.got_message = False
        self.subscription = self.create_subscription(
            Imu, imu_topic, self.callback, QoSPresetProfiles.SENSOR_DATA.value)
        self.timer = self.create_timer(seconds, self.finish)

    def callback(self, msg):
        self.got_message = True
        self.acc_buffer.append([msg.linear_acceleration.x,
                                msg.linear_acceleration.y,
                                msg.linear_acceleration.z])

    def finish(self):
        self.finished = True

    def detect(self):
        if not self.got_message:
            return None, None
        if len(self.acc_buffer) < 10:
            return None, np.mean(self.acc_buffer, axis=0)
        # 取后 2/3 段(前段可能包含摆放动作),并剔除模长明显异常的点
        acc = np.asarray(self.acc_buffer)
        acc = acc[int(len(acc) * 1 // 3):]
        norms = np.linalg.norm(acc, axis=1)
        med = np.median(norms)
        acc = acc[np.abs(norms - med) < 0.3]
        if len(acc) < 10:
            return None, np.mean(self.acc_buffer, axis=0)
        accel_mean = acc.mean(axis=0)
        return pose_utils.detect_pose(accel_mean), accel_mean


def main():
    parser = argparse.ArgumentParser(
        description="识别 IMU 设备当前摆放姿态(正放/侧放/倒放)")
    parser.add_argument("--imu-topic", default="/skylandx/imu",
                        help="IMU 话题(默认 /skylandx/imu)")
    parser.add_argument("--seconds", type=float, default=3.0,
                        help="检测时长秒数(默认 3)")
    args = parser.parse_args()

    rclpy.init()
    node = PoseDetector(args.imu_topic, args.seconds)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    pose, accel_mean = node.detect()
    node.destroy_node()
    rclpy.shutdown()

    if not node.got_message:
        print(f"[错误] {args.seconds} 秒内未收到 IMU 消息,请检查话题 "
              f"{args.imu_topic}", file=sys.stderr)
        return 2
    if accel_mean is not None:
        print(f"[信息] 加速度均值 x={accel_mean[0]:+.4f} "
              f"y={accel_mean[1]:+.4f} z={accel_mean[2]:+.4f} m/s²",
              file=sys.stderr)
    if pose is None:
        print("[警告] 无法识别姿态(设备在晃动或摆放倾斜?)", file=sys.stderr)
        return 1
    print(pose)
    return 0


if __name__ == "__main__":
    sys.exit(main())
