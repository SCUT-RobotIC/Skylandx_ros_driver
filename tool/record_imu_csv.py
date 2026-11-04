#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""录制 SkylandX IMU 数据到 CSV 文件,支持姿态自动识别与标记.

用法:
    # 普通录制(自动识别姿态并写入 CSV 注释头)
    python3 record_imu_csv.py --imu-topic /skylandx/imu \
        --duration-min 20 --output record/imu_20260912_120000.csv

姿态标记:
    开始录制后先收集 --detect-sec 秒数据,依据加速度计主轴方向自动识别
    当前姿态(x/y/z 哪一轴朝上或朝下),写入 CSV 注释头 `# pose: z_up`。

CSV 格式(# 开头为注释行):
    # SkylandX IMU CSV 记录
    # topic: /skylandx/imu
    # pose: z_up
    # columns: timestamp_sec, gyro_x, gyro_y, gyro_z (rad/s), accel_x, accel_y, accel_z (m/s^2)
    timestamp_sec,gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z
    1789.000000000,0.001,...

支持 Ctrl+C 提前结束(已录数据仍会保存)。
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
import pose_utils


class RecorderDone(Exception):
    """录制完成信号:从回调线程抛出以中断 spin,避免在回调中直接
    rclpy.shutdown() 造成死锁。"""


class ImuCsvRecorder(Node):
    """订阅 IMU 话题,把数据实时写入 CSV 文件,并自动识别/标记姿态."""

    def __init__(self, imu_topic, duration_min, output, discard_sec=0.5,
                 detect_sec=3.0):
        super().__init__("skylandx_imu_csv_recorder")
        self.duration_sec = duration_min * 60.0
        self.discard_sec = discard_sec
        self.detect_sec = detect_sec
        self.output = output
        self.start_time = None
        self.finished = False
        self.detected = False
        self.pose = None
        self.count = 0
        self.detect_buffer = []  # [(elapsed_sec, msg), ...]

        os.makedirs(os.path.dirname(os.path.abspath(output)), exist_ok=True)
        self.file = open(output, "w", newline="", encoding="utf-8")
        self.file.write("# SkylandX IMU CSV 记录\n")
        self.file.write(f"# topic: {imu_topic}\n")
        self.file.flush()

        self.subscription = self.create_subscription(
            Imu, imu_topic, self.callback, QoSPresetProfiles.SENSOR_DATA.value)
        self.progress_timer = self.create_timer(30.0, self.print_progress)

        self.get_logger().info(f"订阅 IMU 话题: {imu_topic}")
        self.get_logger().info(
            f"预计录制 {duration_min} 分钟(丢弃前 {discard_sec} 秒),输出: {output}")
        self.get_logger().info(f"前 {detect_sec} 秒用于姿态自动识别")
        self.get_logger().info("等待第一条 IMU 消息...")

    def _detect_pose(self):
        """用缓存数据识别姿态,写 CSV 头并回写缓存数据."""
        if self.detected:
            return
        self.detected = True
        pose = None
        if len(self.detect_buffer) >= 10:
            acc = np.mean(
                [[m.linear_acceleration.x, m.linear_acceleration.y,
                  m.linear_acceleration.z] for _, m in self.detect_buffer],
                axis=0)
            pose = pose_utils.detect_pose(acc)
            self.get_logger().info(
                f"姿态识别: {pose}  (加速度均值 x={acc[0]:+.4f} "
                f"y={acc[1]:+.4f} z={acc[2]:+.4f} m/s^2)")
        else:
            self.get_logger().warn("检测窗口内样本不足,姿态标记为 unknown")
        self.pose = pose
        self.file.write(f"# pose: {pose or 'unknown'}\n")
        self.file.write("# columns: timestamp_sec, gyro_x, gyro_y, gyro_z "
                        "(rad/s), accel_x, accel_y, accel_z (m/s^2)\n")
        self.file.write("timestamp_sec,gyro_x,gyro_y,gyro_z,"
                        "accel_x,accel_y,accel_z\n")
        for elapsed, msg in self.detect_buffer:
            if elapsed < self.discard_sec:
                continue
            self._write_row(elapsed, msg)
        self.detect_buffer.clear()
        self.file.flush()

    def _write_row(self, elapsed, msg):
        t = self.start_time.nanoseconds * 1e-9 + elapsed
        self.file.write(
            f"{t:.9f},"
            f"{msg.angular_velocity.x:.9e},"
            f"{msg.angular_velocity.y:.9e},"
            f"{msg.angular_velocity.z:.9e},"
            f"{msg.linear_acceleration.x:.9e},"
            f"{msg.linear_acceleration.y:.9e},"
            f"{msg.linear_acceleration.z:.9e}\n")
        self.count += 1

    def callback(self, msg):
        if self.finished:
            return
        now = self.get_clock().now()
        if self.start_time is None:
            self.start_time = now
            self.get_logger().info("收到第一条 IMU 消息,开始录制")
        elapsed = (now - self.start_time).nanoseconds * 1e-9
        if elapsed >= self.duration_sec:
            self.finish()
            return
        if not self.detected:
            self.detect_buffer.append((elapsed, msg))
            if elapsed >= self.detect_sec:
                self._detect_pose()
            return
        if elapsed < self.discard_sec:
            return
        self._write_row(elapsed, msg)

    def print_progress(self):
        if self.finished or self.start_time is None:
            return
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
        self.get_logger().info(
            f"进度 {elapsed / self.duration_sec * 100.0:5.1f}%  "
            f"({elapsed / 60.0:6.2f} / {self.duration_sec / 60.0:.2f} 分钟), "
            f"样本数 {self.count},姿态 {self.pose or '识别中'}")

    def finish(self):
        if self.finished:
            return
        self.finished = True
        if not self.detected:
            self._detect_pose()
        self.file.flush()
        self.file.close()
        self.get_logger().info(
            f"录制完成,共 {self.count} 条样本(姿态: {self.pose}),已保存: {self.output}")
        # 在订阅回调线程中调用 rclpy.shutdown() 可能死锁,
        # 改为抛出异常中断 rclpy.spin,由主线程统一清理
        raise RecorderDone()


def main():
    parser = argparse.ArgumentParser(description="SkylandX IMU CSV 录制(支持姿态自动识别标记)")
    parser.add_argument("--imu-topic", default="/skylandx/imu", help="IMU 话题名")
    parser.add_argument("--duration-min", type=float, default=20.0,
                        help="录制时长(分钟),默认 20")
    parser.add_argument("--output", required=True, help="输出 CSV 文件路径")
    parser.add_argument("--discard-sec", type=float, default=0.5,
                        help="丢弃开头的秒数,默认 0.5")
    parser.add_argument("--detect-sec", type=float, default=3.0,
                        help="姿态识别窗口(秒),默认 3")
    args = parser.parse_args()

    rclpy.init()
    node = ImuCsvRecorder(args.imu_topic, args.duration_min,
                          args.output, args.discard_sec,
                          args.detect_sec)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("收到 Ctrl+C,提前结束(已录数据已保存)")
        try:
            node.finish()
        except RecorderDone:
            pass
    except RecorderDone:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
