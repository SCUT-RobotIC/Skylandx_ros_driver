#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""录制 SkylandX IMU 数据到 CSV 文件,支持姿态自动识别与标记.

这是 ROS Noetic/ROS1 版本,运行前需要 source ROS1 和工作空间环境。
"""

import argparse
import os
import sys

import numpy as np
import rospy
from sensor_msgs.msg import Imu

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pose_utils  # noqa: E402


class ImuCsvRecorder:
    """订阅 IMU 话题,把数据实时写入 CSV 文件,并自动识别姿态."""

    def __init__(self, imu_topic, duration_min, output, discard_sec=0.5,
                 detect_sec=3.0):
        self.duration_sec = duration_min * 60.0
        self.discard_sec = discard_sec
        self.detect_sec = detect_sec
        self.output = output
        self.start_time = None
        self.finished = False
        self.detected = False
        self.pose = None
        self.count = 0
        self.detect_buffer = []

        os.makedirs(os.path.dirname(os.path.abspath(output)), exist_ok=True)
        self.file = open(output, "w", newline="", encoding="utf-8")
        self.file.write("# SkylandX IMU CSV 记录\n")
        self.file.write(f"# topic: {imu_topic}\n")
        self.file.flush()

        self.subscriber = rospy.Subscriber(
            imu_topic, Imu, self.callback, queue_size=200)
        self.progress_timer = rospy.Timer(
            rospy.Duration(30.0), self.print_progress)

        rospy.loginfo("订阅 IMU 话题: %s", imu_topic)
        rospy.loginfo("预计录制 %.3g 分钟(丢弃前 %.3g 秒),输出: %s",
                      duration_min, discard_sec, output)
        rospy.loginfo("前 %.3g 秒用于姿态自动识别", detect_sec)
        rospy.loginfo("等待第一条 IMU 消息...")

    def _detect_pose(self):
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
            rospy.loginfo(
                "姿态识别: %s (加速度均值 x=%+.4f y=%+.4f z=%+.4f m/s^2)",
                pose or "unknown", acc[0], acc[1], acc[2])
        else:
            rospy.logwarn("检测窗口内样本不足,姿态标记为 unknown")
        self.pose = pose
        self.file.write(f"# pose: {pose or 'unknown'}\n")
        self.file.write("# columns: timestamp_sec, gyro_x, gyro_y, gyro_z "
                        "(rad/s), accel_x, accel_y, accel_z (m/s^2)\n")
        self.file.write("timestamp_sec,gyro_x,gyro_y,gyro_z,"
                        "accel_x,accel_y,accel_z\n")
        for elapsed, msg in self.detect_buffer:
            if elapsed >= self.discard_sec:
                self._write_row(elapsed, msg)
        self.detect_buffer.clear()
        self.file.flush()

    def _write_row(self, elapsed, msg):
        timestamp = self.start_time + elapsed
        self.file.write(
            f"{timestamp:.9f},"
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
        now = rospy.get_time()
        if self.start_time is None:
            self.start_time = now
            rospy.loginfo("收到第一条 IMU 消息,开始录制")
        elapsed = now - self.start_time
        if elapsed >= self.duration_sec:
            self.finish()
            return
        if not self.detected:
            self.detect_buffer.append((elapsed, msg))
            if elapsed >= self.detect_sec:
                self._detect_pose()
            return
        if elapsed >= self.discard_sec:
            self._write_row(elapsed, msg)

    def print_progress(self, _event):
        if self.finished or self.start_time is None:
            return
        elapsed = rospy.get_time() - self.start_time
        rospy.loginfo(
            "进度 %5.1f%% (%6.2f / %.2f 分钟),样本数 %d,姿态 %s",
            elapsed / self.duration_sec * 100.0, elapsed / 60.0,
            self.duration_sec / 60.0, self.count, self.pose or "识别中")

    def finish(self):
        if self.finished:
            return
        self.finished = True
        if not self.detected:
            self._detect_pose()
        self.file.flush()
        self.file.close()
        self.progress_timer.shutdown()
        rospy.loginfo("录制完成,共 %d 条样本(姿态: %s),已保存: %s",
                      self.count, self.pose or "unknown", self.output)


def main():
    parser = argparse.ArgumentParser(
        description="SkylandX IMU CSV 录制(支持姿态自动识别标记)")
    parser.add_argument("--imu-topic", default="/Skylandx/imu",
                        help="IMU 话题名")
    parser.add_argument("--duration-min", type=float, default=20.0,
                        help="录制时长(分钟),默认 20")
    parser.add_argument("--output", required=True, help="输出 CSV 文件路径")
    parser.add_argument("--discard-sec", type=float, default=0.5,
                        help="丢弃开头的秒数,默认 0.5")
    parser.add_argument("--detect-sec", type=float, default=3.0,
                        help="姿态识别窗口(秒),默认 3")
    args = parser.parse_args()
    if args.duration_min <= 0 or args.discard_sec < 0 or args.detect_sec <= 0:
        parser.error("录制时长和姿态检测时长必须大于 0,discard-sec 不能小于 0")

    rospy.init_node("c01_imu_csv_recorder")
    recorder = ImuCsvRecorder(args.imu_topic, args.duration_min,
                               args.output, args.discard_sec,
                               args.detect_sec)
    rate = rospy.Rate(20)
    try:
        while not rospy.is_shutdown() and not recorder.finished:
            rate.sleep()
    except KeyboardInterrupt:
        rospy.loginfo("收到 Ctrl+C,提前结束(已录数据已保存)")
    finally:
        recorder.finish()


if __name__ == "__main__":
    main()
