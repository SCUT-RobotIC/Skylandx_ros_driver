#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""给已有 rosbag 补写摆放姿态标记(正放/侧放/倒放)。

在 bag 目录内写入 pose_info.yaml(不影响 rosbag2 正常读取)。

用法:
    # 手动指定姿态
    python3 mark_bag_pose.py --bag record/lidar_imu_20260912_131408 --pose z_up

    # 自动检测:用 bag 中静止段 IMU 数据识别姿态
    python3 mark_bag_pose.py --bag record/lidar_imu_20260912_131408 --auto

    # 查询已有标记
    python3 mark_bag_pose.py --bag record/lidar_imu_20260912_131408 --query
"""

import argparse
import os
import sys
import time

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pose_utils  # noqa: E402
from bag_utils import extract_imu_from_bag  # noqa: E402

POSE_LABELS = {
    "z_up": "正放(Z 轴朝上)",
    "z_down": "倒放(Z 轴朝下)",
    "x_up": "侧放(X 轴朝上)",
    "x_down": "侧放(X 轴朝下)",
    "y_up": "侧放(Y 轴朝上)",
    "y_down": "侧放(Y 轴朝下)",
}


def read_pose_info(bag_dir):
    path = os.path.join(bag_dir, "pose_info.yaml")
    if not os.path.isfile(path):
        return None
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def write_pose_info(bag_dir, pose, method):
    info = {
        "pose": pose,
        "label": POSE_LABELS.get(pose, ""),
        "method": method,
        "marked_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    path = os.path.join(bag_dir, "pose_info.yaml")
    with open(path, "w", encoding="utf-8") as f:
        f.write("# 设备摆放姿态标记(由 mark_bag_pose.py / record_tool.sh 写入)\n")
        f.write("# 仅作数据记录参考,不影响 rosbag2 播放\n")
        yaml.safe_dump(info, f, allow_unicode=True, sort_keys=False)
    return path


def auto_detect(bag_dir, imu_topic="/skylandx/imu"):
    """取 bag 中 IMU 数据最静止的 10 秒段均值识别姿态."""
    ts, gyro, accel = extract_imu_from_bag(bag_dir, imu_topic)
    n = len(ts)
    if n < 200:
        return None
    dt = float(np.median(np.diff(ts[ts > 0]))) if len(ts) > 1 else 0.005
    win = max(int(10.0 / dt), 100)
    best_mean, best_gyro_norm = None, None
    for start in range(0, n - win, win // 2):
        g = gyro[start:start + win]
        gnorm = np.linalg.norm(g, axis=1).mean()
        if best_gyro_norm is None or gnorm < best_gyro_norm:
            best_gyro_norm = gnorm
            best_mean = accel[start:start + win].mean(axis=0)
    if best_gyro_norm is None or best_gyro_norm > 0.05:
        # 数据全程都在晃动,无法可靠识别
        return None
    return pose_utils.detect_pose(best_mean)


def main():
    parser = argparse.ArgumentParser(
        description="给 rosbag 补写摆放姿态标记(正放/侧放/倒放)")
    parser.add_argument("--bag", required=True, help="rosbag 目录")
    parser.add_argument("--pose", choices=sorted(POSE_LABELS),
                        help="手动指定姿态")
    parser.add_argument("--auto", action="store_true",
                        help="自动检测 bag 静止段姿态")
    parser.add_argument("--query", action="store_true",
                        help="仅查询并打印已有标记")
    parser.add_argument("--imu-topic", default="/skylandx/imu",
                        help="IMU 话题(默认 /skylandx/imu)")
    args = parser.parse_args()

    if not os.path.isfile(os.path.join(args.bag, "metadata.yaml")):
        print(f"[错误] 不是有效的 rosbag 目录: {args.bag}")
        return 1

    if args.query:
        info = read_pose_info(args.bag)
        if info:
            print(f"pose: {info.get('pose')}  ({info.get('label', '')})")
            print(f"method: {info.get('method')}   标记时间: {info.get('marked_at')}")
        else:
            print("[无标记] 该 rosbag 尚未标记摆放姿态")
        return 0

    pose = args.pose
    if pose is None and args.auto:
        print("[信息] 正在检测 bag 静止段姿态 ...")
        pose = auto_detect(args.bag, args.imu_topic)
        if pose is None:
            print("[错误] 自动检测失败(数据全程晃动或 IMU 数据不足)")
            print("       可用 --pose z_up 等方式手动指定")
            return 1
    if pose is None:
        print("[错误] 请指定 --pose <姿态> 或 --auto")
        print("       可选: " + ", ".join(sorted(POSE_LABELS)))
        return 1

    path = write_pose_info(args.bag, pose,
                           "manual" if args.pose else "auto")
    print(f"[完成] 已标记姿态: {pose} ({POSE_LABELS[pose]})")
    print(f"       写入: {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
