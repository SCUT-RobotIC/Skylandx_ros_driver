#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""给 ROS1 bag 补写摆放姿态标记(正放/侧放/倒放).

姿态写入 bag 旁边的 ``<name>.bag.pose.yaml`` 文件,不修改 bag 内容。

用法:
    python3 mark_bag_pose.py --bag record/lidar_imu_20260912_131408.bag --pose z_up
    python3 mark_bag_pose.py --bag record/lidar_imu_20260912_131408.bag --auto
    python3 mark_bag_pose.py --bag record/lidar_imu_20260912_131408.bag --query
"""

import argparse
import os
import sys
import time

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pose_utils  # noqa: E402
from bag_utils import extract_imu_from_bag, resolve_bag_path  # noqa: E402

POSE_LABELS = {
    "z_up": "正放(Z 轴朝上)",
    "z_down": "倒放(Z 轴朝下)",
    "x_up": "侧放(X 轴朝上)",
    "x_down": "侧放(X 轴朝下)",
    "y_up": "侧放(Y 轴朝上)",
    "y_down": "侧放(Y 轴朝下)",
}


def pose_info_path(bag):
    bag_path = resolve_bag_path(bag)
    return bag_path + ".pose.yaml"


def read_pose_info(bag):
    path = pose_info_path(bag)
    if not os.path.isfile(path):
        return None
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def write_pose_info(bag, pose, method):
    bag_path = resolve_bag_path(bag)
    info = {
        "bag": os.path.basename(bag_path),
        "pose": pose,
        "label": POSE_LABELS.get(pose, ""),
        "method": method,
        "marked_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    path = bag_path + ".pose.yaml"
    with open(path, "w", encoding="utf-8") as f:
        f.write("# 设备摆放姿态标记(由 mark_bag_pose.py / record_tool.sh 写入)\n")
        f.write("# 仅作数据记录参考,不影响 ROS1 rosbag 播放\n")
        yaml.safe_dump(info, f, allow_unicode=True, sort_keys=False)
    return path


def auto_detect(bag, imu_topic="/Skylandx/imu"):
    """取 bag 中 IMU 数据最静止的窗口均值识别姿态."""
    ts, gyro, accel = extract_imu_from_bag(bag, imu_topic)
    n = len(ts)
    if n < 20:
        return None
    positive_dt = np.diff(ts)
    positive_dt = positive_dt[positive_dt > 0]
    dt = float(np.median(positive_dt)) if len(positive_dt) else 0.005
    win = max(int(10.0 / dt), 100)
    win = min(win, n)
    step = max(win // 2, 1)
    best_mean, best_gyro_norm = None, None
    for start in range(0, max(n - win + 1, 1), step):
        window_gyro = gyro[start:start + win]
        window_accel = accel[start:start + win]
        gnorm = np.linalg.norm(window_gyro, axis=1).mean()
        if best_gyro_norm is None or gnorm < best_gyro_norm:
            best_gyro_norm = gnorm
            best_mean = window_accel.mean(axis=0)
    if best_gyro_norm is None or best_gyro_norm > 0.05:
        return None
    return pose_utils.detect_pose(best_mean)


def main():
    parser = argparse.ArgumentParser(
        description="给 ROS1 rosbag 补写摆放姿态标记(正放/侧放/倒放)")
    parser.add_argument("--bag", required=True, help="ROS1 .bag 文件")
    parser.add_argument("--pose", choices=sorted(POSE_LABELS),
                        help="手动指定姿态")
    parser.add_argument("--auto", action="store_true",
                        help="自动检测 bag 静止段姿态")
    parser.add_argument("--query", action="store_true",
                        help="仅查询并打印已有标记")
    parser.add_argument("--imu-topic", default="/Skylandx/imu",
                        help="IMU 话题(默认 /Skylandx/imu)")
    args = parser.parse_args()

    try:
        bag_path = resolve_bag_path(args.bag)
    except (ValueError, RuntimeError) as exc:
        print(f"[错误] {exc}")
        return 1

    if args.query:
        info = read_pose_info(bag_path)
        if info:
            print(f"pose: {info.get('pose')}  ({info.get('label', '')})")
            print(f"method: {info.get('method')}   标记时间: {info.get('marked_at')}")
        else:
            print("[无标记] 该 rosbag 尚未标记摆放姿态")
        return 0

    pose = args.pose
    if pose is None and args.auto:
        print("[信息] 正在检测 bag 静止段姿态 ...")
        try:
            pose = auto_detect(bag_path, args.imu_topic)
        except (RuntimeError, ValueError) as exc:
            print(f"[错误] 无法读取 IMU: {exc}")
            return 1
        if pose is None:
            print("[错误] 自动检测失败(数据全程晃动或 IMU 数据不足)")
            print("       可用 --pose z_up 等方式手动指定")
            return 1
    if pose is None:
        print("[错误] 请指定 --pose <姿态> 或 --auto")
        print("       可选: " + ", ".join(sorted(POSE_LABELS)))
        return 1

    try:
        path = write_pose_info(bag_path, pose,
                               "manual" if args.pose else "auto")
    except (OSError, ValueError) as exc:
        print(f"[错误] 写入姿态标记失败: {exc}")
        return 1
    print(f"[完成] 已标记姿态: {pose} ({POSE_LABELS[pose]})")
    print(f"       写入: {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
