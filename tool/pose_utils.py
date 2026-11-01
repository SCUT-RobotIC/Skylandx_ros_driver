#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SkylandX IMU 姿态识别工具(不依赖 ROS).

根据静止状态下加速度计均值的主轴方向,识别设备当前摆放姿态
(哪一轴朝上/朝下),用于录制数据时写入姿态标记。
"""

import numpy as np

G = 9.80665  # 标准重力加速度 (m/s^2)


def detect_pose(accel_mean, g=G, thresh=0.85):
    """根据静止加速度均值自动识别 IMU 当前姿态.

    主轴 = |a| 最大的轴(接近 ±g 的轴):
      +x -> 'x_up', -x -> 'x_down', y/z 同理
    若所有轴 |a| 均小于 thresh*g(设备在晃动/摆放斜了),返回 None.

    Args:
        accel_mean: (3,) 数组,静止加速度均值 (m/s^2)
        g: 当地重力加速度
        thresh: 主轴分量占 g 的比例阈值

    Returns:
        姿态名('x_up'/'x_down'/'y_up'/'y_down'/'z_up'/'z_down')或 None
    """
    a = np.asarray(accel_mean, dtype=float).ravel()
    if a.size != 3:
        raise ValueError(f"accel_mean 必须是 3 维向量,实际 {a.size}")
    k = int(np.argmax(np.abs(a)))
    if abs(a[k]) < thresh * g:
        return None
    return "xyz"[k] + ("_up" if a[k] > 0 else "_down")
