/**
 * This file is part of SkylandX driver.
 * Copyright (C) 2025  Yingjie Huang
 * Copyright (C) 2026  SCUT-RobotIC
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#pragma once

#define ASIO_NO_DEPRECATED
#include <array>
#include <asio.hpp>
#include <atomic>
#include <cstdint>
#include <functional>
#include <vector>

namespace skylandx_ros_driver {

    /// 单个雷达点(已转换为 SI 单位:米/反射率 0-255)
    struct Point {
        double timestamp;  // 秒(点级时间戳,包内线性插值)
        float x, y, z;     // 米
        float intensity;   // 反射率
    };

    /// 单帧 IMU 测量(角速度 rad/s,加速度 m/s^2,协议中 g 已换算)
    struct ImuMsg {
        double timestamp;
        float angular_velocity_x;
        float angular_velocity_y;
        float angular_velocity_z;
        float linear_acceleration_x;
        float linear_acceleration_y;
        float linear_acceleration_z;
    };

    struct IpAddressHasher {
        std::size_t operator()(const asio::ip::address &addr) const noexcept;
    };

    /// UDP 通信驱动:监听主机 IP 的 56301(点云)/ 56401(IMU)端口,
    /// 按数据包源地址自动识别雷达 IP,支持多台雷达同时工作。
    ///
    /// 只依赖 standalone asio 的**回调式**异步接口(不用协程),
    /// 因此 C++17 + Ubuntu 20.04 自带的 asio 1.12 即可编译,
    /// ROS 1 Noetic 与 ROS 2 Foxy 共用同一份实现。
    class skylandx_driver {
    public:
        using PointCloudCallback = std::function<void(const asio::ip::address &lidar_ip, const std::vector<Point> &points)>;
        using ImuCallback = std::function<void(const asio::ip::address &lidar_ip, const ImuMsg &imu_msg)>;

    private:
        std::atomic<bool> is_running{true};
        asio::ip::address host_ip;
        asio::ip::udp::socket receive_pointcloud_socket;
        asio::ip::udp::socket receive_imu_socket;

        // 每个 socket 独立缓冲区/发送端,回调在 io_context 线程内串行执行
        std::array<uint8_t, 2048> pointcloud_buffer{};
        std::array<uint8_t, 2048> imu_buffer{};
        asio::ip::udp::endpoint pointcloud_sender;
        asio::ip::udp::endpoint imu_sender;

        PointCloudCallback on_receive_pointcloud;
        ImuCallback on_receive_imu;

        void do_receive_pointcloud();

        void do_receive_imu();

        void handle_pointcloud(const asio::error_code &error_code, std::size_t bytes_transferred);

        void handle_imu(const asio::error_code &error_code, std::size_t bytes_transferred);

    public:
        skylandx_driver(asio::io_context &io_context,
                  const asio::ip::address &host_ip,
                  PointCloudCallback on_receive_pointcloud,
                  ImuCallback on_receive_imu);

        ~skylandx_driver();

        void stop();
    };

}// namespace skylandx_ros_driver
