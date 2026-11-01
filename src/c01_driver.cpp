/**
 * This file is part of C01 driver.
 * Copyright (C) 2025  Yingjie Huang
 * Copyright (C) 2026  SCUT-RobotIC
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#define _USE_MATH_DEFINES
#include "c01_driver.h"
#include <chrono>
#include <cmath>

namespace c01_driver {

    enum DataType : std::uint8_t {
        kC01LidarImuData = 0,
        kC01LidarCartesianCoordinateHighData = 0x01,
        kC01LidarCartesianCoordinateLowData = 0x02,
        kC01LidarSphericalCoordinateData = 0x03
    };

    enum TimestampType : std::uint8_t {
        kTimestampTypeNoSync = 0,   // 没有同步信号
        kTimestampTypeGptpOrPtp = 1,// gPTP 或 PTP 同步模式
        kTimestampTypeGps = 2       // GPS 同步模式
    };

#pragma pack(1)

    struct DataHeader {
        uint8_t version;        // 包协议版本：当前为0
        uint16_t length;        // 整个UDP数据段长度
        uint16_t time_interval; // 帧内点云采样时间(单位0.1us)；这帧点云数据中最后一个点减去第一个点时间
        uint16_t dot_num;       // 当前UDP包的点数目
        uint16_t udp_cnt;       // 点云UDP包计数，每个UDP包依次加1，点云帧起始包清0
        uint8_t frame_cnt;      // 点云帧计数，每帧点云(10Hz/15Hz等)依次加1
        DataType data_type;     // 数据类型
        TimestampType time_type;// 时间戳类型
        uint8_t reserved[12];   // 保留
        uint32_t crc32;         // timestamp+点云数据校验码，使用CRC-32算法
        uint64_t timestamp;     // 点云时间戳，单位: ns
    };

    struct Imu {
        float angular_velocity_x;
        float angular_velocity_y;
        float angular_velocity_z;
        float linear_acceleration_x;
        float linear_acceleration_y;
        float linear_acceleration_z;
    };

    struct CartesianHighPoint {
        int32_t x;           // unit:mm
        int32_t y;           // unit:mm
        int32_t z;           // unit:mm
        uint8_t reflectivity;// 反射率
        uint8_t tag;         // 标签
    };

    struct CartesianLowPoint {
        int16_t x;           // unit:cm
        int16_t y;           // unit:cm
        int16_t z;           // unit:cm
        uint8_t reflectivity;// 反射率
        uint8_t tag;         // 标签
    };

    struct SphericalPoint {
        uint32_t depth;      // 深度
        uint16_t theta;      // 天顶角[0, 18000], Unit: 0.01 度
        uint16_t phi;        // 方位角[0, 36000], Unit: 0.01 度
        uint8_t reflectivity;// 反射率
        uint8_t tag;         // 标签
    };

#pragma pack()

    void combine_4_bytes(std::size_t &seed, const unsigned char *bytes) {
        // boost::hash_combine 算法的内联实现,用于 IPv6 地址哈希
        const std::size_t bytes_hash =
                (static_cast<std::size_t>(bytes[0]) << 24) |
                (static_cast<std::size_t>(bytes[1]) << 16) |
                (static_cast<std::size_t>(bytes[2]) << 8) |
                (static_cast<std::size_t>(bytes[3]));
        seed ^= bytes_hash + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    }

    std::size_t IpAddressHasher::operator()(const asio::ip::address &addr) const noexcept {
        if (addr.is_v4()) {
            return std::hash<unsigned int>()(addr.to_v4().to_uint());
        } else {
            const asio::ip::address_v6::bytes_type bytes = addr.to_v6().to_bytes();
            std::size_t result = static_cast<std::size_t>(addr.to_v6().scope_id());
            combine_4_bytes(result, &bytes[0]);
            combine_4_bytes(result, &bytes[4]);
            combine_4_bytes(result, &bytes[8]);
            combine_4_bytes(result, &bytes[12]);
            return result;
        }
    }

    static double get_point_timestamp(double packet_timestamp, uint16_t time_interval, uint16_t dot_num, std::size_t point_index) {
        // 单包仅一个点时直接返回包头时间戳;否则按点序号在包内线性插值,
        // 保证同一帧点云内每个点有递增的时间戳(对运动补偿/去畸变有意义)
        if (dot_num <= 1) {
            return packet_timestamp;
        }
        const double packet_interval = static_cast<double>(time_interval) * 1e-7;  // 单位 0.1us -> s
        const double point_interval = packet_interval / static_cast<double>(dot_num - 1);
        return packet_timestamp + point_interval * static_cast<double>(point_index);
    }

    C01Driver::C01Driver(asio::io_context &io_context,
                               const asio::ip::address &host_ip,
                               const std::function<void(const asio::ip::address &lidar_ip, const std::vector<Point> &points)> &on_receive_pointcloud,
                               const std::function<void(const asio::ip::address &lidar_ip, const ImuMsg &imu_msg)> &on_receive_imu)
        : host_ip(host_ip),
          receive_pointcloud_socket(io_context),
          receive_imu_socket(io_context),
          on_receive_pointcloud(on_receive_pointcloud),
          on_receive_imu(on_receive_imu) {
        // 绑定主机 IP 的固定端口:点云 56301 / IMU 56401
        // (与雷达固件的源端口 56300 / 56400 对应)
        receive_pointcloud_socket.open(asio::ip::udp::v4());
        receive_pointcloud_socket.bind(asio::ip::udp::endpoint(host_ip, 56301));
        receive_imu_socket.open(asio::ip::udp::v4());
        receive_imu_socket.bind(asio::ip::udp::endpoint(host_ip, 56401));
        // 以协程方式并行接收点云与 IMU 数据
        receive_pointcloud();
        receive_imu();
    }

    C01Driver::~C01Driver() {
        stop();
    }

    void C01Driver::stop() {
        is_running.store(false, std::memory_order_relaxed);
        boost::system::error_code error_code;
        receive_pointcloud_socket.close(error_code);
        receive_imu_socket.close(error_code);
    }

    void C01Driver::receive_pointcloud() {
        if (!is_running.load(std::memory_order_relaxed)) {
            return;
        }
        receive_pointcloud_socket.async_receive_from(
                asio::buffer(pointcloud_buffer), pointcloud_sender_endpoint,
                [this](const boost::system::error_code &error_code, std::size_t bytes_received) {
                    handle_pointcloud(error_code, bytes_received);
                });
    }

    void C01Driver::handle_pointcloud(const boost::system::error_code &error_code, std::size_t bytes_received) {
        // 仅处理雷达点云源端口的数据包,过滤无关流量
        if (!error_code && pointcloud_sender_endpoint.port() == 56300 && bytes_received >= sizeof(DataHeader)) {
            const auto *buffer = pointcloud_buffer.data();
            const auto &header = *reinterpret_cast<const DataHeader *>(buffer);
            std::size_t point_size = 0;
            if (header.data_type == DataType::kC01LidarCartesianCoordinateHighData ||
                header.data_type == DataType::kC01LidarSphericalCoordinateData) {
                point_size = sizeof(CartesianHighPoint);
            } else if (header.data_type == DataType::kC01LidarCartesianCoordinateLowData) {
                point_size = sizeof(CartesianLowPoint);
            }
            const std::size_t payload_size = bytes_received - sizeof(DataHeader);
            if (point_size == 0 || header.length > bytes_received ||
                static_cast<std::size_t>(header.dot_num) > payload_size / point_size) {
                receive_pointcloud();
                return;
            }
            double header_timestamp;
            if (header.time_type == TimestampType::kTimestampTypeNoSync) {
                // 无同步信号:使用本机接收时间
                header_timestamp = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
            } else {
                // gPTP/PTP/GPS 同步:使用包头时间戳(单位 ns)
                header_timestamp = static_cast<double>(header.timestamp) * 1e-9;
            }
            points.clear();
            points.reserve(header.dot_num);
            // 按数据类型分别解析(直角坐标高精度 / 直角坐标低精度 / 球坐标)
            if (header.data_type == DataType::kC01LidarCartesianCoordinateHighData) {
                const auto *raw_points = reinterpret_cast<const CartesianHighPoint *>(buffer + sizeof(DataHeader));
                for (size_t i = 0; i < header.dot_num; ++i) {
                    const auto &raw_point = raw_points[i];
                    // tag 低 6 位非零表示无效点(噪点等),跳过
                    if (raw_point.tag & 0b00111111) {
                        continue;
                    }
                    Point point;
                    point.timestamp = get_point_timestamp(header_timestamp, header.time_interval, header.dot_num, i);
                    point.x = raw_point.x * 0.001f;
                    point.y = raw_point.y * 0.001f;
                    point.z = raw_point.z * 0.001f;
                    point.intensity = raw_point.reflectivity;
                    points.push_back(point);
                }
            } else if (header.data_type == DataType::kC01LidarCartesianCoordinateLowData) {
                const auto *raw_points = reinterpret_cast<const CartesianLowPoint *>(buffer + sizeof(DataHeader));
                for (size_t i = 0; i < header.dot_num; ++i) {
                    const auto &raw_point = raw_points[i];
                    if (raw_point.tag & 0b00111111) {
                        continue;
                    }
                    Point point;
                    point.timestamp = get_point_timestamp(header_timestamp, header.time_interval, header.dot_num, i);
                    point.x = raw_point.x * 0.01f;
                    point.y = raw_point.y * 0.01f;
                    point.z = raw_point.z * 0.01f;
                    point.intensity = raw_point.reflectivity;
                    points.push_back(point);
                }
            } else if (header.data_type == DataType::kC01LidarSphericalCoordinateData) {
                const auto *raw_points = reinterpret_cast<const SphericalPoint *>(buffer + sizeof(DataHeader));
                for (size_t i = 0; i < header.dot_num; ++i) {
                    const auto &raw_point = raw_points[i];
                    if (raw_point.tag & 0b00111111) {
                        continue;
                    }
                    Point point;
                    point.timestamp = get_point_timestamp(header_timestamp, header.time_interval, header.dot_num, i);
                    double radius = raw_point.depth / 1000.0;
                    double theta = raw_point.theta / 100.0 / 180 * M_PI;
                    double phi = raw_point.phi / 100.0 / 180 * M_PI;
                    point.x = static_cast<float>(radius * sin(theta) * cos(phi));
                    point.y = static_cast<float>(radius * sin(theta) * sin(phi));
                    point.z = static_cast<float>(radius * cos(theta));
                    point.intensity = raw_point.reflectivity;
                    points.push_back(point);
                }
            }
            on_receive_pointcloud(pointcloud_sender_endpoint.address(), points);
        }
        receive_pointcloud();
    }

    void C01Driver::receive_imu() {
        if (!is_running.load(std::memory_order_relaxed)) {
            return;
        }
        receive_imu_socket.async_receive_from(
                asio::buffer(imu_buffer), imu_sender_endpoint,
                [this](const boost::system::error_code &error_code, std::size_t bytes_received) {
                    handle_imu(error_code, bytes_received);
                });
    }

    void C01Driver::handle_imu(const boost::system::error_code &error_code, std::size_t bytes_received) {
        // 仅处理雷达 IMU 源端口的数据包,并检查包长
        if (!error_code && imu_sender_endpoint.port() == 56400 &&
            bytes_received >= sizeof(DataHeader) + sizeof(Imu)) {
            const auto *buffer = imu_buffer.data();
            const auto &header = *reinterpret_cast<const DataHeader *>(buffer);
            double header_timestamp;
            if (header.time_type == TimestampType::kTimestampTypeNoSync) {
                header_timestamp = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
            } else {
                header_timestamp = static_cast<double>(header.timestamp) * 1e-9;
            }
            const auto &raw_imu = *reinterpret_cast<const Imu *>(buffer + sizeof(DataHeader));
            ImuMsg imu_msg;
            imu_msg.timestamp = header_timestamp;
            imu_msg.angular_velocity_x = raw_imu.angular_velocity_x;
            imu_msg.angular_velocity_y = raw_imu.angular_velocity_y;
            imu_msg.angular_velocity_z = raw_imu.angular_velocity_z;
            constexpr double kGravity = 9.81;
            // 协议中加速度单位为 g,发布前换算为 m/s^2
            imu_msg.linear_acceleration_x = raw_imu.linear_acceleration_x * kGravity;
            imu_msg.linear_acceleration_y = raw_imu.linear_acceleration_y * kGravity;
            imu_msg.linear_acceleration_z = raw_imu.linear_acceleration_z * kGravity;
            on_receive_imu(imu_sender_endpoint.address(), imu_msg);
        }
        receive_imu();
    }

}// namespace c01_driver
