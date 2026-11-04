/**
 * This file is part of SkylandX driver.
 * Copyright (C) 2025  Yingjie Huang
 * Copyright (C) 2026  SCUT-RobotIC
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#include "skylandx_ros_driver_node.h"

#include <stdexcept>
#include <string>

namespace skylandx_ros_driver {

    void LidarPublisher::make_sure_init(rclcpp::Node &node, const std::string &lidar_topic, const std::string &imu_topic) {
        if (!is_init) {
            pointcloud_publisher = node.create_publisher<sensor_msgs::msg::PointCloud2>(lidar_topic, 1000);
            imu_publisher = node.create_publisher<sensor_msgs::msg::Imu>(imu_topic, 1000);
            is_init = true;
        }
    }

    void LidarPublisher::make_sure_init(rclcpp::Node &node, const std::string &lidar_topic, const std::string &imu_topic, const asio::ip::address &lidar_ip) {
        if (!is_init) {
            auto lidar_ip_bytes = lidar_ip.to_v4().to_bytes();
            std::string lidar_ip_str;
            lidar_ip_str.push_back('_');
            lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[0])));
            lidar_ip_str.push_back('_');
            lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[1])));
            lidar_ip_str.push_back('_');
            lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[2])));
            lidar_ip_str.push_back('_');
            lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[3])));
            pointcloud_publisher = node.create_publisher<sensor_msgs::msg::PointCloud2>(lidar_topic + lidar_ip_str, 1000);
            imu_publisher = node.create_publisher<sensor_msgs::msg::Imu>(imu_topic + lidar_ip_str, 1000);
            is_init = true;
        }
    }

    void LidarPublisher::on_receive_pointcloud(const std::vector<Point> &points) {
        points_wait_to_publish.insert(points_wait_to_publish.end(), points.begin(), points.end());
    }

    void LidarPublisher::on_receive_imu(const ImuMsg &imu_msg) {
        imu_wait_to_publish.push_back(imu_msg);
    }

    void LidarPublisher::prepare_pointcloud_to_publish() {
        std::swap(points_wait_to_publish, points_to_publish);
        points_wait_to_publish.clear();
    }

    void LidarPublisher::prepare_imu_to_publish() {
        std::swap(imu_wait_to_publish, imu_to_publish);
        imu_wait_to_publish.clear();
    }

    void LidarPublisher::publish_pointcloud(const std::string &frame_id) const {
        if (points_to_publish.empty()) {
            return;
        }
        double timestamp = std::numeric_limits<double>::max();
        for (const auto &point: points_to_publish) {
            if (point.timestamp < timestamp) {
                timestamp = point.timestamp;
            }
        }
        sensor_msgs::msg::PointCloud2 msg;
        msg.header.stamp.sec = static_cast<int32_t>(std::floor(timestamp));
        msg.header.stamp.nanosec = static_cast<uint32_t>((timestamp - std::floor(timestamp)) * 1e9);
        msg.header.frame_id = frame_id;
        msg.width = points_to_publish.size();
        msg.height = 1;
        msg.fields.reserve(4);
        sensor_msgs::msg::PointField field;
        field.name = "x";
        field.offset = 0;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        msg.fields.push_back(field);
        field.name = "y";
        field.offset = 4;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        msg.fields.push_back(field);
        field.name = "z";
        field.offset = 8;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        msg.fields.push_back(field);
        field.name = "intensity";
        field.offset = 12;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        msg.fields.push_back(field);
        field.name = "timestamp";
        field.offset = 16;
        field.datatype = sensor_msgs::msg::PointField::FLOAT64;
        field.count = 1;
        msg.fields.push_back(field);
        msg.is_bigendian = false;
        msg.point_step = 24;
        msg.row_step = msg.width * msg.point_step;
        msg.data.resize(msg.row_step * msg.height);
        auto pointer = reinterpret_cast<float *>(msg.data.data());
        for (const auto &point: points_to_publish) {
            *pointer = point.x;
            ++pointer;
            *pointer = point.y;
            ++pointer;
            *pointer = point.z;
            ++pointer;
            *pointer = point.intensity;
            ++pointer;
            *reinterpret_cast<double *>(pointer) = point.timestamp;
            pointer += 2;
        }
        msg.is_dense = true;
        pointcloud_publisher->publish(msg);
    }

    void LidarPublisher::publish_imu(const std::string &frame_id) const {
        for (const auto &imu: imu_to_publish) {
            sensor_msgs::msg::Imu msg;
            msg.header.stamp.sec = static_cast<int32_t>(std::floor(imu.timestamp));
            msg.header.stamp.nanosec = static_cast<uint32_t>((imu.timestamp - std::floor(imu.timestamp)) * 1e9);
            msg.header.frame_id = frame_id;
            msg.angular_velocity.x = imu.angular_velocity_x;
            msg.angular_velocity.y = imu.angular_velocity_y;
            msg.angular_velocity.z = imu.angular_velocity_z;
            msg.linear_acceleration.x = imu.linear_acceleration_x;
            msg.linear_acceleration.y = imu.linear_acceleration_y;
            msg.linear_acceleration.z = imu.linear_acceleration_z;
            msg.orientation_covariance[0] = -1.0;
            imu_publisher->publish(msg);
        }
    }

    skylandx_driver_node::skylandx_driver_node(const rclcpp::NodeOptions &options)
        : Node("skylandx_ros_driver", options) {
        // 显式给出默认值:Foxy 的 declare_parameter 在此场景下更稳妥,
        // 且未加载 yaml 时也能直接启动
        std::string lidar_topic = declare_parameter<std::string>("lidar_topic", "/skylandx/lidar");
        std::string lidar_frame = declare_parameter<std::string>("lidar_frame", "skylandx_frame");
        std::string imu_topic = declare_parameter<std::string>("imu_topic", "/skylandx/imu");
        std::string imu_frame = declare_parameter<std::string>("imu_frame", "imu_frame");
        std::string host_ip = declare_parameter<std::string>("host_ip", "192.168.100.150");
        double lidar_publish_time_interval = declare_parameter<double>("lidar_publish_time_interval", 0.1);
        bool is_topic_name_with_lidar_ip = declare_parameter<bool>("is_topic_name_with_lidar_ip", false);
        if (!is_topic_name_with_lidar_ip) {
            lidar_publisher.make_sure_init(*this, lidar_topic, imu_topic);
        }
        try {
            driver = std::make_unique<skylandx_ros_driver::skylandx_driver>(
                io_context,
                asio::ip::make_address(host_ip),
                // 点云回调:按雷达 IP 分发到对应发布器(单雷达模式固定用 lidar_publisher)
                [this, is_topic_name_with_lidar_ip](const asio::ip::address &lidar_ip, const std::vector<Point> &points) {
                    mutex.lock();
                    if (is_topic_name_with_lidar_ip) {
                        auto iter = muti_lidar_publisher.try_emplace(lidar_ip).first;
                        iter->second.on_receive_pointcloud(points);
                    } else {
                        lidar_publisher.on_receive_pointcloud(points);
                    }
                    mutex.unlock();
                },
                // IMU 回调:多雷达模式下按雷达 IP 分发到对应发布器
                [this, is_topic_name_with_lidar_ip](const asio::ip::address &lidar_ip, const ImuMsg &imu_msg) {
                    mutex.lock();
                    if (is_topic_name_with_lidar_ip) {
                        auto iter = muti_lidar_publisher.try_emplace(lidar_ip).first;
                        iter->second.on_receive_imu(imu_msg);
                    } else {
                        lidar_publisher.on_receive_imu(imu_msg);
                    }
                    mutex.unlock();
                });
        } catch (const std::exception &error) {
            // host_ip 不是本机网卡地址时 bind 会抛异常;转成带上下文的错误,
            // 由 main 记录日志并返回非零退出码,避免直接 terminate / core dump
            throw std::runtime_error(
                    std::string("failed to start skylandx driver: ") + error.what() +
                    " | host_ip='" + host_ip +
                    "' must be an address of a local network interface (check `ip addr`)");
        }
        if (is_topic_name_with_lidar_ip) {
            publish_pointcloud_timer = create_wall_timer(std::chrono::duration<double>(lidar_publish_time_interval), [this, lidar_topic, imu_topic, lidar_frame]() {
                mutex.lock();
                for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                    lidar_publisher.prepare_pointcloud_to_publish();
                }
                if (muti_lidar_publisher_temp.size() != muti_lidar_publisher.size()) {
                    muti_lidar_publisher_temp.clear();
                    for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                        muti_lidar_publisher_temp.emplace_back(lidar_ip, &lidar_publisher);
                    }
                }
                mutex.unlock();
                for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher_temp) {
                    lidar_publisher->make_sure_init(*this, lidar_topic, imu_topic, lidar_ip);
                    lidar_publisher->publish_pointcloud(lidar_frame);
                }
            });
            publish_imu_timer = create_wall_timer(std::chrono::milliseconds(1), [this, lidar_topic, imu_topic, imu_frame]() {
                muti_lidar_publisher_temp.clear();
                mutex.lock();
                for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                    lidar_publisher.prepare_imu_to_publish();
                }
                if (muti_lidar_publisher_temp.size() != muti_lidar_publisher.size()) {
                    muti_lidar_publisher_temp.clear();
                    for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                        muti_lidar_publisher_temp.emplace_back(lidar_ip, &lidar_publisher);
                    }
                }
                mutex.unlock();
                for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher_temp) {
                    lidar_publisher->make_sure_init(*this, lidar_topic, imu_topic, lidar_ip);
                    lidar_publisher->publish_imu(imu_frame);
                }
            });
        } else {
            publish_pointcloud_timer = create_wall_timer(std::chrono::duration<double>(lidar_publish_time_interval), [this, lidar_frame]() {
                mutex.lock();
                lidar_publisher.prepare_pointcloud_to_publish();
                mutex.unlock();
                lidar_publisher.publish_pointcloud(lidar_frame);
            });
            publish_imu_timer = create_wall_timer(std::chrono::milliseconds(1), [this, imu_frame]() {
                mutex.lock();
                lidar_publisher.prepare_imu_to_publish();
                mutex.unlock();
                lidar_publisher.publish_imu(imu_frame);
            });
        }
        io_thread = std::thread([this]() {
            io_context.run();
        });
    }

    skylandx_driver_node::~skylandx_driver_node() {
        if (driver) {
            driver->stop();
        }
        io_thread.join();
    }

}// namespace skylandx_ros_driver

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(skylandx_ros_driver::skylandx_driver_node)
