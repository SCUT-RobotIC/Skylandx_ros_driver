/**
 * This file is part of SkylandX driver.
 * Copyright (C) 2025  Yingjie Huang
 * Copyright (C) 2026  SCUT-RobotIC
 * Licensed under the MIT License. See License.txt in the project root for license information.
 *
 * ROS 1 (Noetic) 节点实现。UDP 协议解析与 ROS 2 版本共用同一份 skylandx_ros_driver.cpp,
 * 差异仅在于话题发布、参数读取和定时器 API。
 */

#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>

#include "skylandx_ros_driver.h"

namespace skylandx_ros_driver {

    /// 管理单台雷达的发布器与待发布缓存
    class LidarPublisher {
    private:
        std::vector<Point> points_wait_to_publish;
        std::vector<ImuMsg> imu_wait_to_publish;
        std::vector<Point> points_to_publish;
        std::vector<ImuMsg> imu_to_publish;
        bool is_init = false;
        ros::Publisher pointcloud_publisher;
        ros::Publisher imu_publisher;

    public:
        LidarPublisher() = default;

        void make_sure_init(ros::NodeHandle &node, const std::string &lidar_topic, const std::string &imu_topic) {
            if (!is_init) {
                pointcloud_publisher = node.advertise<sensor_msgs::PointCloud2>(lidar_topic, 1000);
                imu_publisher = node.advertise<sensor_msgs::Imu>(imu_topic, 1000);
                is_init = true;
            }
        }

        void make_sure_init(ros::NodeHandle &node, const std::string &lidar_topic, const std::string &imu_topic, const asio::ip::address &lidar_ip) {
            if (!is_init) {
                const auto lidar_ip_bytes = lidar_ip.to_v4().to_bytes();
                std::string lidar_ip_str;
                lidar_ip_str.push_back('_');
                lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[0])));
                lidar_ip_str.push_back('_');
                lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[1])));
                lidar_ip_str.push_back('_');
                lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[2])));
                lidar_ip_str.push_back('_');
                lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[3])));
                pointcloud_publisher = node.advertise<sensor_msgs::PointCloud2>(lidar_topic + lidar_ip_str, 1000);
                imu_publisher = node.advertise<sensor_msgs::Imu>(imu_topic + lidar_ip_str, 1000);
                is_init = true;
            }
        }

        void on_receive_pointcloud(const std::vector<Point> &points) {
            points_wait_to_publish.insert(points_wait_to_publish.end(), points.begin(), points.end());
        }

        void on_receive_imu(const ImuMsg &imu_msg) {
            imu_wait_to_publish.push_back(imu_msg);
        }

        void prepare_pointcloud_to_publish() {
            std::swap(points_wait_to_publish, points_to_publish);
            points_wait_to_publish.clear();
        }

        void prepare_imu_to_publish() {
            std::swap(imu_wait_to_publish, imu_to_publish);
            imu_wait_to_publish.clear();
        }

        void publish_pointcloud(const std::string &frame_id) {
            if (points_to_publish.empty()) {
                return;
            }
            double timestamp = std::numeric_limits<double>::max();
            for (const auto &point: points_to_publish) {
                if (point.timestamp < timestamp) {
                    timestamp = point.timestamp;
                }
            }
            sensor_msgs::PointCloud2 msg;
            msg.header.stamp = ros::Time().fromSec(timestamp);
            msg.header.frame_id = frame_id;
            msg.width = points_to_publish.size();
            msg.height = 1;
            msg.fields.reserve(4);
            sensor_msgs::PointField field;
            field.name = "x";
            field.offset = 0;
            field.datatype = sensor_msgs::PointField::FLOAT32;
            field.count = 1;
            msg.fields.push_back(field);
            field.name = "y";
            field.offset = 4;
            field.datatype = sensor_msgs::PointField::FLOAT32;
            field.count = 1;
            msg.fields.push_back(field);
            field.name = "z";
            field.offset = 8;
            field.datatype = sensor_msgs::PointField::FLOAT32;
            field.count = 1;
            msg.fields.push_back(field);
            field.name = "intensity";
            field.offset = 12;
            field.datatype = sensor_msgs::PointField::FLOAT32;
            field.count = 1;
            msg.fields.push_back(field);
            field.name = "timestamp";
            field.offset = 16;
            field.datatype = sensor_msgs::PointField::FLOAT64;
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
            pointcloud_publisher.publish(msg);
        }

        void publish_imu(const std::string &frame_id) {
            for (const auto &imu: imu_to_publish) {
                sensor_msgs::Imu msg;
                msg.header.stamp = ros::Time().fromSec(imu.timestamp);
                msg.header.frame_id = frame_id;
                msg.angular_velocity.x = imu.angular_velocity_x;
                msg.angular_velocity.y = imu.angular_velocity_y;
                msg.angular_velocity.z = imu.angular_velocity_z;
                msg.linear_acceleration.x = imu.linear_acceleration_x;
                msg.linear_acceleration.y = imu.linear_acceleration_y;
                msg.linear_acceleration.z = imu.linear_acceleration_z;
                msg.orientation_covariance[0] = -1.0;
                imu_publisher.publish(msg);
            }
        }
    };

    class skylandx_driver_node {
    private:
        ros::NodeHandle node;
        ros::NodeHandle private_node;
        asio::io_context io_context;
        std::mutex mutex;
        std::thread io_thread;
        std::unique_ptr<skylandx_ros_driver::skylandx_driver> driver;
        LidarPublisher lidar_publisher;
        std::unordered_map<asio::ip::address, LidarPublisher, IpAddressHasher> muti_lidar_publisher;
        std::vector<std::pair<asio::ip::address, LidarPublisher *>> muti_lidar_publisher_temp;
        ros::Timer publish_pointcloud_timer;
        ros::Timer publish_imu_timer;

    public:
        skylandx_driver_node() : node(), private_node("~") {
            std::string lidar_topic;
            std::string lidar_frame;
            std::string imu_topic;
            std::string imu_frame;
            std::string host_ip;
            double lidar_publish_time_interval = 0.1;
            bool is_topic_name_with_lidar_ip = false;

            private_node.param<std::string>("lidar_topic", lidar_topic, "/skylandx/lidar");
            private_node.param<std::string>("lidar_frame", lidar_frame, "skylandx_frame");
            private_node.param<std::string>("imu_topic", imu_topic, "/skylandx/imu");
            private_node.param<std::string>("imu_frame", imu_frame, "imu_frame");
            private_node.param<std::string>("host_ip", host_ip, "192.168.100.150");
            private_node.param<double>("lidar_publish_time_interval", lidar_publish_time_interval, 0.1);
            private_node.param<bool>("is_topic_name_with_lidar_ip", is_topic_name_with_lidar_ip, false);

            if (!is_topic_name_with_lidar_ip) {
                lidar_publisher.make_sure_init(node, lidar_topic, imu_topic);
            }
            try {
                driver = std::make_unique<skylandx_ros_driver::skylandx_driver>(
                    io_context,
                    asio::ip::make_address(host_ip),
                    // 点云回调:按雷达 IP 分发到对应发布器(单雷达模式固定用 lidar_publisher)
                    [this, is_topic_name_with_lidar_ip](const asio::ip::address &lidar_ip, const std::vector<Point> &points) {
                        std::lock_guard<std::mutex> lock(mutex);
                        if (is_topic_name_with_lidar_ip) {
                            auto iter = muti_lidar_publisher.try_emplace(lidar_ip).first;
                            iter->second.on_receive_pointcloud(points);
                        } else {
                            lidar_publisher.on_receive_pointcloud(points);
                        }
                    },
                    // IMU 回调:多雷达模式下按雷达 IP 分发到对应发布器
                    [this, is_topic_name_with_lidar_ip](const asio::ip::address &lidar_ip, const ImuMsg &imu_msg) {
                        std::lock_guard<std::mutex> lock(mutex);
                        if (is_topic_name_with_lidar_ip) {
                            auto iter = muti_lidar_publisher.try_emplace(lidar_ip).first;
                            iter->second.on_receive_imu(imu_msg);
                        } else {
                            lidar_publisher.on_receive_imu(imu_msg);
                        }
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
                publish_pointcloud_timer = node.createTimer(
                        ros::Duration(lidar_publish_time_interval),
                        [this, lidar_topic, imu_topic, lidar_frame](const ros::TimerEvent &) {
                            {
                                std::lock_guard<std::mutex> lock(mutex);
                                for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                                    lidar_publisher.prepare_pointcloud_to_publish();
                                }
                                muti_lidar_publisher_temp.clear();
                                for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                                    muti_lidar_publisher_temp.emplace_back(lidar_ip, &lidar_publisher);
                                }
                            }
                            for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher_temp) {
                                lidar_publisher->make_sure_init(node, lidar_topic, imu_topic, lidar_ip);
                                lidar_publisher->publish_pointcloud(lidar_frame);
                            }
                        });
                publish_imu_timer = node.createTimer(
                        ros::Duration(0.001),
                        [this, lidar_topic, imu_topic, imu_frame](const ros::TimerEvent &) {
                            {
                                std::lock_guard<std::mutex> lock(mutex);
                                for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                                    lidar_publisher.prepare_imu_to_publish();
                                }
                                muti_lidar_publisher_temp.clear();
                                for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                                    muti_lidar_publisher_temp.emplace_back(lidar_ip, &lidar_publisher);
                                }
                            }
                            for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher_temp) {
                                lidar_publisher->make_sure_init(node, lidar_topic, imu_topic, lidar_ip);
                                lidar_publisher->publish_imu(imu_frame);
                            }
                        });
            } else {
                publish_pointcloud_timer = node.createTimer(
                        ros::Duration(lidar_publish_time_interval),
                        [this, lidar_frame](const ros::TimerEvent &) {
                            {
                                std::lock_guard<std::mutex> lock(mutex);
                                lidar_publisher.prepare_pointcloud_to_publish();
                            }
                            lidar_publisher.publish_pointcloud(lidar_frame);
                        });
                publish_imu_timer = node.createTimer(
                        ros::Duration(0.001),
                        [this, imu_frame](const ros::TimerEvent &) {
                            {
                                std::lock_guard<std::mutex> lock(mutex);
                                lidar_publisher.prepare_imu_to_publish();
                            }
                            lidar_publisher.publish_imu(imu_frame);
                        });
            }

            io_thread = std::thread([this]() {
                io_context.run();
            });
            ROS_INFO("skylandx_ros_driver (ROS 1) started, host_ip=%s, lidar_topic=%s, imu_topic=%s",
                     host_ip.c_str(), lidar_topic.c_str(), imu_topic.c_str());
        }

        ~skylandx_driver_node() {
            if (driver) {
                driver->stop();
            }
            io_context.stop();
            if (io_thread.joinable()) {
                io_thread.join();
            }
        }
    };

}// namespace skylandx_ros_driver

int main(int argc, char **argv) {
    ros::init(argc, argv, "skylandx_ros_driver");
    try {
        skylandx_ros_driver::skylandx_driver_node node;
        ros::spin();
    } catch (const std::exception &error) {
        ROS_FATAL("%s", error.what());
        // 异常路径下 rosconsole 的缓冲可能不会落盘,这里再直接写一次 stderr 兜底
        std::fprintf(stderr, "[skylandx_ros_driver][FATAL] %s\n", error.what());
        std::fflush(stderr);
        return 1;
    }
    return 0;
}
