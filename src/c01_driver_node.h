/**
 * ROS 1 Noetic node wrapper for the SkylandX C01/D03 UDP driver.
 */

#pragma once

#include "c01_driver.h"
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace c01_driver {

class LidarPublisher {
public:
    LidarPublisher() = default;

    void make_sure_init(ros::NodeHandle &node, const std::string &lidar_topic,
                        const std::string &imu_topic);
    void make_sure_init(ros::NodeHandle &node, const std::string &lidar_topic,
                        const std::string &imu_topic, const asio::ip::address &lidar_ip);

    void on_receive_pointcloud(const std::vector<Point> &points);
    void on_receive_imu(const ImuMsg &imu_msg);
    void prepare_pointcloud_to_publish();
    void prepare_imu_to_publish();
    void publish_pointcloud(const std::string &frame_id) const;
    void publish_imu(const std::string &frame_id) const;

private:
    std::vector<Point> points_wait_to_publish;
    std::vector<ImuMsg> imu_wait_to_publish;
    std::vector<Point> points_to_publish;
    std::vector<ImuMsg> imu_to_publish;
    bool is_init = false;
    ros::Publisher pointcloud_publisher;
    ros::Publisher imu_publisher;
};

class C01DriverNode {
public:
    C01DriverNode();
    ~C01DriverNode();

    C01DriverNode(const C01DriverNode &) = delete;
    C01DriverNode &operator=(const C01DriverNode &) = delete;

private:
    void publish_pointcloud_timer_callback(const ros::TimerEvent &event);
    void publish_imu_timer_callback(const ros::TimerEvent &event);

    ros::NodeHandle node_handle;
    ros::NodeHandle private_node_handle;
    asio::io_context io_context;
    std::mutex mutex;
    std::thread io_thread;
    std::unique_ptr<C01Driver> c01_driver;
    LidarPublisher lidar_publisher;
    std::unordered_map<asio::ip::address, LidarPublisher, IpAddressHasher> multi_lidar_publisher;
    ros::Timer publish_pointcloud_timer;
    ros::Timer publish_imu_timer;
    std::string lidar_topic;
    std::string lidar_frame;
    std::string imu_topic;
    std::string imu_frame;
    std::string host_ip;
    double publish_interval = 0.1;
    bool is_topic_name_with_lidar_ip = false;
};

}  // namespace c01_driver
