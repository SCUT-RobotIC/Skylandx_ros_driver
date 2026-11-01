/**
 * ROS 1 Noetic node wrapper for the SkylandX C01/D03 UDP driver.
 */

#include "c01_driver_node.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace c01_driver {
namespace {

ros::Time to_ros_time(double timestamp) {
    if (!std::isfinite(timestamp) || timestamp < 0.0) {
        return ros::Time::now();
    }
    const double seconds = std::floor(timestamp);
    const double fractional = timestamp - seconds;
    ros::Time result;
    result.sec = static_cast<uint32_t>(seconds);
    result.nsec = static_cast<uint32_t>(std::clamp(fractional * 1e9, 0.0, 999999999.0));
    return result;
}

std::string topic_suffix(const asio::ip::address &lidar_ip) {
    const auto bytes = lidar_ip.to_v4().to_bytes();
    return "_" + std::to_string(static_cast<int>(bytes[0])) +
           "_" + std::to_string(static_cast<int>(bytes[1])) +
           "_" + std::to_string(static_cast<int>(bytes[2])) +
           "_" + std::to_string(static_cast<int>(bytes[3]));
}

}  // namespace

void LidarPublisher::make_sure_init(ros::NodeHandle &node, const std::string &lidar_topic,
                                    const std::string &imu_topic) {
    if (!is_init) {
        pointcloud_publisher = node.advertise<sensor_msgs::PointCloud2>(lidar_topic, 10);
        imu_publisher = node.advertise<sensor_msgs::Imu>(imu_topic, 100);
        is_init = true;
    }
}

void LidarPublisher::make_sure_init(ros::NodeHandle &node, const std::string &lidar_topic,
                                    const std::string &imu_topic, const asio::ip::address &lidar_ip) {
    if (!is_init) {
        const std::string suffix = topic_suffix(lidar_ip);
        pointcloud_publisher = node.advertise<sensor_msgs::PointCloud2>(lidar_topic + suffix, 10);
        imu_publisher = node.advertise<sensor_msgs::Imu>(imu_topic + suffix, 100);
        is_init = true;
        ROS_INFO_STREAM("Detected lidar at " << lidar_ip.to_string() << ", publishing on "
                        << lidar_topic + suffix);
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
    if (points_to_publish.empty() || !pointcloud_publisher) {
        return;
    }

    double timestamp = std::numeric_limits<double>::max();
    for (const auto &point : points_to_publish) {
        timestamp = std::min(timestamp, point.timestamp);
    }

    sensor_msgs::PointCloud2 message;
    message.header.stamp = to_ros_time(timestamp);
    message.header.frame_id = frame_id;
    message.height = 1;
    message.width = static_cast<uint32_t>(points_to_publish.size());
    message.fields.resize(5);
    const auto set_field = [](sensor_msgs::PointField &field, const std::string &name,
                              uint32_t offset, uint8_t datatype) {
        field.name = name;
        field.offset = offset;
        field.datatype = datatype;
        field.count = 1;
    };
    set_field(message.fields[0], "x", 0, sensor_msgs::PointField::FLOAT32);
    set_field(message.fields[1], "y", 4, sensor_msgs::PointField::FLOAT32);
    set_field(message.fields[2], "z", 8, sensor_msgs::PointField::FLOAT32);
    set_field(message.fields[3], "intensity", 12, sensor_msgs::PointField::FLOAT32);
    set_field(message.fields[4], "timestamp", 16, sensor_msgs::PointField::FLOAT64);
    message.is_bigendian = false;
    message.point_step = 24;
    message.row_step = message.width * message.point_step;
    message.data.resize(message.row_step);
    for (std::size_t index = 0; index < points_to_publish.size(); ++index) {
        const auto &point = points_to_publish[index];
        auto *data = message.data.data() + index * message.point_step;
        std::memcpy(data + 0, &point.x, sizeof(point.x));
        std::memcpy(data + 4, &point.y, sizeof(point.y));
        std::memcpy(data + 8, &point.z, sizeof(point.z));
        std::memcpy(data + 12, &point.intensity, sizeof(point.intensity));
        std::memcpy(data + 16, &point.timestamp, sizeof(point.timestamp));
    }
    message.is_dense = true;
    pointcloud_publisher.publish(message);
}

void LidarPublisher::publish_imu(const std::string &frame_id) const {
    if (!imu_publisher) {
        return;
    }
    for (const auto &imu : imu_to_publish) {
        sensor_msgs::Imu message;
        message.header.stamp = to_ros_time(imu.timestamp);
        message.header.frame_id = frame_id;
        message.angular_velocity.x = imu.angular_velocity_x;
        message.angular_velocity.y = imu.angular_velocity_y;
        message.angular_velocity.z = imu.angular_velocity_z;
        message.linear_acceleration.x = imu.linear_acceleration_x;
        message.linear_acceleration.y = imu.linear_acceleration_y;
        message.linear_acceleration.z = imu.linear_acceleration_z;
        message.orientation_covariance[0] = -1.0;
        imu_publisher.publish(message);
    }
}

C01DriverNode::C01DriverNode() : private_node_handle("~") {
    private_node_handle.param<std::string>("lidar_topic", lidar_topic, "/Skylandx/lidar");
    private_node_handle.param<std::string>("lidar_frame", lidar_frame, "c01_frame");
    private_node_handle.param<std::string>("imu_topic", imu_topic, "/Skylandx/imu");
    private_node_handle.param<std::string>("imu_frame", imu_frame, "imu_frame");
    private_node_handle.param<std::string>("host_ip", host_ip, "192.168.100.150");
    private_node_handle.param<double>("lidar_publish_time_interval", publish_interval, 0.1);
    private_node_handle.param<bool>("is_topic_name_with_lidar_ip", is_topic_name_with_lidar_ip, false);

    if (publish_interval <= 0.0) {
        throw std::invalid_argument("lidar_publish_time_interval must be positive");
    }
    if (!is_topic_name_with_lidar_ip) {
        lidar_publisher.make_sure_init(node_handle, lidar_topic, imu_topic);
    }

    try {
        c01_driver = std::make_unique<C01Driver>(
            io_context, asio::ip::make_address(host_ip),
            [this](const asio::ip::address &lidar_ip, const std::vector<Point> &points) {
                std::lock_guard<std::mutex> lock(mutex);
                if (is_topic_name_with_lidar_ip) {
                    multi_lidar_publisher.try_emplace(lidar_ip).first->second.on_receive_pointcloud(points);
                } else {
                    lidar_publisher.on_receive_pointcloud(points);
                }
            },
            [this](const asio::ip::address &lidar_ip, const ImuMsg &imu_msg) {
                std::lock_guard<std::mutex> lock(mutex);
                if (is_topic_name_with_lidar_ip) {
                    multi_lidar_publisher.try_emplace(lidar_ip).first->second.on_receive_imu(imu_msg);
                } else {
                    lidar_publisher.on_receive_imu(imu_msg);
                }
            });
    } catch (const std::exception &exception) {
        ROS_FATAL_STREAM("Unable to bind lidar UDP sockets on " << host_ip << ": " << exception.what());
        throw;
    }

    publish_pointcloud_timer = node_handle.createTimer(
        ros::Duration(publish_interval), &C01DriverNode::publish_pointcloud_timer_callback, this);
    publish_imu_timer = node_handle.createTimer(
        ros::Duration(0.001), &C01DriverNode::publish_imu_timer_callback, this);
    io_thread = std::thread([this]() { io_context.run(); });
    ROS_INFO_STREAM("SkylandX driver listening on " << host_ip
                    << ":56301 (point cloud) and :56401 (IMU)");
}

C01DriverNode::~C01DriverNode() {
    if (c01_driver) {
        c01_driver->stop();
    }
    io_context.stop();
    if (io_thread.joinable()) {
        io_thread.join();
    }
}

void C01DriverNode::publish_pointcloud_timer_callback(const ros::TimerEvent &) {
    if (is_topic_name_with_lidar_ip) {
        std::lock_guard<std::mutex> lock(mutex);
        for (auto &entry : multi_lidar_publisher) {
            entry.second.make_sure_init(node_handle, lidar_topic, imu_topic, entry.first);
            entry.second.prepare_pointcloud_to_publish();
            entry.second.publish_pointcloud(lidar_frame);
        }
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex);
        lidar_publisher.prepare_pointcloud_to_publish();
    }
    lidar_publisher.publish_pointcloud(lidar_frame);
}

void C01DriverNode::publish_imu_timer_callback(const ros::TimerEvent &) {
    if (is_topic_name_with_lidar_ip) {
        std::lock_guard<std::mutex> lock(mutex);
        for (auto &entry : multi_lidar_publisher) {
            entry.second.make_sure_init(node_handle, lidar_topic, imu_topic, entry.first);
            entry.second.prepare_imu_to_publish();
            entry.second.publish_imu(imu_frame);
        }
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex);
        lidar_publisher.prepare_imu_to_publish();
    }
    lidar_publisher.publish_imu(imu_frame);
}

}  // namespace c01_driver

int main(int argc, char **argv) {
    ros::init(argc, argv, "c01_driver");
    try {
        c01_driver::C01DriverNode node;
        ros::spin();
    } catch (const std::exception &exception) {
        ROS_FATAL_STREAM("SkylandX driver stopped: " << exception.what());
        return 1;
    }
    return 0;
}
