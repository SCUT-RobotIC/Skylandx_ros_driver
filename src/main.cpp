/**
 * This file is part of SkylandX driver.
 * Copyright (C) 2025  Yingjie Huang
 * Copyright (C) 2026  SCUT-RobotIC
 * Licensed under the MIT License. See License.txt in the project root for license information.
 *
 * 独立节点入口。组件注册仍由 rclcpp_components 完成,这里只负责捕获启动异常,
 * 让配置错误(如 host_ip 不是本机网卡地址)有清晰日志并返回非零退出码。
 */

#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "skylandx_ros_driver_node.h"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int exit_code = 0;
    try {
        auto node = std::make_shared<skylandx_ros_driver::skylandx_driver_node>(rclcpp::NodeOptions());
        rclcpp::spin(node);
    } catch (const std::exception &error) {
        RCLCPP_FATAL(rclcpp::get_logger("skylandx_ros_driver"), "%s", error.what());
        exit_code = 1;
    }
    rclcpp::shutdown();
    return exit_code;
}
