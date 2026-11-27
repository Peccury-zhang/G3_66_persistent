#pragma once
#include <memory>
#include <rclcpp/rclcpp.hpp>
namespace qyh_canfd_device {
std::shared_ptr<rclcpp::Node> make_canfd_device_node(const rclcpp::NodeOptions& options);
}
