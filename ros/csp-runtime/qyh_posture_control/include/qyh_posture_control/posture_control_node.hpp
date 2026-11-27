#pragma once
#include <memory>
#include <rclcpp/rclcpp.hpp>
namespace qyh_posture_control {
class PostureControlNode final : public rclcpp::Node {
 public:
  explicit PostureControlNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~PostureControlNode() override;
  // Local lifecycle API: the hardware runtime keeps transport workers alive
  // until fresh drive feedback confirms a controlled stop and brake engagement.
  void request_shutdown();
  bool shutdown_confirmed();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace qyh_posture_control
