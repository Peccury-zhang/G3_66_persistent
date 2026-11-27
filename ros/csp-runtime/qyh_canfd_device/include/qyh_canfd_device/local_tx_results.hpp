#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include <qyh_canfd_msgs/msg/can_tx_result.hpp>

namespace qyh_canfd_device {

// Optional same-process handoff. It contains SDK results, never motor commands.
// The ROS result topic remains available for other processes and diagnostics.
class LocalTxResults {
 public:
  explicit LocalTxResults(std::function<void()> notify = {}) : notify_(std::move(notify)) {}
  static constexpr size_t kCapacity = 64;
  bool pop(qyh_canfd_msgs::msg::CanTxResult& result);
  uint64_t overflows() const;

 private:
  friend bool publish_local_tx_result(
      const std::string&, const qyh_canfd_msgs::msg::CanTxResult&);
  void push(const qyh_canfd_msgs::msg::CanTxResult& result);
  const std::function<void()> notify_;
  mutable std::mutex mutex_;
  std::array<qyh_canfd_msgs::msg::CanTxResult, kCapacity> queue_;
  size_t head_ = 0, size_ = 0;
  uint64_t overflows_ = 0;
};

// Topic must be fully resolved. Reject a second live consumer for the same topic.
std::shared_ptr<LocalTxResults> listen_local_tx_results(const std::string& topic);
std::shared_ptr<LocalTxResults> listen_local_tx_results(const std::string& topic, std::function<void()> notify);
bool publish_local_tx_result(
    const std::string& topic, const qyh_canfd_msgs::msg::CanTxResult& result);

}  // namespace qyh_canfd_device
