#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <qyh_canfd_msgs/msg/can_frame.hpp>
#include <qyh_canfd_msgs/msg/can_rx_stamped.hpp>
#include <qyh_canfd_msgs/msg/can_tx_batch.hpp>

namespace qyh_canfd_device {
struct LocalRxFrame {
  qyh_canfd_msgs::msg::CanRxStamped message;
  uint64_t serial = 0;
};

class LocalRxInbox {
 public:
  static constexpr size_t kCapacity = 1024;
  using OnArrival = std::function<void(const LocalRxFrame&)>;
  bool pop(LocalRxFrame& frame);
  uint64_t overflows() const;
  // Approximate at the instant of observation; does not stop the producer.
  size_t pending() const noexcept;
 private:
  friend class LocalCanEndpoint;
  OnArrival notify_;
  void push(const LocalRxFrame& frame);
  // One channel RX producer and one controller consumer per inbox. Publishing
  // the index transfers ownership of the slot; no consumer lock can stop RX.
  static_assert(std::atomic<size_t>::is_always_lock_free);
  std::array<LocalRxFrame, kCapacity> queue_;
  alignas(64) std::atomic<size_t> written_{0};
  alignas(64) std::atomic<size_t> read_{0};
  std::atomic<uint64_t> overflows_{0};
};

struct LocalRxTiming {
  uint64_t polls = 0, slow_polls = 0;
  uint64_t max_poll_gap_ns = 0, max_sleep_late_ns = 0;
  uint64_t max_state_wait_ns = 0, max_query_ns = 0;
  uint64_t max_receive_ns = 0, max_delivery_ns = 0;
};

struct LocalRxPollSample {
  enum : uint32_t {
    kCanQueryError = 1U,
    kCanFdQueryError = 2U,
    kCanReceiveError = 4U,
    kCanFdReceiveError = 8U
  };
  uint64_t sequence = 0;  // Monotonic per channel; reset only on endpoint replacement.
  uint64_t poll_started_steady_ns = 0, poll_finished_steady_ns = 0, device_epoch = 0;
  uint64_t poll_gap_ns = 0, sleep_late_ns = 0, state_wait_ns = 0;
  uint64_t query_ns = 0, receive_ns = 0, delivery_ns = 0;
  uint64_t can_receive_done_steady_ns = 0, canfd_receive_done_steady_ns = 0;
  // Raw SDK observations. UINT32_MAX in availability denotes query error.
  uint32_t can_available = 0, canfd_available = 0, can_frames = 0, canfd_frames = 0;
  uint32_t sdk_error_flags = 0;
  bool channel_available = false;
};

class LocalCanEndpoint {
 public:
  using Batch = qyh_canfd_msgs::msg::CanTxBatch;
  using Frame = qyh_canfd_msgs::msg::CanFrame;
  using BatchAdmission = std::function<void(const Batch&)>;
  using FrameAdmission = std::function<bool(const Frame&)>;
  using Ownership = std::function<bool()>;
  bool available() const { return active_.load(); }
  // True means admission was called. Rejected batches still produce the usual
  // local completion; false means the provider is unavailable. No SDK calls.
  bool submit_batch(const Batch& batch);
  bool submit_frame(const Frame& frame);
  bool batch_owned() const;
  // Subscription is a startup operation. Slots retain inboxes until endpoint
  // destruction, avoiding registry locks/refcount destruction on the RX thread.
  static constexpr size_t kMaxRxSubscribers = 32;
  std::shared_ptr<LocalRxInbox> subscribe_rx();
  std::shared_ptr<LocalRxInbox> subscribe_rx(LocalRxInbox::OnArrival notify);
  // publish_rx and record_rx_poll have exactly one producer per channel.
  void record_rx_poll(const LocalRxTiming& timing);
  void record_rx_poll(const LocalRxTiming& timing, const LocalRxPollSample& sample) noexcept;
  LocalRxTiming rx_timing() const;
  static constexpr size_t kRxPollHistoryCapacity = 1024;
  // Copies the most recent matching records in chronological order. Timestamp
  // bounds are inclusive and refer to poll start. A record concurrently
  // overwritten during the bounded copy can be omitted; sequence exposes gaps.
  size_t copy_rx_poll_history(
    LocalRxPollSample* out, size_t capacity, uint64_t first_poll_steady_ns = 0,
    uint64_t last_poll_steady_ns = std::numeric_limits<uint64_t>::max()) const noexcept;
  uint64_t diagnostic_drops() const { return diagnostic_drops_.load(); }
  // Provider stops admission before destroying the captured node/channel.
  void deactivate();
  void publish_rx(const qyh_canfd_msgs::msg::CanRxStamped& frame);
  void record_diagnostic_drop() { ++diagnostic_drops_; }
 private:
  friend std::shared_ptr<LocalCanEndpoint> advertise_local_transport(
    const std::string&, BatchAdmission, FrameAdmission, Ownership);
  LocalCanEndpoint(BatchAdmission batch, FrameAdmission frame, Ownership owned)
    : batch_(std::move(batch)), frame_(std::move(frame)), owned_(std::move(owned)) {}
  std::atomic<bool> active_{true};
  mutable std::mutex admission_mutex_;
  BatchAdmission batch_;
  FrameAdmission frame_;
  Ownership owned_;
  std::mutex rx_mutex_;
  std::array<std::shared_ptr<LocalRxInbox>, kMaxRxSubscribers> receivers_{};
  std::atomic<size_t> receiver_count_{0};
  std::array<std::atomic<uint64_t>, 8> rx_timing_{};
  uint64_t serial_ = 0;
  std::atomic<uint64_t> diagnostic_drops_{0};
  static_assert(std::atomic<uint64_t>::is_always_lock_free);
  struct RxPollSlot {
    // Every field is atomic so a reader overlapping a wraparound never races
    // unsynchronized payload access. The outer stamp rejects mixed reads.
    std::atomic<uint64_t> stamp{0};
    std::array<std::atomic<uint64_t>, 14> values{};
  };
  std::array<RxPollSlot, kRxPollHistoryCapacity> rx_poll_history_{};
  alignas(64) std::atomic<uint64_t> rx_poll_committed_{0};
};

// Key is the resolved channel prefix, e.g. /canfd_device/ch0, without /tx.
std::shared_ptr<LocalCanEndpoint> advertise_local_transport(
  const std::string& key, LocalCanEndpoint::BatchAdmission batch,
  LocalCanEndpoint::FrameAdmission frame, LocalCanEndpoint::Ownership owned);
std::shared_ptr<LocalCanEndpoint> find_local_transport(const std::string& key);
}  // namespace qyh_canfd_device
