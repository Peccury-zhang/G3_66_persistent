#pragma once

#include <cerrno>
#include <cstdint>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/timerfd.h>
#include <system_error>
#include <time.h>
#include <unistd.h>

namespace qyh_posture_control {
// Notifications persist across the gap between choosing a deadline and entering
// poll. The RX and TX workers only write the nonblocking event counter.
class ControlWait {
 public:
  struct Observation {
    // The poll mask reports readable descriptors, not which kernel event first
    // made the thread runnable. Timestamps are taken in user space.
    static constexpr uint8_t kEventReady = 1;
    static constexpr uint8_t kTimerReady = 2;
    uint64_t timer_arm_done_ns = 0, poll_return_ns = 0;
    uint32_t interruptions = 0;
    uint8_t ready_mask = 0;
  };

  ControlWait() {
    events_ = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
    if (events_ < 0) throw std::system_error(errno, std::generic_category(), "eventfd");
    timer_ = timerfd_create(CLOCK_MONOTONIC, TFD_CLOEXEC | TFD_NONBLOCK);
    if (timer_ < 0) {
      const int error = errno;
      close(events_);
      throw std::system_error(error, std::generic_category(), "timerfd_create");
    }
  }
  ~ControlWait() { close(timer_); close(events_); }
  ControlWait(const ControlWait&) = delete;
  ControlWait& operator=(const ControlWait&) = delete;
  void notify() const {
    uint64_t value = 1;
    while (write(events_, &value, sizeof(value)) < 0 && errno == EINTR) {}
  }
  int until(uint64_t deadline, Observation* observation = nullptr) const {
    if (observation) *observation = {};
    itimerspec time{};
    time.it_value.tv_sec = deadline / 1000000000;
    time.it_value.tv_nsec = deadline % 1000000000;
    if (timerfd_settime(timer_, TFD_TIMER_ABSTIME, &time, nullptr)) return errno;
    if (observation) observation->timer_arm_done_ns = monotonic_ns();
    pollfd descriptors[] = {{events_, POLLIN, 0}, {timer_, POLLIN, 0}};
    while (poll(descriptors, 2, -1) < 0) {
      if (errno != EINTR) return errno;
      if (observation) ++observation->interruptions;
    }
    if (observation) {
      observation->poll_return_ns = monotonic_ns();
      if (descriptors[0].revents & POLLIN) observation->ready_mask |= Observation::kEventReady;
      if (descriptors[1].revents & POLLIN) observation->ready_mask |= Observation::kTimerReady;
    }
    for (auto& fd : descriptors) {
      if (fd.revents & (POLLERR | POLLHUP | POLLNVAL)) return EIO;
      uint64_t count;
      if (fd.revents & POLLIN)
        while (read(fd.fd, &count, sizeof(count)) < 0 && errno == EINTR) {}
    }
    return 0;
  }
 private:
  static uint64_t monotonic_ns() noexcept {
    timespec now{};
    if (clock_gettime(CLOCK_MONOTONIC, &now)) return 0;
    return uint64_t(now.tv_sec) * 1000000000 + now.tv_nsec;
  }
  int events_, timer_;
};
}  // namespace qyh_posture_control
