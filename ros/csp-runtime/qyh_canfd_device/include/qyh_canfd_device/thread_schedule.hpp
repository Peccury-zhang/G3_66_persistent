#pragma once

#include <pthread.h>
#include <sched.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <future>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>

namespace qyh_canfd_device {

struct ThreadSchedule {
  int cpu = -1;
  int fifo_priority = 0;
  bool allow_outside_inherited_affinity = false;

  bool selected() const { return cpu >= 0; }
};

inline ThreadSchedule thread_schedule(int64_t cpu, int64_t priority = 0,
                                      bool allow_outside_inherited_affinity = false) {
  constexpr int max_qualification_priority = 10;
  if (cpu < -1 || cpu >= CPU_SETSIZE)
    throw std::invalid_argument("thread CPU must be -1 or in [0, CPU_SETSIZE)");
  if (priority < 0 || priority > max_qualification_priority ||
      (priority > 0 && cpu == -1))
    throw std::invalid_argument("CSP FIFO priority must be 0 or in [1, 10] with an explicit CPU");
  return {static_cast<int>(cpu), static_cast<int>(priority), allow_outside_inherited_affinity};
}

struct ThreadScheduleState {
  long tid = 0;
  int policy = -1;
  int priority = -1;
  cpu_set_t affinity{};

  std::string describe() const {
    std::ostringstream out;
    out << "tid=" << tid << ", policy=";
    switch (policy) {
      case SCHED_OTHER: out << "SCHED_OTHER"; break;
      case SCHED_FIFO: out << "SCHED_FIFO"; break;
      case SCHED_RR: out << "SCHED_RR"; break;
      default: out << policy; break;
    }
    out << ", priority=" << priority << ", cpu_mask=";
    const char* separator = "";
    for (int i = 0; i < CPU_SETSIZE; ++i) {
      if (!CPU_ISSET(i, &affinity)) continue;
      out << separator << i;
      separator = ",";
    }
    return out.str();
  }
};

class ThreadScheduleError : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

inline void apply_thread_schedule(const char* name, pthread_t worker,
                                  ThreadSchedule profile, ThreadScheduleState& state) {
  const auto check = [name, &state](int rc, const char* operation) {
    if (rc == 0) return;
    throw ThreadScheduleError(std::string(name) + " schedule qualification failed at " +
      operation + ": " + std::error_code(rc, std::generic_category()).message() +
      " (" + state.describe() + ")");
  };
  const auto read_back = [&] {
    sched_param parameters{};
    check(pthread_getschedparam(worker, &state.policy, &parameters), "getschedparam");
    state.priority = parameters.sched_priority;
    check(pthread_getaffinity_np(worker, sizeof(state.affinity), &state.affinity), "getaffinity");
  };
  read_back();
  check(state.policy == SCHED_OTHER && state.priority == 0 ? 0 : EINVAL,
        "expected inherited SCHED_OTHER");
  // The reserved CSP thread may expand beyond the runtime's housekeeping
  // mask. Linux still enforces the outer cpuset and online CPUs.
  check((profile.allow_outside_inherited_affinity || CPU_ISSET(profile.cpu, &state.affinity)) ? 0 : EINVAL,
        "requested CPU outside inherited affinity");

  cpu_set_t mask;
  CPU_ZERO(&mask);
  CPU_SET(profile.cpu, &mask);
  check(pthread_setaffinity_np(worker, sizeof(mask), &mask), "setaffinity");
  read_back();
  if (profile.fifo_priority) {
    sched_param parameters{};
    parameters.sched_priority = profile.fifo_priority;
    check(pthread_setschedparam(worker, SCHED_FIFO, &parameters), "setschedparam");
    read_back();
  }
  const int expected_policy = profile.fifo_priority ? SCHED_FIFO : SCHED_OTHER;
  check(state.policy == expected_policy && state.priority == profile.fifo_priority &&
        CPU_EQUAL(&state.affinity, &mask) ? 0 : EINVAL, "effective scheduling readback");
}

// A selected worker cannot touch the control or SDK loop until the creator
// has applied and verified its settings. Failures are reported by the creator.
template<typename Run>
std::thread start_scheduled_worker(const char* name, ThreadSchedule profile,
                                   ThreadScheduleState& state, Run run) {
  if (!profile.selected()) return std::thread(std::move(run));
  std::promise<bool> start;
  std::promise<long> tid;
  auto worker_tid = tid.get_future();
  std::thread worker([run = std::move(run), proceed = start.get_future(),
                      tid = std::move(tid)]() mutable {
    tid.set_value(syscall(SYS_gettid));
    if (proceed.get()) run();
  });
  try {
    state.tid = worker_tid.get();
    apply_thread_schedule(name, worker.native_handle(), profile, state);
  } catch (...) {
    start.set_value(false);
    worker.join();
    throw;
  }
  start.set_value(true);
  return worker;
}

}  // namespace qyh_canfd_device
