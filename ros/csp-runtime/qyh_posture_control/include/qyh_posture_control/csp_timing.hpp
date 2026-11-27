#ifndef QYH_POSTURE_CONTROL__CSP_TIMING_HPP_
#define QYH_POSTURE_CONTROL__CSP_TIMING_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace qyh_posture_control::timing {

struct CspReplyPolicy {
  static constexpr uint64_t warning_ns = 40000000;
  static constexpr uint64_t maximum_ns = 50000000;
  static constexpr int consecutive_limit = 3;
  // The CAN worker rejects completions at or after its deadline.
  static constexpr uint64_t deadline(uint64_t submitted) { return submitted + maximum_ns + 1; }
  int consecutive = 0;
  bool record(bool late) {
    consecutive = late ? consecutive + 1 : 0;
    return consecutive >= consecutive_limit;
  }
};

struct SupervisionCycle {
  uint64_t period_ns = 10000000;
  double warning_seconds() const { return period_ns == 10000000 ? .015 : .008; }
  double hard_seconds() const { return period_ns == 10000000 ? .030 : .020; }
  bool fault(double dt, int& consecutive) const {
    consecutive = dt > warning_seconds() ? consecutive + 1 : 0;
    return !std::isfinite(dt) || dt <= 0 || dt > hard_seconds() || consecutive >= 3;
  }
};

// Independent of the safety loop. Late slots are discarded; callers sample
// the current trajectory once, never replay missed targets on subsequent ticks.
class TargetClock {
 public:
  explicit TargetClock(uint64_t period_ns = 10000000) : period_(period_ns) {}
  void reset() { next_ = 0; }
  bool due(uint64_t now) const { return !next_ || now >= next_; }
  uint64_t next() const { return next_; }
  uint64_t period() const { return period_; }
  void submitted(uint64_t now) {
    next_ = now + period_;
  }
 private:
  uint64_t period_, next_ = 0;
};

enum Metric : size_t {
  ToQueue, Queue, PrepareLocks, Sdk, Ack, EndToEnd, SubmitGap, CompletionGap,
  DeadlineBudget, CompletionSlack, MetricCount
};
inline constexpr std::array<const char*, MetricCount> kMetricNames{{
    "to_can_queue_ms", "can_queue_wait_ms", "prepare_locks_ms", "sdk_ms",
    "ack_ms", "end_to_end_ms", "submit_gap_ms", "completion_gap_ms",
    "deadline_budget_ms", "completion_slack_ms"}};
inline double duration_ms(uint64_t from, uint64_t to) {
  return from && to >= from ? (to - from) / 1e6 : -1.;
}
struct Sample {
  std::array<double, MetricCount> ms;
  Sample() {
    ms.fill(-1.);
    ms[CompletionSlack] = std::numeric_limits<double>::quiet_NaN();
  }
};
struct Distribution {
  size_t count = 0;
  double mean = 0, p99 = 0, p999 = 0, minimum = 0, maximum = 0;
};

// Fixed memory and O(1) writes under the control lock. Copies and percentile
// sorting belong to the diagnostics callback, never the control/ACK path.
template<size_t Capacity = 2048>
struct Window {
  std::array<Sample, Capacity> samples;
  size_t size = 0, cursor = 0;
  uint64_t results = 0, failures = 0, late = 0, missing_acks = 0;
  void reset() {
    size = cursor = 0;
    results = failures = late = missing_acks = 0;
  }
  void add(const Sample& sample, bool success, bool warning) {
    samples[cursor] = sample;
    cursor = (cursor + 1) % Capacity;
    size = std::min(size + 1, Capacity);
    ++results;
    if (!success) ++failures;
    if (warning) ++late;
  }
  Distribution distribution(size_t metric) const {
    std::vector<double> values;
    values.reserve(size);
    for (size_t i = 0; i < size; ++i) {
      const auto value = samples[i].ms[metric];
      // Slack can be negative; -1 is an unavailable sentinel for other metrics.
      if (std::isfinite(value) && (metric == CompletionSlack || value >= 0))
        values.push_back(value);
    }
    Distribution out;
    out.count = values.size();
    if (values.empty()) return out;
    std::sort(values.begin(), values.end());
    for (double value : values) out.mean += value / values.size();
    out.minimum = values.front();
    out.maximum = values.back();
    out.p99 = values[static_cast<size_t>(std::ceil(.99 * values.size())) - 1];
    out.p999 = values[static_cast<size_t>(std::ceil(.999 * values.size())) - 1];
    return out;
  }
};
}  // namespace qyh_posture_control::timing
#endif
