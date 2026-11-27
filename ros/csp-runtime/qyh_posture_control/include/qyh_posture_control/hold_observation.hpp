#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>

namespace qyh_posture_control {

inline constexpr int kSettledInputRpm = 3;
inline constexpr int kPpHoldingInputRpm = 6;
// One historical observation in the mechanical settle window only.
inline constexpr int kSettleSpikeRpm = kSettledInputRpm + 1;

class SettleTail {
 public:
  void reset() { size_ = next_ = 0; }

  void observe(uint64_t stamp, int raw, int rpm) {
    if (!stamp) return;
    if (size_) {
      auto& last = samples_[(next_ + samples_.size() - 1) % samples_.size()];
      if (stamp < last.stamp) return;
      if (stamp == last.stamp) {
        // An SDK batch can contain two real PDOs with one timestamp. Keep
        // both extrema but grant only one observation of elapsed time.
        last.raw = raw;
        last.low = std::min(last.low, raw);
        last.high = std::max(last.high, raw);
        last.peak_speed = std::max(last.peak_speed, std::abs(rpm));
        return;
      }
      if (stamp - last.stamp > 30000000) reset();
    }
    samples_[next_] = {stamp, raw, raw, raw, std::abs(rpm)};
    next_ = (next_ + 1) % samples_.size();
    size_ = std::min(size_ + 1, samples_.size());
  }

  bool converged(int target, int tolerance, int settled_rpm = kSettledInputRpm) const {
    if (size_ < 4) return false;
    const auto& last = back(0);
    if (last.peak_speed > settled_rpm) return false;
    int low = last.raw, high = last.raw;
    unsigned speed_spikes = 0, tail_samples = 0;
    // Include the sample bracketing each time boundary. Counting only the
    // endpoints would miss an excursion that returned to its starting count.
    bool tail_covered = false;
    for (size_t n = 0; n < size_; ++n) {
      const auto& s = back(n);
      const auto age = last.stamp - s.stamp;
      if (!tail_covered) {
        ++tail_samples;
        low = std::min(low, s.low);
        high = std::max(high, s.high);
        if (low < target - tolerance || high > target + tolerance || high - low > 2 ||
            s.peak_speed > settled_rpm + 1) return false;
        if (s.peak_speed > settled_rpm && ++speed_spikes > 1) return false;
        tail_covered = age >= 50000000;
        if (tail_covered && (tail_samples < 4 || std::abs(s.raw - last.raw) > 1)) return false;
      }
      if (age >= 100000000) return std::abs(s.raw - last.raw) <= 1;
    }
    return false;
  }

 private:
  struct Sample { uint64_t stamp; int raw, low, high, peak_speed; };
  std::array<Sample, 64> samples_{};
  size_t size_ = 0, next_ = 0;
  const Sample& back(size_t n) const {
    return samples_[(next_ + samples_.size() - 1 - n) % samples_.size()];
  }
};

// Read-only comparison for confirmed, powered CAN 5 PP holds. Decisions
// never control a drive. A stop ends the observation at the intervention.
struct Can5HoldReview {
  uint64_t frames = 0, excursions = 0, recovered = 0, trips = 0, interrupted = 0;
  uint64_t first_ns = 0, decision_ns = 0, last_stamp = 0;
  int first_delta = 0, first_rpm = 0;
  const char* outcome = "none";
  bool pending = false, tripped = false;

  void begin() { pending = tripped = false; last_stamp = 0; }
  void decide(const char* reason, uint64_t now) {
    outcome = reason;
    decision_ns = now;
    pending = false;
    tripped = true;
    ++trips;
  }
  void check_time(uint64_t now) {
    if (pending && now >= first_ns + 20000000) decide("timeout", now);
  }
  void end(uint64_t now) {
    if (pending) {
      pending = false;
      outcome = "interrupted";
      decision_ns = now;
      ++interrupted;
    }
  }
  void observe(uint64_t stamp, uint64_t now, int delta, int rpm, int hard_counts) {
    check_time(now);
    if (tripped || stamp < last_stamp) return;
    const bool hard = std::abs(delta) > hard_counts || std::abs(rpm) >= 4;
    if (stamp == last_stamp && !hard) return;
    last_stamp = stamp;
    ++frames;
    const bool outside = std::abs(delta) > 1 || std::abs(rpm) > 2;
    if (!pending && outside) {
      ++excursions;
      pending = true;
      outcome = "pending";
      first_ns = stamp;
      decision_ns = 0;
      first_delta = delta;
      first_rpm = rpm;
    }
    if (hard) decide("hard_limit", now);
    else if (pending && stamp > first_ns) {
      if (outside || std::abs(delta - first_delta) > 1) decide("persistent_or_moving", now);
      else {
        pending = false;
        outcome = "recovered";
        decision_ns = now;
        ++recovered;
      }
    }
    check_time(now);
  }
};

}  // namespace qyh_posture_control
