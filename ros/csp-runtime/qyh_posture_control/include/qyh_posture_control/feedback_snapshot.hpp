#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace qyh_posture_control {

struct StartFeedbackLimits {
  uint64_t age_ms, skew_ns;

  bool accepts_after(uint64_t oldest, uint64_t newest, uint64_t ack, uint64_t now) const {
    return ack && oldest > ack && newest >= oldest && newest <= now &&
           now - oldest <= age_ms * 1000000 && newest - oldest <= skew_ns;
  }
};
inline constexpr StartFeedbackLimits kTransitionStartFeedback{30, 10000000};
inline constexpr StartFeedbackLimits kHeldCspStartFeedback{40, 15000000};

// Match C# WholeBodyController.Feedback: the latest four samples form a
// usable snapshot when their source skew is bounded. Requiring every axis to
// advance since the previous snapshot can starve a fresh, coherent candidate.
// Source stamps are never changed; consumers still enforce per-axis age and
// observe every latest fault independently of this pose snapshot.
template<class Sample, size_t N>
bool update_feedback_snapshot(const std::array<Sample, N>& latest,
                              std::array<Sample, N>& complete,
                              size_t axis,
                              uint64_t maximum_skew_ns = kTransitionStartFeedback.skew_ns) {
  static_assert(N > 0 && N < 64);
  if (axis >= N) return false;
  const auto [first, last] = std::minmax_element(
      latest.begin(), latest.end(),
      [](const auto& a, const auto& b) { return a.full_ns < b.full_ns; });
  if (!first->full_ns || last->full_ns - first->full_ns > maximum_skew_ns)
    return false;
  complete = latest;
  return true;
}

}  // namespace qyh_posture_control
