#pragma once

#include "qyh_posture_control/wbc_model.hpp"

#include <memory>

namespace qyh_posture_control::servo {
using wbc::Joints;

struct Motion {
  Joints q{}, v{}, a{};
};

struct Sample {
  int64_t stamp_ns{};
  uint64_t seq{}, expires_ns{};
  bool joints{};
  wbc::Pose pose{};
  Joints model_q{};
};

// Oldest to newest. Position history is for derivatives, never a FIFO of commands.
struct History {
  std::array<Sample, 3> samples{};
  size_t size{};
  void push(const Sample& sample);
  const Sample& latest() const { return samples[size - 1]; }
};

struct Limits {
  double speed{}, accel{}, jerk{}, period{};
  Joints lag{};  // rad, by model axis
  double tracking_error{};  // rad beyond motion during the feedback interval
};

// Measured delay was 147..170 ms. Use completed commands on the host clock.
inline constexpr uint64_t kResponseWindowNs = 220000000;
inline constexpr double kMaxFollowingError = 12*wbc::kPi/180;
inline constexpr int kMovingResidualCounts = 32;

struct RawEnvelope {
  wbc::Raw low{}, high{};
  std::array<int,4> largest_step{};
};

class CommandHistory {
 public:
  void reset(const wbc::Raw& anchor);
  void push(uint64_t completed, const wbc::Raw& raw);
  RawEnvelope range(uint64_t first, uint64_t last) const;
  void check(size_t axis, uint64_t pdo_stamp, int measured, int latest,
             uint64_t period_ns) const;
 private:
  struct Entry { uint64_t stamp{}; wbc::Raw raw{}; };
  std::array<Entry,96> entries_{};
  wbc::Raw initial_{};
  size_t next_{}, count_{};
};

struct MotionEnvelope {
  Joints low{}, high{}, peak_speed{};
};

// PDO speed is reported in whole input-shaft rpm with a 161:1 ratio.
inline double observed_speed_limit(double commanded) {
  return 1.10*commanded + wbc::kPi/(30*161);
}

class Brake;
struct Candidate {
  Motion next;
  std::shared_ptr<const Brake> brake;
  Joints lag{};
  wbc::Pose resolved{};
  uint64_t seq{}, expires_ns{};
  bool limited{};
};

Candidate prepare(const Motion& from, const History&, const Limits&,
                  const wbc::Calibration&, const wbc::Workspace&,
                  const MotionEnvelope* recent = nullptr);
Motion braking_sample(const Brake&, double elapsed, bool& finished);
}  // namespace qyh_posture_control::servo
