#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace qyh_posture_control::wbc {

// Model order is M1..M4: yaw, upper bend, middle bend, bottom bend.
using Joints = std::array<double, 4>;
using Raw = std::array<int16_t, 4>;
inline constexpr double kPi = 3.141592653589793238462643383279502884;
inline constexpr double kPositionTolerance = .0001;
inline constexpr double kIkAngleTolerance = .000174532925;
inline constexpr double kStartPositionM = .0005;
inline constexpr double kStartPitchDeg = .05;
inline constexpr double kStartYawDeg = .05;
inline constexpr double kReachedPitchDeg = .05;
bool reached_pitch_in_band(double error_deg);
inline constexpr double kAlpha = -1.5708;
inline constexpr double kEncoderCount = 2 * kPi / 65536;
inline constexpr double kPlanningMarginDeg = .4;
inline constexpr double kAlarmMarginDeg = .2;
inline constexpr double kStopTime = 2;
inline constexpr int kCspMaxStepRaw = 90;
inline constexpr double kCspMaxInterval = .020;

struct Pose {
  double x{};
  double z{};
  double pitch{};
  double yaw{};
};
struct Range { double low{}; double high{}; };
enum class LimitZone { Planning, LowerParking, UpperParking, Alarm };
enum class PositionPriority { Both, Height, ForeAft };

class PlanningError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

struct Options {
  // Called throughout endpoint search, IK, continuous proofs and sample checks.
  std::function<bool()> cancelled;
  std::chrono::milliseconds timeout{5000};
  std::optional<Joints> measured_start;
};

struct Calibration {
  // Output/display degrees, matching the reference app's calibration.json.
  std::array<Range, 4> display_limits_deg{{{-172, 172}, {-100, 15}, {-10, 143}, {-54, 10}}};
  std::array<int, 4> signs{{-1, -1, 1, -1}};
  double forward_limit{.35};
  double backward_limit{.50};

  void validate() const;
  Range bounds(std::size_t axis) const;
  std::pair<int, int> raw_limits(std::size_t axis) const;
  double joint_from_raw(std::size_t axis, int raw) const;
  Joints decode(const Raw & raw) const;
  Raw encode(const Joints & joints) const;
  Calibration planning_limits() const;
  void check(const Joints & joints, bool task = true) const;
  void check_angles(const Joints & joints, double tolerance = 1e-12) const;
  void check_start(const Joints & joints) const;
  unsigned parking_start_axes(const Joints & start, const Joints & measured) const;
  void check_parking_direction(unsigned axes, const Joints & start, const Joints & measured,
                               const Joints & first_target) const;
  void check_x(double x) const;
  Range alarm_bounds(std::size_t axis) const;
  LimitZone zone(std::size_t axis, double joint, bool stationary_hysteresis = false) const;
  std::string fingerprint() const;
};

struct Limits {
  double speed_rpm{8};
  double accel_rpm_s{60};
  void validate() const;
};

struct Workspace {
  double minimum_height_mm{466};
  double maximum_height_mm{972};
  void check_height(double metres, double feedback_tolerance_mm = 0) const;
};

struct Leg {
  Joints from{};
  Joints to{};
  double duration{};
  // Used only by the reference app's independent quintic parking recovery.
  bool independent_fifth{false};
  Joints axis_durations{};
  Joints at(double time) const;
};

struct PreviewSample {
  double time{};
  Joints joints{};
  Raw raw{};
  Pose pose{};
};

struct Plan {
  Joints start{};
  Joints end{};
  double duration{};
  double max_advance{kCspMaxInterval};
  std::vector<Leg> legs;
  std::string calibration_fingerprint;
  Pose resolved{};
  bool parking_recovery{false};
  double peak_speed_rpm{};

  Joints at(double time) const;
  std::vector<PreviewSample> preview(const Calibration & calibration, double step = .05) const;
};

// Conservative enclosure for independent (possibly reversing) servo axes.
bool servo_box_valid(const Calibration& planning, const Workspace& workspace,
                     Joints low, Joints high, double uncertainty);
double wrap(double angle);
Pose forward(const Joints & joints);
bool matches(const Pose & target, const Joints & joints);
bool matches(const Pose & target, const Joints & joints, double pitch_limit);
bool matches_start(const Pose & target, const Joints & joints, double pitch_limit = kStartPitchDeg * kPi / 180);
Joints runtime_joints(const Joints & model_joints);
Joints model_joints(const Joints & runtime_joints);
// Caller supplies chain FK against the current URDF, with model/runtime mapping.
void validate_model(const std::function<Pose(const Joints &)> & urdf_forward);
Workspace workspace(const Calibration & calibration);
std::optional<Joints> inverse_analytic(const Calibration & calibration, const Pose & target,
                                      const Joints & seed, int branch = 1);
Joints inverse(const Calibration & calibration, const Pose & target, const Joints & seed,
               int branch = 1, const Options & options = {});
Joints inverse_numerical(const Calibration & calibration, const Pose & target, const Joints & seed,
                         int branch = 1, const Options & options = {});
Pose resolve_centered_endpoint(const Calibration & calibration, const Pose & target,
                               const Options & options = {});
Plan create_smooth(const Calibration & calibration, const Joints & start, const Pose & target,
                   const Limits & limits = {}, PositionPriority priority = PositionPriority::Both,
                   bool keep_pitch = false, const Options & options = {});
Plan create_home(const Calibration & calibration, const Joints & start,
                 const Limits & limits = {}, const Options & options = {});
Plan create_parking_recovery(const Calibration & calibration, const Joints & holding,
                             const Joints & measured, const Options & options = {});

// Also used by the executor for the shared two-second controlled stop clock.
double stopped_trajectory_time(double start, double stop_elapsed, double duration);
double smooth_duration(const Joints & from, const Joints & to, const Limits & limits);

}  // namespace qyh_posture_control::wbc
