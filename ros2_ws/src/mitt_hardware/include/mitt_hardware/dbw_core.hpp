// Copyright 2026 MRider team contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef MITT_HARDWARE__DBW_CORE_HPP_
#define MITT_HARDWARE__DBW_CORE_HPP_

#include <cstddef>
#include <cstdint>

namespace mitt_hardware
{

// The firmware's measured angle and requested angle must use the SAME basis.
// This is a calibration decision; the DbwStatus message alone does not tell us
// whether the sensor measures the left wheel, right wheel, or virtual centre.
enum class SteeringReference {Center, Left, Right};

struct Config
{
  double wheelbase{0.0};                  // m
  double track_width{0.0};                // m, symmetric front/rear model
  double wheel_radius{0.0};               // m
  double meters_per_tick{0.0};            // measured signed encoder scale
  double max_speed{0.0};                  // m/s, command envelope
  double max_steering_angle{0.0};         // rad, equivalent centre angle
  double status_timeout{0.2};             // s, also enforced by ROS adapter
  double future_tolerance{0.05};          // s, also enforced by ROS adapter
  double steering_pair_tolerance{0.02};   // rad, equivalent centre disagreement
  double max_tick_speed{3.0};             // m/s, feedback plausibility bound
  double rear_speed_tolerance{0.05};      // m/s, individual rear command residual
  double feedback_steering_tolerance{0.02};  // rad beyond calibrated centre limit
  double steering_glitch_timeout{0.5};  // s past that limit before it is a fault
  bool measured_steering_stop{true};    // false: never fault on it, only hold
  double max_write_gap{0.1};            // s between controller writes before the DBW stops
  bool steering_stall_stop{true};
  bool rear_split_check{true};         // false: left/right rear speeds need not match the steering       // false: FAULT_STALL is left to firmware
  // false: an encoder jump beyond max_tick_speed is dropped from odometry and
  // counted instead of stopping the DBW (vehicle 1: E-stop contactor spike).
  bool encoder_jump_stop{true};
  // true: DbwStatus faults stop the DBW only while the firmware is AUTONOMOUS.
  // Before arming the firmware ignores commands (vehicle 1: camera start-up gap).
  bool faults_only_in_autonomous{false};
  SteeringReference steering_reference{SteeringReference::Center};
  bool allow_reverse{false};
};

// All geometry/calibration must be provided. No inherited encoder PPR or
// vehicle dimensions are assumed. Throws std::invalid_argument on failure.
void validate_config(const Config & config);

struct JointCommand
{
  double left_steer;
  double right_steer;
  double left_rear_velocity;   // rad/s
  double right_rear_velocity;  // rad/s
};

struct VehicleCommand
{
  double steering_angle;  // rad, configured firmware measurement basis
  double speed;           // signed m/s, rear axle centre
  bool steering_clamped = false;  // the request exceeded max_steering_angle
};

// Convert the controller's Ackermann pair to one DBW steering/speed request.
// Infeasible inputs throw; silently clamping changes the requested trajectory.
VehicleCommand to_dbw(const JointCommand & command, const Config & config);

struct Feedback
{
  double steering_angle;  // MEASURED angle, never steering_setpoint
  double wheel_speed;     // signed m/s, shared rear encoder
  std::int32_t drive_ticks;
};

struct JointFeedback
{
  double left_steer;
  double right_steer;
  // Both rear joints share these readings: there is only one drive encoder.
  double rear_position;  // rad, relative to the first valid feedback
  double rear_velocity;  // rad/s
  // Passive front wheels have no encoders. These are visualisation estimates
  // integrated from measured vehicle speed, not independent measurements.
  double front_position;
  double front_velocity;
};

class FeedbackTracker
{
public:
  explicit FeedbackTracker(const Config & config);
  JointFeedback update(const Feedback & feedback, double measurement_dt);
  void reset();
  // Encoder jumps dropped from odometry (encoder_jump_stop false). Not reset.
  std::size_t encoder_jumps() const {return encoder_jumps_;}

private:
  Config config_;
  bool initialized_{false};
  std::size_t encoder_jumps_{0};
  std::int32_t previous_ticks_{0};
  double rear_position_{0.0};
  double front_position_{0.0};
  double previous_speed_{0.0};
  double last_curvature_{0.0};  // last measured steering within the limit
  double over_limit_s_{0.0};    // how long measured steering has been past it
};

}  // namespace mitt_hardware
#endif  // MITT_HARDWARE__DBW_CORE_HPP_
