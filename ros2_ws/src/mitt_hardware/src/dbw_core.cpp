// Copyright 2026 MRider team contributors
// SPDX-License-Identifier: Apache-2.0
#include "mitt_hardware/dbw_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace mitt_hardware
{
namespace
{
constexpr double kHalfPi = 1.57079632679489661923;
constexpr double kNumericalTolerance = 1e-9;
// The official firmware contract caps its road-wheel angle at +/-22.5 deg.
constexpr double kFirmwareAngleLimit = 0.3927;

void require(bool condition, const char * message)
{
  if (!condition) {
    throw std::invalid_argument(message);
  }
}

void positive(double value, const char * name)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and positive");
  }
}

double wheel_angle(double curvature, double lateral_offset, double wheelbase)
{
  const double denominator = 1.0 - curvature * lateral_offset;
  require(denominator > 0.0, "curvature places an Ackermann wheel past 90 degrees");
  return std::atan(wheelbase * curvature / denominator);
}

double curvature_from_angle(double angle, double lateral_offset, double wheelbase)
{
  require(std::isfinite(angle) && std::abs(angle) < kHalfPi,
    "steering angle must be finite and within (-pi/2, pi/2)");
  const double tangent = std::tan(angle);
  const double denominator = wheelbase + lateral_offset * tangent;
  require(denominator > 0.0, "steering angle has invalid Ackermann geometry");
  const double curvature = tangent / denominator;
  require(std::isfinite(curvature), "steering curvature is nonfinite");
  return curvature;
}

double reference_offset(const Config & config)
{
  switch (config.steering_reference) {
    case SteeringReference::Center:
      return 0.0;
    case SteeringReference::Left:
      return config.track_width / 2.0;
    case SteeringReference::Right:
      return -config.track_width / 2.0;
  }
  throw std::invalid_argument("unknown steering reference");
}

std::int64_t signed_tick_delta(std::int32_t current, std::int32_t previous)
{
  // Conversion to uint32_t is defined modulo 2^32. Compute the difference in
  // 64 bits and explicitly choose the shortest signed modulo displacement.
  // Avoid overflowing signed int32_t and implementation-defined casts back.
  const std::uint32_t raw = static_cast<std::uint32_t>(current) -
    static_cast<std::uint32_t>(previous);
  const std::int64_t delta = static_cast<std::int64_t>(raw);
  return raw > 0x7fffffffU ? delta - 0x100000000LL : delta;
}
}  // namespace

void validate_config(const Config & config)
{
  positive(config.wheelbase, "wheelbase");
  positive(config.track_width, "track_width");
  positive(config.wheel_radius, "wheel_radius");
  positive(config.meters_per_tick, "meters_per_tick");
  positive(config.max_speed, "max_speed");
  positive(config.max_steering_angle, "max_steering_angle");
  positive(config.status_timeout, "status_timeout");
  require(config.status_timeout <= 0.5, "status_timeout exceeds 500 ms DBW contract");
  require(std::isfinite(config.future_tolerance) && config.future_tolerance >= 0.0 &&
    config.future_tolerance <= config.status_timeout,
    "future_tolerance must be finite, nonnegative and no greater than status_timeout");
  positive(config.steering_pair_tolerance, "steering_pair_tolerance");
  require(config.steering_pair_tolerance < config.max_steering_angle,
    "steering_pair_tolerance must be smaller than max_steering_angle");
  positive(config.rear_speed_tolerance, "rear_speed_tolerance");
  require(config.rear_speed_tolerance <= config.max_speed,
    "rear_speed_tolerance must not exceed max_speed");
  positive(config.max_tick_speed, "max_tick_speed");
  require(config.max_tick_speed >= config.max_speed,
    "feedback plausibility bound must cover max_speed");
  require(std::isfinite(config.feedback_steering_tolerance) &&
    config.feedback_steering_tolerance >= 0.0 &&
    config.feedback_steering_tolerance < config.max_steering_angle,
    "feedback_steering_tolerance must be finite, nonnegative and below steering limit");
  require(config.max_steering_angle < kHalfPi,
    "max_steering_angle must be less than pi/2");
  const double curvature = std::tan(config.max_steering_angle) / config.wheelbase;
  require(curvature * config.track_width / 2.0 < 1.0,
    "configured steering limit has impossible inner-wheel geometry");
  // A centre limit can be legal while the measured inner wheel exceeds the
  // firmware limit; validate both turn directions for the selected basis.
  const double offset = reference_offset(config);
  for (double sign : {-1.0, 1.0}) {
    require(std::abs(wheel_angle(sign * curvature, offset, config.wheelbase)) <=
      kFirmwareAngleLimit + kNumericalTolerance,
      "configured steering envelope exceeds the firmware angle limit in its sensor basis");
  }
}

VehicleCommand to_dbw(const JointCommand & command, const Config & config)
{
  validate_config(config);
  const double half_track = config.track_width / 2.0;
  require(std::isfinite(command.left_steer) && std::isfinite(command.right_steer),
    "front steering command is nonfinite");
  // Near +/-90 deg a wheel angle has no Ackermann curvature (the inner wheel
  // passes the turn centre). The controller asks for that when the speed is
  // ~0 with a yaw rate, as at a forward/reverse switch (vehicle 1, 2026-12-20,
  // Reeds-Shepp goals): it is a full-lock request, clamped below, not a fault.
  const auto no_geometry = [&config](double angle, double offset) {
      return std::abs(angle) >= kHalfPi - 1e-6 ||
             config.wheelbase + offset * std::tan(angle) <= 0.0;
    };
  const bool full_lock = no_geometry(command.left_steer, half_track) ||
    no_geometry(command.right_steer, -half_track);
  // Both wheels must ask for the same full-lock turn; one wheel at 90 deg with
  // the other near straight is a broken command, not a tight turn.
  require(!full_lock || (command.left_steer * command.right_steer > 0.0 &&
    std::min(std::abs(command.left_steer), std::abs(command.right_steer)) >
    config.max_steering_angle), "front steering commands disagree on equivalent centre angle");
  double left_curvature = 0.0;
  double right_curvature = 0.0;
  double left_centre = std::copysign(kHalfPi, command.left_steer + command.right_steer);
  double right_centre = left_centre;
  if (!full_lock) {
    left_curvature = curvature_from_angle(command.left_steer, half_track, config.wheelbase);
    right_curvature = curvature_from_angle(command.right_steer, -half_track, config.wheelbase);
    left_centre = std::atan(config.wheelbase * left_curvature);
    right_centre = std::atan(config.wheelbase * right_curvature);
    require(std::abs(left_centre - right_centre) <=
      config.steering_pair_tolerance + kNumericalTolerance,
      "front steering commands disagree on equivalent centre angle");
  }
  // Check each proposed centre angle before combining; averaging a violating
  // wheel with a smaller request must not conceal the violation. Over the
  // limit the request is clamped to the limit, not refused (vehicle 1,
  // 2026-12-19): at a Nav2 start the smoothed speed is near zero while the
  // yaw rate is not, so the controller asks for a near-90 degree angle and a
  // refusal latched the DBW stopped on the first goal.
  const bool clamped = std::max(std::abs(left_centre), std::abs(right_centre)) >
    config.max_steering_angle + kNumericalTolerance;
  const double curvature = clamped ?
    std::copysign(std::tan(config.max_steering_angle) / config.wheelbase,
    left_centre + right_centre) :
    (left_curvature + right_curvature) / 2.0;
  const double output_angle = wheel_angle(curvature, reference_offset(config), config.wheelbase);
  require(std::abs(output_angle) <= kFirmwareAngleLimit + kNumericalTolerance,
    "steering command exceeds firmware angle limit");

  require(std::isfinite(command.left_rear_velocity) &&
    std::isfinite(command.right_rear_velocity), "rear wheel command is nonfinite");
  const double left_speed = command.left_rear_velocity * config.wheel_radius;
  const double right_speed = command.right_rear_velocity * config.wheel_radius;
  require(std::isfinite(left_speed) && std::isfinite(right_speed),
    "rear wheel command conversion overflow");
  require(!(left_speed < -kNumericalTolerance && right_speed > kNumericalTolerance) &&
    !(right_speed < -kNumericalTolerance && left_speed > kNumericalTolerance),
    "opposite rear wheel directions cannot be sent to one drive channel");
  const double speed = left_speed / 2.0 + right_speed / 2.0;
  require(std::abs(speed) <= config.max_speed + kNumericalTolerance,
    "vehicle speed exceeds configured limit");
  require(config.allow_reverse || (left_speed >= 0.0 && right_speed >= 0.0),
    "reverse command is disabled");
  // The rear pair was computed for the unclamped curvature, so it is only
  // checked against the steering when nothing was clamped.
  const double expected_left = speed * (1.0 - curvature * half_track);
  const double expected_right = speed * (1.0 + curvature * half_track);
  // The controller (open_loop false) splits the rear pair with the *measured*
  // steering angle, so it disagrees with the commanded one while the steering
  // moves. One drive channel only uses the mean, so the check can be turned off.
  require(clamped || !config.rear_split_check || std::max(std::abs(left_speed - expected_left),
    std::abs(right_speed - expected_right)) <=
    config.rear_speed_tolerance + kNumericalTolerance,
    "rear wheel commands disagree with steering curvature");
  return {output_angle, speed, clamped};
}

FeedbackTracker::FeedbackTracker(const Config & config)
: config_(config)
{
  validate_config(config_);
}

JointFeedback FeedbackTracker::update(const Feedback & feedback, double measurement_dt)
{
  require(std::isfinite(measurement_dt) && measurement_dt >= 0.0,
    "measurement interval must be finite and nonnegative");
  // Measured steering past the plausibility limit is a glitch (the last accepted
  // angle is reported) unless it lasts steering_glitch_timeout: the camera-steer
  // reading spikes for a frame or two (vehicle 1, 2026-12-20).
  require(std::isfinite(feedback.steering_angle), "measured steering is nonfinite");
  double curvature = last_curvature_;
  bool over_limit = std::abs(feedback.steering_angle) >= kHalfPi;
  if (!over_limit) {
    const double measured = curvature_from_angle(
      feedback.steering_angle, reference_offset(config_), config_.wheelbase);
    over_limit = std::abs(std::atan(config_.wheelbase * measured)) >
      config_.max_steering_angle + config_.feedback_steering_tolerance + kNumericalTolerance;
    if (!over_limit) {curvature = measured;}
  }
  const double next_over_limit_s =
    over_limit ? over_limit_s_ + (initialized_ ? measurement_dt : 0.0) : 0.0;
  if (config_.measured_steering_stop && over_limit &&
    next_over_limit_s >= config_.steering_glitch_timeout)
  {
    throw std::invalid_argument(
            "measured steering " + std::to_string(feedback.steering_angle) +
            " rad exceeds calibrated plausibility limit for " +
            std::to_string(next_over_limit_s) + " s");
  }
  require(std::isfinite(feedback.wheel_speed) &&
    std::abs(feedback.wheel_speed) <= config_.max_tick_speed,
    "measured wheel speed is nonfinite or implausible");
  const double left_angle = wheel_angle(curvature, config_.track_width / 2.0, config_.wheelbase);
  const double right_angle = wheel_angle(curvature, -config_.track_width / 2.0, config_.wheelbase);
  const double wheel_velocity = feedback.wheel_speed / config_.wheel_radius;
  require(std::isfinite(wheel_velocity), "measured wheel velocity conversion overflow");
  double next_rear = rear_position_;
  double next_front = front_position_;
  bool dropped_jump = false;
  if (initialized_) {
    require(measurement_dt > 0.0 && measurement_dt <= config_.status_timeout,
      "feedback interval is zero, reversed, or exceeds status_timeout");
    double delta_distance = static_cast<double>(signed_tick_delta(
        feedback.drive_ticks, previous_ticks_)) * config_.meters_per_tick;
    const bool jump = std::abs(delta_distance) >
      config_.max_tick_speed * measurement_dt + 2.0 * config_.meters_per_tick;
    require(!jump || !config_.encoder_jump_stop,
      "encoder discontinuity exceeds plausible speed; reset or wrong calibration");
    if (jump) {
      // encoder_jump_stop off: drop the implausible step from odometry and
      // count it; the next packet measures from the new tick baseline.
      delta_distance = 0.0;
      dropped_jump = true;
    }
    next_rear += delta_distance / config_.wheel_radius;
    next_front += (previous_speed_ / 2.0 + feedback.wheel_speed / 2.0) *
      measurement_dt / config_.wheel_radius;
    require(std::isfinite(next_rear) && std::isfinite(next_front),
      "wheel position integration overflow");
  }
  // Commit only after every check. An invalid packet must not poison the next
  // accepted packet's tick baseline or accumulated position.
  initialized_ = true;
  if (dropped_jump) {++encoder_jumps_;}
  previous_ticks_ = feedback.drive_ticks;
  previous_speed_ = feedback.wheel_speed;
  rear_position_ = next_rear;
  front_position_ = next_front;
  last_curvature_ = curvature;
  over_limit_s_ = next_over_limit_s;
  return {left_angle, right_angle, next_rear, wheel_velocity, next_front, wheel_velocity};
}

void FeedbackTracker::reset()
{
  initialized_ = false;
  last_curvature_ = 0.0;
  over_limit_s_ = 0.0;
  previous_ticks_ = 0;
  previous_speed_ = 0.0;
  rear_position_ = 0.0;
  front_position_ = 0.0;
}

}  // namespace mitt_hardware
