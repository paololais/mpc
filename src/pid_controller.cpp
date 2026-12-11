
#include "mpc/pid_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mpc
{

  namespace
  {
    double wrapAngle(double angle)
    {
      return std::atan2(std::sin(angle), std::cos(angle));
    }
  }

  PIDController::PIDController(const PIDConfig & config)
      : config_(config)
  {
    if (!std::isfinite(config_.dt) || config_.dt <= 0.0 ||
      !std::isfinite(config_.kp_linear) || !std::isfinite(config_.ki_linear) ||
      !std::isfinite(config_.kd_linear) || !std::isfinite(config_.kp_angular) ||
      !std::isfinite(config_.ki_angular) || !std::isfinite(config_.kd_angular) ||
      !std::isfinite(config_.min_v) || !std::isfinite(config_.max_v) ||
      !std::isfinite(config_.max_omega) || !std::isfinite(config_.max_accel_v) ||
      !std::isfinite(config_.max_accel_omega) || !std::isfinite(config_.max_integral) ||
      config_.max_v <= 0.0 || config_.min_v > config_.max_v ||
      config_.min_v > config_.max_accel_v * config_.dt ||
      config_.max_omega <= 0.0 || config_.max_accel_v <= 0.0 ||
      config_.max_accel_omega <= 0.0 || config_.max_integral < 0.0)
    {
      throw std::invalid_argument("Invalid PID configuration");
    }
  }

  Control PIDController::compute(
      const State &current,
      const State &reference,
      const Control &reference_control,
      double dt)
  {
    if (!std::isfinite(dt) || dt <= 0.0)
    {
      throw std::invalid_argument("dt must be positive");
    }

    const double dx = reference.x - current.x;
    const double dy = reference.y - current.y;

    const double longitudinal_error =
        std::cos(current.theta) * dx +
        std::sin(current.theta) * dy;

    const double lateral_error =
        -std::sin(current.theta) * dx +
        std::cos(current.theta) * dy;

    const double heading_error =
        wrapAngle(reference.theta - current.theta);

    double d_longitudinal = 0.0;
    double d_heading = 0.0;

    if (!first_iteration_)
    {
      d_longitudinal =
          (longitudinal_error - previous_linear_error_) / dt;

      d_heading =
          (heading_error - previous_angular_error_) / dt;
    }

    integral_linear_ += longitudinal_error * dt;
    integral_angular_ += heading_error * dt;

    integral_linear_ = std::clamp(
        integral_linear_, -config_.max_integral, config_.max_integral);

    integral_angular_ = std::clamp(
        integral_angular_, -config_.max_integral, config_.max_integral);

    Control output;

    output.v =
        reference_control.v +
        config_.kp_linear * longitudinal_error +
        config_.ki_linear * integral_linear_ +
        config_.kd_linear * d_longitudinal;

    output.omega =
        reference_control.omega +
        config_.kp_angular * heading_error +
        config_.ki_angular * integral_angular_ +
        config_.kd_angular * d_heading +
        config_.kp_angular * lateral_error;

    const double min_v = std::max(
      config_.min_v, previous_v_ - config_.max_accel_v * dt);
    const double max_v = std::min(
      config_.max_v, previous_v_ + config_.max_accel_v * dt);
    const double min_omega = std::max(
      -config_.max_omega, previous_omega_ - config_.max_accel_omega * dt);
    const double max_omega = std::min(
      config_.max_omega, previous_omega_ + config_.max_accel_omega * dt);

    output.v = std::clamp(output.v, min_v, max_v);

    output.omega = std::clamp(output.omega, min_omega, max_omega);

    previous_linear_error_ = longitudinal_error;
    previous_angular_error_ = heading_error;
    previous_v_ = output.v;
    previous_omega_ = output.omega;

    first_iteration_ = false;

    return output;
  }

  void PIDController::reset()
  {
    integral_linear_ = 0.0;
    integral_angular_ = 0.0;

    previous_linear_error_ = 0.0;
    previous_angular_error_ = 0.0;
    previous_v_ = 0.0;
    previous_omega_ = 0.0;

    first_iteration_ = true;
  }

} // namespace mpc
