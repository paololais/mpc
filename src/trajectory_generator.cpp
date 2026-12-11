#include "mpc/trajectory_generator.hpp"

#include <cmath>
#include <stdexcept>

namespace mpc
{

TrajectoryGenerator::TrajectoryGenerator(double a, double b, double omega)
: a_(a), b_(b), omega_(omega)
{
  if (a_ <= 0.0 || b_ <= 0.0 || omega_ <= 0.0) {
    throw std::invalid_argument("Trajectory parameters must be positive.");
  }
}

void TrajectoryGenerator::generate(
  double time, State & reference_state,
  Control & reference_control) const
{
  const double wt = omega_ * time;

  // Position derivatives
  const double dx = a_ * omega_ * std::cos(wt);

  const double dy = 2.0 * b_ * omega_ * std::cos(2.0 * wt);

  // Second derivatives
  const double ddx = -a_ * omega_ * omega_ * std::sin(wt);

  const double ddy = -4.0 * b_ * omega_ * omega_ * std::sin(2.0 * wt);

  // Reference position
  reference_state.x = a_ * std::sin(wt);
  reference_state.y = b_ * std::sin(2.0 * wt);

  // Reference orientation
  reference_state.theta = std::atan2(dy, dx);

  const double speed_squared = dx * dx + dy * dy;

  // Reference linear and angular velocity
  reference_control.v = std::sqrt(speed_squared);

  if (speed_squared > 1e-10) {
    reference_control.omega = (dx * ddy - dy * ddx) / speed_squared;
  } else {
    reference_control.omega = 0.0;
  }
}

TrajectorySpeedProfile::TrajectorySpeedProfile(
  bool enabled, double change_start, double change_end, double speed_scale)
: enabled_(enabled),
  change_start_(change_start),
  change_end_(change_end),
  speed_scale_(speed_scale)
{
  if (!std::isfinite(change_start_) || !std::isfinite(change_end_) ||
    !std::isfinite(speed_scale_) || change_start_ < 0.0 ||
    change_end_ <= change_start_ || speed_scale_ < 0.1 || speed_scale_ > 10.0)
  {
    throw std::invalid_argument("Invalid trajectory speed profile.");
  }
}

double TrajectorySpeedProfile::phaseTime(double elapsed_time) const
{
  if (!std::isfinite(elapsed_time) || elapsed_time < 0.0) {
    throw std::invalid_argument("Elapsed time must be finite and nonnegative.");
  }
  if (!enabled_ || elapsed_time <= change_start_) {
    return elapsed_time;
  }
  if (elapsed_time < change_end_) {
    return change_start_ + (elapsed_time - change_start_) * speed_scale_;
  }
  return change_start_ + (change_end_ - change_start_) * speed_scale_ +
         elapsed_time - change_end_;
}

double TrajectorySpeedProfile::speedScale(double elapsed_time) const
{
  if (!std::isfinite(elapsed_time) || elapsed_time < 0.0) {
    throw std::invalid_argument("Elapsed time must be finite and nonnegative.");
  }
  return enabled_ && elapsed_time >= change_start_ && elapsed_time < change_end_ ?
         speed_scale_ : 1.0;
}

}  // namespace mpc
