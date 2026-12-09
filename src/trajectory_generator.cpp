#include "mpc/trajectory_generator.hpp"

#include <cmath>
#include <stdexcept>

namespace mpc {

TrajectoryGenerator::TrajectoryGenerator(double a, double b, double omega) : a_(a), b_(b), omega_(omega) {
    if (a_ <= 0.0 || b_ <= 0.0 || omega_ <= 0.0) throw std::invalid_argument("Trajectory parameters must be positive.");
}

void TrajectoryGenerator::generate(double time, State & reference_state, Control & reference_control) const {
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

    if (speed_squared > 1e-10) 
        reference_control.omega = (dx * ddy - dy * ddx) / speed_squared;
    else 
        reference_control.omega = 0.0;
}

}  // namespace mpc
