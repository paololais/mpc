
#include "mpc/pid_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mpc{

namespace{

double wrapAngle(double angle){
    return std::atan2(std::sin(angle), std::cos(angle));
}

double clamp(double value, double limit){
    return std::clamp(value, -limit, limit);
}
}

PIDController::PIDController(const PIDConfig& config) : config_(config){
    if (config.max_v <= 0.0 || config.max_omega <= 0.0 || config.max_integral < 0.0)
        throw std::invalid_argument("Invalid PID configuration");
}

Control PIDController::compute(const State& current, const State& reference, double dt){
    if (dt <= 0.0) 
        throw std::invalid_argument("PID dt must be positive");

    const double dx = reference.x - current.x;
    const double dy = reference.y - current.y;

    const double distance_error = std::hypot(dx, dy);

    const double desired_heading = std::atan2(dy, dx);
    const double heading_error = wrapAngle(desired_heading - current.theta);

    double derivative_linear = 0.0;
    double derivative_angular = 0.0;

    if (!first_iteration_){
        derivative_linear = (distance_error - previous_linear_error_) / dt;

        derivative_angular = wrapAngle(heading_error - previous_angular_error_) / dt;
    }

    integral_linear_ += distance_error * dt;
    integral_angular_ += heading_error * dt;

    integral_linear_ = clamp(integral_linear_, config_.max_integral);

    integral_angular_ = clamp(integral_angular_, config_.max_integral);

    double v = config_.kp_linear * distance_error + config_.ki_linear * integral_linear_ + config_.kd_linear * derivative_linear;

    double omega = config_.kp_angular * heading_error + config_.ki_angular * integral_angular_ + config_.kd_angular * derivative_angular;

    // Reduce forward motion when the robot is facing away
    // from the desired direction.
    v *= std::max(0.0, std::cos(heading_error));

    v = std::clamp(v, 0.0, config_.max_v);
    omega = clamp(omega, config_.max_omega);

    previous_linear_error_ = distance_error;
    previous_angular_error_ = heading_error;
    first_iteration_ = false;

    return Control{v, omega};
}

void PIDController::reset(){
    integral_linear_ = 0.0;
    integral_angular_ = 0.0;

    previous_linear_error_ = 0.0;
    previous_angular_error_ = 0.0;

    first_iteration_ = true;
}

}  // namespace mpc