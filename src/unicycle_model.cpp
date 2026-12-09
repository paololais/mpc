#include "mpc/unicycle_model.hpp"

#include <cmath>
#include <stdexcept>

namespace mpc{
UnicycleModel::UnicycleModel(double dt) : dt_(dt){
    if (dt_ <= 0.0) throw std::invalid_argument("Timestep must be positive.");
}

Eigen::Vector3d UnicycleModel::dynamics(const State & state, const Control & control) const {
    Eigen::Vector3d dx;

    dx(0) = control.v * std::cos(state.theta);
    dx(1) = control.v * std::sin(state.theta);
    dx(2) = control.omega;

    return dx;
}

State UnicycleModel::step(const State & state, const Control & control) const {
    State next_state;

    next_state.x = state.x + dt_ * control.v * std::cos(state.theta);

    next_state.y = state.y + dt_ * control.v * std::sin(state.theta);

    next_state.theta = state.theta + dt_ * control.omega;

    return next_state;
}

void UnicycleModel::linearize(const State & reference_state, const Control & reference_control, Eigen::Matrix3d & A, Eigen::Matrix<double, 3, 2> & B) const{
    const double theta = reference_state.theta;
    const double v = reference_control.v;

    A.setIdentity();

    A(0, 2) = -dt_ * v * std::sin(theta);
    A(1, 2) =  dt_ * v * std::cos(theta);

    B.setZero();

    B(0, 0) = dt_ * std::cos(theta);
    B(1, 0) = dt_ * std::sin(theta);
    B(2, 1) = dt_;
}

double UnicycleModel::getDt() const{
    return dt_;
}

}