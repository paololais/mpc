#ifndef MPC__UNICYCLE_MODEL_HPP_
#define MPC__UNICYCLE_MODEL_HPP_

#include <Eigen/Dense>

namespace mpc{

// Robot pose
// (x,y): robot position in the world frame.
// (theta): robot heading.
struct State{
    double x{0.0};
    double y{0.0};
    double theta{0.0};
};

// (v, omega): linear and angular velocity commands
struct Control{
    double v{0.0};
    double omega{0.0};
};

class UnicycleModel {
public:
    explicit UnicycleModel(double dt);

    // Integrate the robot state using forward Euler.
    State step(const State & state, const Control & control) const;

    // Continuous time nonlinear dynamics.
    Eigen::Vector3d dynamics(const State& state, const Control& control) const;

    // Linearize the discrete-time model around a reference.
    void linearize(
        const State& reference_state,
        const Control& reference_control,
        Eigen::Matrix3d& A,
        Eigen::Matrix<double, 3, 2>& B) const;

    double getDt() const;

private:
    double dt_;
};

}  // namespace mpc

#endif // MPC__UNICYCLE_MODEL_HPP_