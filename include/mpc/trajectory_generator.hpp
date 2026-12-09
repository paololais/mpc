#ifndef MPC__TRAJECTORY_GENERATOR_HPP_
#define MPC__TRAJECTORY_GENERATOR_HPP_

#include "mpc/unicycle_model.hpp"

namespace mpc
{

class TrajectoryGenerator{
public:
    TrajectoryGenerator(double a, double b, double omega);

    void generate(double time, State& reference_state, Control& reference_control) const;

private:
    double a_;
    double b_;
    double omega_;
};

}  // namespace mpc

#endif  // MPC__TRAJECTORY_GENERATOR_HPP_
