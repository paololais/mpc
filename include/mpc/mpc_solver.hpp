#ifndef MPC_SOLVER_HPP
#define MPC_SOLVER_HPP

#include <Eigen/Dense>
#include <vector>

#include "mpc/unicycle_model.hpp"

namespace mpc
{

struct MPCConfig
{
  int horizon = 20;
  double dt = 0.05;

  // State tracking weights
  double q_x = 10.0;
  double q_y = 10.0;
  double q_theta = 3.0;

  // Control effort weights
  double r_v = 0.5;
  double r_omega = 0.2;

  // Control smoothness weights
  double s_v = 0.1;
  double s_omega = 0.1;

  double terminal_weight = 2.0;

  // Input constraints
  double min_v = -0.5;
  double max_v = 0.5;
  double max_omega = 1.5;

  // Acceleration constraints
  double max_accel_v = 0.5;
  double max_accel_omega = 2.0;
};

class MPCSolver
{
public:
  explicit MPCSolver(const MPCConfig & config);

  bool solve(
    const State & current_state, const Control & previous_control,
    const std::vector<State> & reference_states,
    const std::vector<Control> & reference_controls, Control & optimal_control);

private:
  MPCConfig config_;
  UnicycleModel model_;
};

}  // namespace mpc

#endif
