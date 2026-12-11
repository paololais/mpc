#ifndef MPC__TRAJECTORY_GENERATOR_HPP_
#define MPC__TRAJECTORY_GENERATOR_HPP_

#include "mpc/unicycle_model.hpp"

namespace mpc
{

class TrajectoryGenerator
{
public:
  TrajectoryGenerator(double a, double b, double omega);

  void generate(double time, State & reference_state, Control & reference_control) const;

private:
  double a_;
  double b_;
  double omega_;
};

class TrajectorySpeedProfile
{
public:
  TrajectorySpeedProfile(
    bool enabled, double change_start, double change_end, double speed_scale);

  double phaseTime(double elapsed_time) const;
  double speedScale(double elapsed_time) const;

private:
  bool enabled_;
  double change_start_;
  double change_end_;
  double speed_scale_;
};

}  // namespace mpc

#endif  // MPC__TRAJECTORY_GENERATOR_HPP_
