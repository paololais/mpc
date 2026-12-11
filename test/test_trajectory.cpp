#include "mpc/trajectory_generator.hpp"

#include <cmath>
#include <iostream>

int main()
{
  const mpc::TrajectorySpeedProfile speed_profile(true, 5.0, 8.0, 0.6);
  if (std::abs(speed_profile.phaseTime(5.0) - 5.0) > 1e-9 ||
    std::abs(speed_profile.phaseTime(6.0) - 5.6) > 1e-9 ||
    std::abs(speed_profile.phaseTime(9.0) - 7.8) > 1e-9 ||
    std::abs(speed_profile.speedScale(6.0) - 0.6) > 1e-9 ||
    std::abs(speed_profile.speedScale(8.0) - 1.0) > 1e-9)
  {
    std::cerr << "Trajectory speed profile test failed\n";
    return 1;
  }

  const mpc::TrajectorySpeedProfile disabled_profile(false, 5.0, 8.0, 0.6);
  if (std::abs(disabled_profile.phaseTime(6.0) - 6.0) > 1e-9 ||
    std::abs(disabled_profile.speedScale(6.0) - 1.0) > 1e-9)
  {
    std::cerr << "Disabled trajectory speed profile test failed\n";
    return 1;
  }

  // Figure-eight parameters
  mpc::TrajectoryGenerator trajectory(2.0, 1.0, 0.5);

  mpc::State state;
  mpc::Control control;

  std::cout << "time,x,y,theta,v,omega\n";

  const double dt = 0.05;

  for (double t = 0.0; t < 12.6; t += dt) {
    trajectory.generate(t, state, control);

    if (!std::isfinite(state.x) || !std::isfinite(state.y) || !std::isfinite(state.theta) ||
      !std::isfinite(control.v) || !std::isfinite(control.omega))
    {
      std::cerr << "Invalid trajectory value at t=" << t << std::endl;
      return 1;
    }

    std::cout << t << "," << state.x << "," << state.y << "," << state.theta << "," << control.v <<
      "," << control.omega << "\n";
  }

  std::cout << "Trajectory generation successful!\n";

  return 0;
}
