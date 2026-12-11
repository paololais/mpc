#include "mpc/pid_controller.hpp"

#include <cmath>
#include <iostream>

int main()
{
  mpc::PIDConfig config;
  config.dt = 0.05;
  config.max_accel_v = 1.5;
  config.max_accel_omega = 4.0;
  mpc::PIDController controller(config);

  const mpc::State current{0.0, 0.0, 0.0};
  const mpc::State reference{0.0, 0.0, 0.0};
  const mpc::Control requested{1.0, 1.0};
  const auto command = controller.compute(current, reference, requested, config.dt);

  if (std::abs(command.v - 0.075) > 1e-9 ||
    std::abs(command.omega - 0.2) > 1e-9)
  {
    std::cerr << "PID command did not respect shared acceleration constraints\n";
    return 1;
  }

  auto previous = command;
  for (int i = 0; i < 50; ++i) {
    const auto next = controller.compute(current, current, requested, config.dt);
    if (next.v < config.min_v || next.v > config.max_v ||
      std::abs(next.omega) > config.max_omega ||
      std::abs(next.v - previous.v) > config.max_accel_v * config.dt + 1e-9 ||
      std::abs(next.omega - previous.omega) >
      config.max_accel_omega * config.dt + 1e-9)
    {
      std::cerr << "PID command violated shared velocity or acceleration constraints\n";
      return 1;
    }
    previous = next;
  }

  std::cout << "PID velocity and acceleration constraints passed\n";
  return 0;
}
