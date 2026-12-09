
#include "mpc/mpc_solver.hpp"
#include "mpc/trajectory_generator.hpp"

#include <cmath>
#include <iostream>
#include <vector>

int main()
{
    // MPC configuration
    mpc::MPCConfig config;
    config.horizon = 20;
    config.dt = 0.05;

    mpc::MPCSolver solver(config);

    // Generate a reference trajectory
    mpc::TrajectoryGenerator trajectory(2.0, 1.0, 0.5);

    std::vector<mpc::State> reference_states(config.horizon + 1);
    std::vector<mpc::Control> reference_controls(config.horizon);

    const double t0 = 0.0;

    for (int k = 0; k <= config.horizon; ++k)
    {
        trajectory.generate(
            t0 + k * config.dt,
            reference_states[k],
            k < config.horizon
                ? reference_controls[k]
                : reference_controls.back());
    }

    // Initial robot state: slightly displaced from reference
    mpc::State current_state = reference_states[0];
    current_state.x += 0.2;
    current_state.y -= 0.1;

    mpc::Control previous_control{};
    mpc::Control optimal_control{};

    // Solve MPC
    const bool success = solver.solve(
        current_state,
        previous_control,
        reference_states,
        reference_controls,
        optimal_control);

    if (!success)
    {
        std::cerr << "MPC solver failed!\n";
        return 1;
    }

    std::cout << "MPC solver succeeded!\n";
    std::cout << "Optimal linear velocity: "
              << optimal_control.v << " m/s\n";

    std::cout << "Optimal angular velocity: "
              << optimal_control.omega << " rad/s\n";

    // Check input limits
    if (std::abs(optimal_control.v) > config.max_v + 1e-4 ||
        std::abs(optimal_control.omega) > config.max_omega + 1e-4)
    {
        std::cerr << "Control limits violated!\n";
        return 1;
    }

    std::cout << "Control limits satisfied.\n";

    return 0;
}
