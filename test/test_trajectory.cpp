
#include "mpc/trajectory_generator.hpp"

#include <cmath>
#include <iostream>

int main() {
    // Figure-eight parameters
    mpc::TrajectoryGenerator trajectory(2.0, 1.0, 0.5);

    mpc::State state;
    mpc::Control control;

    std::cout << "time,x,y,theta,v,omega\n";

    const double dt = 0.05;

    for (double t = 0.0; t < 12.6; t += dt){
        trajectory.generate(t, state, control);

        if (!std::isfinite(state.x) || !std::isfinite(state.y) || !std::isfinite(state.theta) || !std::isfinite(control.v) || !std::isfinite(control.omega)) {
            std::cerr << "Invalid trajectory value at t=" << t << std::endl;
            return 1;
        }

        std::cout << t << "," << state.x << "," << state.y << "," << state.theta << "," << control.v << "," << control.omega << "\n";
    }

    std::cout << "Trajectory generation successful!\n";

    return 0;
}
