# ROS 2 MPC vs PID: Unicycle Path Tracking

[![ROS 2 Humble CI](https://github.com/paololais/mpc/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/paololais/mpc/actions/workflows/ci.yml)

A ROS 2 simulation project implementing and comparing Linear Time-Varying Model Predictive Control (LTV-MPC) and PID control for mobile robot trajectory tracking.

The project uses a differential-drive robot model with ideal unicycle kinematics to track a figure-eight reference trajectory. The MPC controller uses OSQP-based quadratic programming to optimize control inputs over a finite prediction horizon while respecting velocity and acceleration constraints. A PID controller provides a baseline for evaluating tracking accuracy and control performance under identical operating conditions.

The simulation is implemented in C++17 for ROS 2 Humble, with RViz2 visualization, configurable controller parameters, and CSV-based data logging for quantitative analysis.

The goal is to investigate the trade-offs between predictive constrained control and conventional feedback control in a reproducible simulation environment.

## Overview

- Receding-horizon MPC with a linearized unicycle model and an OSQP quadratic program.
- A PID baseline that tracks the same reference under the same velocity and acceleration limits.
- ROS 2 nodes, topics, launch configuration, CSV logging, and RViz2 visualization.
- Repeatable tests with optional reference-speed changes and simulated yaw disturbances.


## Example results

These plots and metrics summarize the saved MPC/PID CSV runs:

![MPC and PID trajectory comparison](results/plots/trajectory_comparison.png)

![Tracking error comparison](results/plots/error_comparison.png)

![Control velocity comparison](results/plots/velocity_comparison.png)

| Active-run position error | MPC | PID |
| --- | ---: | ---: |
| RMS | 0.036 m | 0.060 m |
| Maximum | 0.091 m | 0.161 m |

The values use finite-error samples from the first valid measurement until the last sample with nonzero measured velocity; the stopped tail is excluded. The CSV files do not record launch overrides, so the exact experiment settings cannot be confirmed. Treat these as illustrative saved-run results, not a controlled benchmark. Heading metrics are omitted because nearest-point matching can select the wrong figure-eight branch.

## Build

Requires ROS 2 Humble, `colcon`, Eigen3, OSQP, and OsqpEigen. Install ROS and system dependencies from the workspace root:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/mpc --ignore-src -r -y
colcon build --packages-select mpc
source install/setup.bash
```

The CI workflow documents the OSQP and OsqpEigen versions used for builds: 
[`.github/workflows/ci.yml`](.github/workflows/ci.yml).

## Run

```bash
ros2 launch mpc simulation.launch.py controller:=mpc
ros2 launch mpc simulation.launch.py controller:=pid
```

RViz2 and CSV recording are enabled by default. Results are saved separately to `results/mpc_run.csv` and `results/pid_run.csv`. Set the initial pose with `initial_x`, `initial_y`, and `initial_theta` (radians); disable RViz or recording with `rviz:=false` or `record:=false`.

## Configuration and experiments

Edit [`config/mpc_params.yaml`](config/mpc_params.yaml :

- `common`: shared timestep, velocity limits, and acceleration limits.
- `mpc`: horizon and state/control weights.
- `pid`: linear and angular PID gains and integral limit.
- `trajectory`: optional speed-change window and speed scale.
- `plant_disturbance`: optional additive yaw-rate pulse.

The two experiment effects are disabled by default. Enable them for both controller runs to compare under the same conditions:

```bash
ros2 launch mpc simulation.launch.py \
  controller:=mpc speed_variation_enabled:=true disturbance_enabled:=true

ros2 launch mpc simulation.launch.py \
  controller:=pid speed_variation_enabled:=true disturbance_enabled:=true
```

The speed profile slows the reference during its configured interval and then restores its speed. The disturbance adds yaw rate at the simulator, so actual yaw rate can temporarily exceed the controllers' command limit.

## Tests and limitations

```bash
colcon test --packages-select mpc
colcon test-result --verbose
```

The simulator is kinematic: it omits wheel dynamics, sensor noise, and actuator delay. Tracking errors use the globally nearest path pose, which can be ambiguous at the figure-eight crossing.
