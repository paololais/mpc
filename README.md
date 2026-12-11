# ROS 2 Unicycle MPC/PID

A ROS 2 simulation that tracks a figure-eight path using MPC or PID. It models
a differential-drive robot with ideal unicycle kinematics: the simulator uses
linear and angular velocity commands.

## Nodes

| Node | Purpose |
| --- | --- |
| `trajectory_node` | Publishes the reference path. |
| `mpc_node` | Tracks the path with model predictive control. |
| `pid_node` | Tracks the path with PID control. |
| `simulator_node` | Simulates the robot and publishes odometry. |
| `results_logger_node` | Saves odometry and tracking errors to CSV. |

Only one controller runs at a time.

## Build

From the ROS 2 workspace root:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/mpc --ignore-src -r -y
colcon build --packages-select mpc
source install/setup.bash
```

## Run

```bash
ros2 launch mpc simulation.launch.py controller:=mpc
ros2 launch mpc simulation.launch.py controller:=pid
```

RViz and CSV recording are enabled by default. The runs are written separately
to `results/mpc_run.csv` and `results/pid_run.csv`. Disable either with:

```bash
ros2 launch mpc simulation.launch.py controller:=mpc rviz:=false record:=false
```

Set the initial pose with `initial_x`, `initial_y`, and `initial_theta`
(radians), for example `initial_theta:=0.785`.

## Configuration and comparison

Edit [`config/mpc_params.yaml`](config/mpc_params.yaml). The `common` section
sets the sample interval and velocity/acceleration limits used by both
controllers. The `mpc` and `pid` sections contain controller-specific tuning.
If the file is missing or invalid, launch warns and uses built-in defaults.

The optional comparison effects are off by default:

- `trajectory.speed_variation_enabled` slows the reference to `speed_scale`
  between `speed_change_start` and `speed_change_end`, then restores its speed.
- `plant_disturbance.enabled` adds `angular_velocity` to the simulator's yaw
  rate between `start_time` and `end_time`.

Run both controllers with the same settings for a fair comparison:

```bash
ros2 launch mpc simulation.launch.py \
  controller:=mpc speed_variation_enabled:=true disturbance_enabled:=true

ros2 launch mpc simulation.launch.py \
  controller:=pid speed_variation_enabled:=true disturbance_enabled:=true
```

## Saved comparison

These plots are from the saved MPC/PID CSV runs:

![MPC and PID trajectories](results/plots/trajectory_comparison.png)

![Position and heading error comparison](results/plots/error_comparison.png)

![Linear and angular velocity comparison](results/plots/velocity_comparison.png)

| Active-run position error | MPC | PID |
| --- | ---: | ---: |
| RMS | 0.036 m | 0.060 m |
| Maximum | 0.091 m | 0.161 m |

These metrics use finite-error rows from the first valid sample through the
last sample with nonzero measured velocity, excluding the stopped tail. The
CSV files do not record launch overrides, so the exact experiment settings
cannot be confirmed. Treat this as a saved-run snapshot, not a definitive
benchmark. Heading metrics are omitted because nearest-point matching can
select the other figure-eight branch.

The shared limits apply to controller commands. A plant disturbance can make
the simulated yaw rate exceed the angular command limit. The logger compares
against the nearest path point, which may select the wrong branch at the
figure-eight crossing; interpret crossing errors with care.

Run tests with:

```bash
colcon test --packages-select mpc
colcon test-result --verbose
```
