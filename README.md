# ROS 2 Unicycle MPC

An educational ROS 2 simulation of trajectory tracking for a differential-drive
robot modeled as a unicycle. The main controller is a linear time-varying model
predictive controller (LTV-MPC), implemented in C++17 with Eigen and OSQP via
OsqpEigen. The project also contains a PID controller class; a ROS 2 PID node
and a controlled MPC-versus-PID benchmark are not yet integrated.

The current milestone is **MPC closed-loop simulation and validation**. The
repository includes a figure-eight reference, a simple simulator, CSV logging,
and plots from a recorded MPC run. It is simulation only; no physical robot
interface is provided.

## Objectives

- Generate a smooth, time-sampled figure-eight reference for a unicycle.
- Track the reference using a constrained receding-horizon controller.
- Visualize the reference and simulated odometry in RViz2.
- Record trajectory and tracking data for repeatable analysis.
- Complete a fair PID baseline and compare it with MPC in a future step.

## Current results

The checked-in [`results/run.csv`](results/run.csv) contains one MPC simulation
run. The logger computes position error to the globally nearest reference
pose, and heading error at that pose. Recomputing metrics from the valid error
rows gives:

| Metric | Recorded MPC run |
| --- | ---: |
| Position-error RMS | 0.0207 m |
| Maximum position error | 0.1398 m |
| Heading-error RMS | 0.0966 rad |
| Maximum absolute heading error | 2.2364 rad |

These are descriptive values from the saved file, **not a benchmark result**.
The CSV spans 42.30 s and includes stationary rows after the robot stops, so
the RMS values include that tail and should not be used to claim controller
performance. The global-nearest-pose heading metric can also select the wrong
branch near a self-intersection. Re-run the experiment with a defined active
tracking interval and a progress-aware error calculation before using these
numbers for tuning or comparison.

There is no PID run CSV yet, so actual MPC-versus-PID results are **pending**.
Likewise, a RViz2 recording/GIF is not currently checked in. The existing plots
are shown below as a visual snapshot, not as a substitute for that recording.

### Recorded trajectory

![Recorded reference and robot trajectory](results/plots/trajectory.png)

![Recorded tracking errors and velocities](results/plots/tracking_metrics.png)

## Architecture

```mermaid
flowchart LR
    trajectory_node["trajectory_node<br/>figure-eight reference"] -->|"/reference_path · nav_msgs/Path"| mpc_node["mpc_node<br/>LTV-MPC"]
    simulator_node["simulator_node<br/>unicycle simulation"] -->|"/odom · nav_msgs/Odometry"| mpc_node
    mpc_node -->|"/cmd_vel · geometry_msgs/Twist"| simulator_node
    trajectory_node -->|"/reference_path"| rviz["RViz2"]
    simulator_node -->|"/odom"| rviz
    trajectory_node -->|"/reference_path"| logger["results_logger_node"]
    simulator_node -->|"/odom"| logger
    logger --> csv["run.csv"]
```

| Node | Role |
| --- | --- |
| `trajectory_node` | Publishes the figure-eight path as a transient-local `nav_msgs/Path`. |
| `mpc_node` | Subscribes to odometry and the path, solves the MPC QP every 50 ms, and publishes velocity commands. |
| `simulator_node` | Integrates a unicycle model every 50 ms and publishes odometry. Stops applying a command if none arrives for 0.5 s. |
| `results_logger_node` | Matches odometry to the nearest reference pose and writes state, velocity, and tracking-error columns to CSV. |
| `rviz2` | Displays the reference path and odometry using `rviz/mpc_view.rviz`. |

The controller advances along the path using its closest pose and a forward
search window. The ROS graph does not currently have a separate PID node, a
`/robot_path` publisher, or a marker publisher.

## Model and controller

### Unicycle model

The robot state and velocity input are

$$
\mathbf{x} =
\begin{bmatrix}x & y & \theta\end{bmatrix}^{T},
\qquad
\mathbf{u} =
\begin{bmatrix}v & \omega\end{bmatrix}^{T},
$$

where $(x,y)$ is world position, $\theta$ is heading, $v$ is linear velocity,
and $\omega$ is angular velocity. The continuous-time kinematics are

$$
\dot{x}=v\cos\theta,\qquad
\dot{y}=v\sin\theta,\qquad
\dot{\theta}=\omega.
$$

The implementation uses forward Euler discretization with sample time
$\Delta t$:

$$
\mathbf{x}_{k+1}=f(\mathbf{x}_k,\mathbf{u}_k)=
\begin{bmatrix}
x_k+\Delta t\,v_k\cos\theta_k\\
y_k+\Delta t\,v_k\sin\theta_k\\
\theta_k+\Delta t\,\omega_k
\end{bmatrix}.
$$

### LTV linearization

At each reference pair $(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)$, define
deviations $\delta\mathbf{x}_k=\mathbf{x}_k-\bar{\mathbf{x}}_k$ and
$\delta\mathbf{u}_k=\mathbf{u}_k-\bar{\mathbf{u}}_k$. A first-order expansion
of the discrete model gives

$$
\delta\mathbf{x}_{k+1}
=A_k\delta\mathbf{x}_k+B_k\delta\mathbf{u}_k+\mathbf{d}_k,
\qquad
\mathbf{d}_k=f(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)
-\bar{\mathbf{x}}_{k+1},
$$

with

$$
A_k=
\begin{bmatrix}
1&0&-\Delta t\,\bar v_k\sin\bar\theta_k\\
0&1& \Delta t\,\bar v_k\cos\bar\theta_k\\
0&0&1
\end{bmatrix},
\qquad
B_k=
\begin{bmatrix}
\Delta t\cos\bar\theta_k&0\\
\Delta t\sin\bar\theta_k&0\\
0&\Delta t
\end{bmatrix}.
$$

The residual $\mathbf{d}_k$ accounts for mismatch between the discretized
reference prediction and the next sampled path pose.

### Quadratic program

For horizon $N$, the solver's decision vector is

$$
\mathbf{z}=
\begin{bmatrix}
\delta\mathbf{x}_1^T & \cdots & \delta\mathbf{x}_N^T &
\delta\mathbf{u}_0^T & \cdots & \delta\mathbf{u}_{N-1}^T
\end{bmatrix}^{T}.
$$

The objective penalizes state deviation, control deviation, and changes in
actual control:

$$
J =
\sum_{k=0}^{N-1}
\left(
\delta\mathbf{x}_{k+1}^{T}Q\delta\mathbf{x}_{k+1}
+\delta\mathbf{u}_{k}^{T}R\delta\mathbf{u}_{k}
+\Delta\mathbf{u}_{k}^{T}S\Delta\mathbf{u}_{k}
\right),
$$

where $Q=\operatorname{diag}(q_x,q_y,q_\theta)$,
$R=\operatorname{diag}(r_v,r_\omega)$,
$S=\operatorname{diag}(s_v,s_\omega)$, and
$\Delta\mathbf{u}_k=\mathbf{u}_k-\mathbf{u}_{k-1}$. The final state-tracking
term is multiplied by `terminal_weight`. The change penalty at the first step
uses the previously applied control.

The constraints are the linearized dynamics plus velocity and per-step
acceleration limits:

$$
-\mathbf{u}_{\max}\le
\bar{\mathbf{u}}_k+\delta\mathbf{u}_k
\le\mathbf{u}_{\max},
$$

$$
-\mathbf{a}_{\max}\Delta t\le
\mathbf{u}_k-\mathbf{u}_{k-1}
\le\mathbf{a}_{\max}\Delta t.
$$

This yields the OSQP form

$$
\min_{\mathbf{z}}\ \tfrac12\mathbf{z}^{T}P\mathbf{z}
+\mathbf{q}^{T}\mathbf{z}
\quad\text{subject to}\quad
\mathbf{l}\le A_{\text{QP}}\mathbf{z}\le\mathbf{u}.
$$

The Hessian is assembled from nonnegative weights with a small diagonal
regularization. The controller applies only the first optimized input and
solves again on the next control tick.

## Reference and ROS topics

The generator samples a figure-eight over 12.6 s:

$$
x(t)=2\sin(0.5t),\qquad y(t)=\sin(t).
$$

It derives reference heading from the path tangent and supplies feedforward
linear and angular velocity from the path derivatives. The path is sampled at
0.05 s intervals. The MPC then constructs its horizon from consecutive path
poses, while path progress is chosen geometrically from odometry.

| Topic | Type | Publisher → subscriber |
| --- | --- | --- |
| `/reference_path` | `nav_msgs/msg/Path` | `trajectory_node` → `mpc_node`, logger, RViz2 |
| `/odom` | `nav_msgs/msg/Odometry` | `simulator_node` → `mpc_node`, logger, RViz2 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `mpc_node` → `simulator_node` |

## Requirements and installation

You need a ROS 2 installation with `rclcpp`, `geometry_msgs`, `nav_msgs`,
`visualization_msgs`, launch support, and RViz2; `colcon`; Eigen3; OSQP;
OsqpEigen; and Python 3 with NumPy and Matplotlib for plotting. Install the
OSQP/OsqpEigen development packages available for your Ubuntu and ROS 2
distribution. For example, on distributions providing these package names:

```bash
sudo apt update
sudo apt install \
  python3-colcon-common-extensions \
  python3-numpy python3-matplotlib \
  libeigen3-dev libosqp-dev libosqp-eigen-dev
```

Also install the ROS 2 packages listed above if they are not already present
in your ROS installation. Package names for ROS and OsqpEigen vary across
distributions.

## Build and run

From the root of a ROS 2 workspace containing this package at `src/mpc`:

```bash
# Replace jazzy with your installed ROS 2 distribution if different.
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-select mpc
source install/setup.bash
```

Run the simulator, trajectory publisher, MPC controller, CSV logger, and RViz2:

```bash
ros2 launch mpc simulation.launch.py
```

Recording and RViz2 are enabled by default. To choose the CSV output path and
disable RViz2:

```bash
ros2 launch mpc simulation.launch.py \
  rviz:=false \
  record:=true \
  output_file:=$HOME/ros2_ws/src/mpc/results/run.csv
```

The launch file's default output path is
`~/ros2_ws/src/mpc/results/run.csv`; override it if your workspace is elsewhere.
The logger creates the output directory if needed. Plot a completed run from the
workspace root:

```bash
python3 src/mpc/scripts/plot_results.py \
  --input src/mpc/results/run.csv \
  --output-dir src/mpc/results/plots
```

## MPC tuning

The launch file loads [`config/mpc_params.yaml`](config/mpc_params.yaml) and
passes its values to the MPC node. The node declares matching ROS parameters.
If the file is missing or malformed, the launch file warns and the node uses
hard-coded defaults.

| Parameter | Runtime value | Meaning |
| --- | ---: | --- |
| `horizon` | 20 steps | Prediction horizon |
| `dt` | 0.05 s | MPC model sample time |
| `q_x`, `q_y` | 10.0, 10.0 | Position-deviation weights |
| `q_theta` | 3.0 | Heading-deviation weight |
| `r_v`, `r_omega` | 0.5, 0.2 | Control-deviation weights |
| `s_v`, `s_omega` | 0.1, 0.1 | Control-change weights |
| `min_linear_velocity`, `max_linear_velocity` | 0.0, 1.0 m/s | Linear velocity limits |
| `max_angular_velocity` | 2.0 rad/s | Symmetric angular velocity limit |
| `max_linear_acceleration`, `max_angular_acceleration` | 1.5 m/s², 4.0 rad/s² | Acceleration limits |
| `terminal_weight` | 2.0 | Hard-coded multiplier on final horizon state penalty |

The YAML `dt` is also applied to the simulator, controller timer, and trajectory
sampling so the model and path use the same interval. Increasing state weights
favors tighter tracking; increasing input or change weights favors smaller or
smoother commands. Tune one group at a time and record each run. Keep in mind
that the current logger's global-nearest-pose metric is unreliable around the
figure-eight crossing.

The simulator and MPC both use `mpc::UnicycleModel` for forward Euler dynamics
and linearization. The simulator starts at `(x, y, theta) = (0, 0, 0)` by
default. The launch file accepts `initial_x`, `initial_y`, and
`initial_theta` launch arguments:

```bash
ros2 launch mpc simulation.launch.py \
  initial_x:=0.0 \
  initial_y:=0.0 \
  initial_theta:=0.785
```

## Benchmark methodology and next steps

A useful MPC-versus-PID comparison is not yet available. The project contains a
PID controller class, but it is not connected to a ROS node or the simulation
launch; the current MPC tracks path samples selected by nearest-path progress.
Before comparing controllers:

1. Validate a complete MPC run and define a progress/time-aligned tracking
   error metric that handles the figure-eight crossing.
2. Tune MPC using the same initial pose, reference, sample interval, velocity
   limits, and run duration intended for the baseline.
3. Integrate PID so it follows the same sampled reference with comparable
   feedforward, saturation, and velocity/acceleration limits.
4. Reset the simulator and controller state, then run each controller from
   identical initial conditions. Save separate CSV files and record the
   software/configuration used for each run.
5. Compare active-trajectory RMS and maximum position error, heading error,
   control effort, and (if useful) command smoothness and solve time. Exclude
   idle logger rows consistently.
6. Add the reproducible experiment commands, plots, and measured results here.
   Record a short RViz2 run as a GIF once the full trajectory is validated.

| Comparison | MPC | PID |
| --- | --- | --- |
| Controller available | ROS 2 node | C++ class only; ROS integration pending |
| Comparable run CSV | Existing `results/run.csv` (not benchmark-ready) | Not available |
| Fair metrics | Pending validated active-interval evaluation | Pending |

## Limitations and future work

- The simulator is an ideal kinematic model with no wheel dynamics, sensor
  noise, actuator delay, or physical robot connection.
- The reference is published as a finite path; progress selection is
  nearest-pose based, not synchronized to a shared trajectory clock.
- The logger searches the whole path for each odometry sample, which can
  confuse branches at a self-intersection and does not exclude stopped time.
- MPC parameters are currently hard-coded in the node; the YAML file is not
  wired into parameter loading.
- PID is not integrated into the ROS graph, and no controlled comparison or
  RViz2 GIF has been produced.

Planned improvements include parameterizing MPC through ROS/YAML, making
reference progress and metrics time/progress aware, integrating and tuning PID
under matched constraints, adding repeatable benchmark scripts, and recording a
validated RViz2 animation.
