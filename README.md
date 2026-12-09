# MPC
Implementation in ROS2 of a Linear Time-Varying Model Predictive Controller (LTV-MPC) for a differential-drive robot, using C++17 and OSQP solver.
Comparison against a classical PID controller.

dependencies:
- OSQP
- OsqpEigen

3-DOF unicycle model, simulated on a node. Linearization around the reference trajectory.

## MPC details
Prediction horizon: predict the robot's future state over N steps.

Steps:
1. Receive the latest odometry.
2. Update the reference trajectory.
3. Linearize the model.
4. Solve the QP.
5. Apply the first control input.
6. Repeat.

Cost-function:
1. The robot should follow the desired trajectory.
2. The control inputs should not become unnecessarily aggressive.
3. Changes in control inputs should be smooth.

Constraints are imposed directly on the otpimization problem:
- velocity constraints
- acceleration constraints

Convert the problem into a QP one for OSQP and define decision vector.
The resulting optimization problem is a convex QP as long as our weight matrices are positive semidefinite and our constraints are linear.
We will use Eigen for matrix operations and OsqpEigen for constructing and solving the QP.

## ROS2 node architecture
| Node              | Responsibility                    |
| ---               | ---                               |
| trajectory_node	| Generate reference trajectory     |
| mpc_node	        | Calculate MPC control commands    |
| simulator_node	| Simulate differential-drive robot |

## ROS2 topic design
| Topic	            | Message	                        | Direction |
| --- | --- | --- |
| /odom	            | nav_msgs/Odometry	                | Simulator → Controller |
| /reference_path	| nav_msgs/Path	                    | Trajectory → Visualization |
| /cmd_vel	        | geometry_msgs/Twist	            | Controller → Simulator |
| /robot_path	    | nav_msgs/Path	                    | Simulator → Visualization |
| /reference_marker	| visualization_msgs/MarkerArray	| Trajectory → RViz2 |


## Experiments
- A: figure-eight
- B: Sharp corners

## Metrics
- tracking error
- control effort
- control smoothness
- computational performance

