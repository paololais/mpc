#include "mpc/mpc_solver.hpp"

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

class MPCNode : public rclcpp::Node
{
public:
  MPCNode()
  : Node("mpc_node"), config_(loadConfig()), solver_(config_)
  {
    odom_sub_ =
      create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      std::bind(&MPCNode::odomCallback, this, std::placeholders::_1));

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/reference_path", rclcpp::QoS(1).transient_local(),
      std::bind(&MPCNode::pathCallback, this, std::placeholders::_1));

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(config_.dt));
    timer_ = create_wall_timer(period, std::bind(&MPCNode::controlLoop, this));

    RCLCPP_INFO(get_logger(), "MPC controller started");
  }

private:
  static double wrapAngle(double angle)
  {
    return std::atan2(std::sin(angle), std::cos(angle));
  }


  static double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
  {
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  static mpc::MPCConfig makeConfig()
  {
    mpc::MPCConfig config;
    config.min_v = -1.5;
    config.max_v = 1.5;
    config.max_omega = 3.5;
    config.max_accel_v = 3.0;
    config.max_accel_omega = 8.0;
    return config;
  }

  mpc::MPCConfig loadConfig()
  {
    mpc::MPCConfig config = makeConfig();
    const std::string controller_type = declare_parameter<std::string>("controller_type", "mpc");
    if (controller_type != "mpc") {
      throw std::invalid_argument("Only controller_type 'mpc' is supported");
    }

    config.horizon = declare_parameter<int>("horizon", config.horizon);
    config.dt = declare_parameter<double>("dt", config.dt);
    config.q_x = declare_parameter<double>("q_x", config.q_x);
    config.q_y = declare_parameter<double>("q_y", config.q_y);
    config.q_theta = declare_parameter<double>("q_theta", config.q_theta);
    config.r_v = declare_parameter<double>("r_v", config.r_v);
    config.r_omega = declare_parameter<double>("r_omega", config.r_omega);
    config.s_v = declare_parameter<double>("s_v", config.s_v);
    config.s_omega = declare_parameter<double>("s_omega", config.s_omega);
    config.min_v = declare_parameter<double>("min_linear_velocity", config.min_v);
    config.max_v = declare_parameter<double>("max_linear_velocity", config.max_v);
    config.max_omega = declare_parameter<double>(
      "max_angular_velocity", config.max_omega);
    config.max_accel_v = declare_parameter<double>(
      "max_linear_acceleration", config.max_accel_v);
    config.max_accel_omega = declare_parameter<double>(
      "max_angular_acceleration", config.max_accel_omega);
    return config;
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    current_state_.x = msg->pose.pose.position.x;
    current_state_.y = msg->pose.pose.position.y;
    current_state_.theta = yawFromQuaternion(msg->pose.pose.orientation);

    have_odom_ = true;
  }

  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    const bool first_path = !have_path_;
    reference_path_ = *msg;

    if (reference_path_.poses.size() >= 2) {
      have_path_ = true;

      if (first_path) {progress_index_ = 0;}
    }
  }

  std::size_t findClosestIndex()
  {
    const auto & poses = reference_path_.poses;
    const std::size_t last = poses.size() - 1;

    // Initially search the entire path. Afterwards search a
    // forward window to avoid jumping between figure-eight branches.
    const std::size_t begin =
      (progress_index_ == 0) ? 0 :
      (progress_index_ > 3 ? progress_index_ - 3 : 0);

    const std::size_t end =
      std::min(last, progress_index_ + 30);

    std::size_t best_index = begin;
    double best_distance = 1e100;

    for (std::size_t i = begin; i <= end; ++i) {
      const double dx = current_state_.x - poses[i].pose.position.x;
      const double dy = current_state_.y - poses[i].pose.position.y;

      const double d2 = dx * dx + dy * dy;

      if (d2 < best_distance) {
        best_distance = d2;
        best_index = i;
      }
    }

    progress_index_ = std::max(progress_index_, best_index);
    return progress_index_;
  }

  void publishStop()
  {
    geometry_msgs::msg::Twist stop;
    cmd_pub_->publish(stop);
    previous_control_.v = 0.0;
    previous_control_.omega = 0.0;
  }

  void controlLoop()
  {
    if (!have_odom_ || !have_path_) {return;}

    const auto & poses = reference_path_.poses;
    const std::size_t last = poses.size() - 1;

    const std::size_t start_index = findClosestIndex();

    if (start_index >= last) {
      publishStop();
      return;
    }

    const int N = config_.horizon;
    const double dt = config_.dt;

    std::vector<mpc::State> reference_states(N + 1);
    std::vector<mpc::Control> reference_controls(N);

    // Construct N+1 reference states.
    for (int k = 0; k <= N; ++k) {
      const std::size_t index = std::min(start_index + static_cast<std::size_t>(k), last);

      const auto & pose = poses[index].pose;

      reference_states[k].x = pose.position.x;
      reference_states[k].y = pose.position.y;
      reference_states[k].theta = yawFromQuaternion(pose.orientation);
    }

    // Calculate feedforward controls from consecutive path poses.
    for (int k = 0; k < N; ++k) {
      const std::size_t index = start_index + static_cast<std::size_t>(k);

      if (index >= last) {
        reference_controls[k].v = 0.0;
        reference_controls[k].omega = 0.0;
        continue;
      }

      const auto & a = reference_states[k];
      const auto & b = reference_states[k + 1];

      const double dx = b.x - a.x;
      const double dy = b.y - a.y;

      reference_controls[k].v = std::hypot(dx, dy) / dt;

      reference_controls[k].omega = wrapAngle(b.theta - a.theta) / dt;
    }

    mpc::Control optimal_control;

    const bool success = solver_.solve(
      current_state_, previous_control_, reference_states,
      reference_controls, optimal_control);

    if (!success) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(), 2000, "MPC solve failed; publishing zero velocity");
      publishStop();
      return;
    }

    geometry_msgs::msg::Twist command;
    command.linear.x = optimal_control.v;
    command.angular.z = optimal_control.omega;

    cmd_pub_->publish(command);
    previous_control_ = optimal_control;
  }

  mpc::MPCConfig config_;
  mpc::MPCSolver solver_;

  mpc::State current_state_;
  mpc::Control previous_control_;

  nav_msgs::msg::Path reference_path_;

  bool have_odom_{false};
  bool have_path_{false};
  std::size_t progress_index_{0};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MPCNode>());
  rclcpp::shutdown();
  return 0;
}
