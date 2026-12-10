#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "mpc/unicycle_model.hpp"

#include <chrono>
#include <cmath>
#include <memory>

class SimulatorNode : public rclcpp::Node
{
public:
  SimulatorNode()
  : Node("simulator_node")
  {
    dt_ = declare_parameter<double>("dt", 0.05);
    const double initial_x = declare_parameter<double>("initial_x", 0.0);
    const double initial_y = declare_parameter<double>("initial_y", 0.0);
    const double initial_theta = declare_parameter<double>("initial_theta", 0.785);
    state_ = mpc::State{initial_x, initial_y, initial_theta};
    model_ = std::make_unique<mpc::UnicycleModel>(dt_);

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&SimulatorNode::commandCallback, this, std::placeholders::_1));

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);

    last_command_time_ = now();

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(dt_));
    timer_ = create_wall_timer(period, std::bind(&SimulatorNode::update, this));

    RCLCPP_INFO(get_logger(), "Simulator started.");
  }

private:
  void commandCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    v_ = msg->linear.x;
    omega_ = msg->angular.z;
    last_command_time_ = now();
  }

  void update()
  {
    // Stop if the controller has stopped publishing commands.
    const double command_age = (now() - last_command_time_).seconds();

    const double v = command_age > 0.5 ? 0.0 : v_;
    const double omega = command_age > 0.5 ? 0.0 : omega_;

    // Forward Euler integration of the unicycle model.
    state_ = model_->step(state_, mpc::Control{v, omega});

    // Keep heading in [-pi, pi].
    state_.theta = std::atan2(std::sin(state_.theta), std::cos(state_.theta));

    publishOdometry(v, omega);
  }

  void publishOdometry(double v, double omega)
  {
    nav_msgs::msg::Odometry msg;

    msg.header.stamp = now();
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";

    msg.pose.pose.position.x = state_.x;
    msg.pose.pose.position.y = state_.y;
    msg.pose.pose.position.z = 0.0;

    msg.pose.pose.orientation.x = 0.0;
    msg.pose.pose.orientation.y = 0.0;
    msg.pose.pose.orientation.z = std::sin(state_.theta / 2.0);
    msg.pose.pose.orientation.w = std::cos(state_.theta / 2.0);

    msg.twist.twist.linear.x = v;
    msg.twist.twist.angular.z = omega;

    odom_pub_->publish(msg);
  }

  mpc::State state_{};
  std::unique_ptr<mpc::UnicycleModel> model_;

  double v_ = 0.0;
  double omega_ = 0.0;
  double dt_ = 0.05;

  rclcpp::Time last_command_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimulatorNode>());
  rclcpp::shutdown();
  return 0;
}
