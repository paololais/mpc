// Generate reference trajectory

#include "mpc/trajectory_generator.hpp"

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <cmath>
#include <memory>
#include <stdexcept>

class TrajectoryNode : public rclcpp::Node
{
public:
  TrajectoryNode()
  : Node("trajectory_node"), generator_(2.0, 1.0, 0.5)
  {
    dt_ = declare_parameter<double>("dt", 0.05);
    if (!std::isfinite(dt_) || dt_ <= 0.0) {
      throw std::invalid_argument("Trajectory timestep must be positive and finite");
    }

    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/reference_path", rclcpp::QoS(
        1).transient_local());

    timer_ = create_wall_timer(
      std::chrono::seconds(1), std::bind(
        &TrajectoryNode::publishPath,
        this));

    RCLCPP_INFO(get_logger(), "Trajectory publisher started.");
  }

private:
  void publishPath()
  {
    nav_msgs::msg::Path path;

    path.header.stamp = now();
    path.header.frame_id = "odom";

    constexpr double duration = 12.6;
    for (double t = 0.0; t <= duration; t += dt_) {
      mpc::State state;
      mpc::Control control;

      generator_.generate(t, state, control);

      geometry_msgs::msg::PoseStamped pose;

      pose.header = path.header;

      pose.pose.position.x = state.x;
      pose.pose.position.y = state.y;
      pose.pose.position.z = 0.0;

      pose.pose.orientation.z = std::sin(state.theta / 2.0);

      pose.pose.orientation.w = std::cos(state.theta / 2.0);

      path.poses.push_back(pose);
    }

    path_pub_->publish(path);

    RCLCPP_INFO(get_logger(), "Published reference path with %zu poses.", path.poses.size());
  }

  mpc::TrajectoryGenerator generator_;
  double dt_{0.05};

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrajectoryNode>());
  rclcpp::shutdown();
  return 0;
}
