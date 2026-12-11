
#include "mpc/pid_controller.hpp"
#include "mpc/unicycle_model.hpp"

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>
#include <chrono>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>

using namespace mpc;

class PIDNode : public rclcpp::Node
{
public:
    PIDNode()
        : Node("pid_node"),
          config_(loadConfig()),
          controller_(config_)
    {
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&PIDNode::odomCallback, this, std::placeholders::_1));

        path_sub_ = create_subscription<nav_msgs::msg::Path>(
            "/reference_path",
            rclcpp::QoS(1).transient_local(),
            std::bind(&PIDNode::pathCallback, this, std::placeholders::_1));

        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10);

        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(config_.dt));
        timer_ = create_wall_timer(
            period, std::bind(&PIDNode::controlLoop, this));

        last_control_time_ = now();

        RCLCPP_INFO(get_logger(), "PID controller node started");
    }

private:
    PIDConfig loadConfig()
    {
        PIDConfig config;

        const std::string controller_type =
            declare_parameter<std::string>("controller_type", "pid");
        if (controller_type != "pid") {
            throw std::invalid_argument("Only controller_type 'pid' is supported");
        }

        config.dt = declare_parameter<double>("dt", config.dt);
        config.kp_linear = declare_parameter<double>("kp_linear", config.kp_linear);
        config.ki_linear = declare_parameter<double>("ki_linear", config.ki_linear);
        config.kd_linear = declare_parameter<double>("kd_linear", config.kd_linear);
        config.kp_angular = declare_parameter<double>("kp_angular", config.kp_angular);
        config.ki_angular = declare_parameter<double>("ki_angular", config.ki_angular);
        config.kd_angular = declare_parameter<double>("kd_angular", config.kd_angular);
        config.max_integral = declare_parameter<double>(
            "max_integral", config.max_integral);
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

    static double wrapAngle(double angle)
    {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    static double yawFromQuaternion(
        const geometry_msgs::msg::Quaternion &q)
    {
        return std::atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }

    void odomCallback(
        const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        current_state_.x = msg->pose.pose.position.x;
        current_state_.y = msg->pose.pose.position.y;
        current_state_.theta = yawFromQuaternion(
            msg->pose.pose.orientation);

        have_odom_ = true;
    }

    void pathCallback(
        const nav_msgs::msg::Path::SharedPtr msg)
    {
        const bool first_path = !have_path_;

        if (msg->poses.size() < 2)
        {
            return;
        }

        reference_path_ = *msg;
        have_path_ = true;

        if (first_path)
        {
            progress_index_ = 0;
            controller_.reset();
        }
    }

    std::size_t findClosestIndex()
    {
        const std::size_t last = reference_path_.poses.size() - 1;

        const std::size_t start =
            progress_index_ > 3 ? progress_index_ - 3 : 0;

        const std::size_t end =
            std::min(last, progress_index_ + 30);

        std::size_t best_index = start;
        double best_distance = std::numeric_limits<double>::max();

        for (std::size_t i = start; i <= end; ++i)
        {
            const auto &pose = reference_path_.poses[i].pose;

            const double dx = current_state_.x - pose.position.x;
            const double dy = current_state_.y - pose.position.y;
            const double distance = dx * dx + dy * dy;

            if (distance < best_distance)
            {
                best_distance = distance;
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
        controller_.reset();
    }

    void controlLoop()
    {
        if (!have_odom_ || !have_path_)
        {
            return;
        }

        if (progress_index_ >= reference_path_.poses.size() - 1)
        {
            publishStop();
            return;
        }

        const rclcpp::Time current_time = now();
        const double dt = (current_time - last_control_time_).seconds();
        last_control_time_ = current_time;

        if (dt <= 0.0 || dt > 0.2)
        {
            controller_.reset();
            return;
        }

        const std::size_t index = findClosestIndex();

        const std::size_t next_index =
            std::min(index + 1, reference_path_.poses.size() - 1);

        const auto &current_pose =
            reference_path_.poses[index].pose;

        const auto &next_pose =
            reference_path_.poses[next_index].pose;

        State reference;
        reference.x = current_pose.position.x;
        reference.y = current_pose.position.y;
        reference.theta = yawFromQuaternion(
            current_pose.orientation);

        const double dx =
            next_pose.position.x - current_pose.position.x;

        const double dy =
            next_pose.position.y - current_pose.position.y;

        Control reference_control;
        reference_control.v = std::hypot(dx, dy) / config_.dt;

        const double next_theta =
            yawFromQuaternion(next_pose.orientation);

        reference_control.omega =
            wrapAngle(next_theta - reference.theta) / config_.dt;

        const mpc::Control command = controller_.compute(
            current_state_,
            reference,
            reference_control,
            dt);

        geometry_msgs::msg::Twist msg;
        msg.linear.x = command.v;
        msg.angular.z = command.omega;

        cmd_pub_->publish(msg);
    }

    PIDConfig config_;
    PIDController controller_;

    State current_state_;

    nav_msgs::msg::Path reference_path_;

    bool have_odom_{false};
    bool have_path_{false};

    std::size_t progress_index_{0};

    rclcpp::Time last_control_time_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PIDNode>());
    rclcpp::shutdown();
    return 0;
}
