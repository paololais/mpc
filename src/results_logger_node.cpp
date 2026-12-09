#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <functional>
#include <stdexcept>

class ResultsLoggerNode : public rclcpp::Node{
public:
    ResultsLoggerNode() : Node("results_logger_node"){
        output_file_ = declare_parameter<std::string>(
            "output_file", "results/run.csv");

        const std::filesystem::path file_path(output_file_);
        if (!file_path.parent_path().empty()) {
            std::filesystem::create_directories(file_path.parent_path());
        }

        file_.open(output_file_, std::ios::out);
        if (!file_.is_open()) {
            throw std::runtime_error("Could not open results file: " + output_file_);
        }

        file_ << "time,x,y,theta,v,omega,ref_x,ref_y," "position_error,heading_error\n";

        path_sub_ = create_subscription<nav_msgs::msg::Path>(
            "/reference_path",
            rclcpp::QoS(1).transient_local(),
            std::bind(&ResultsLoggerNode::pathCallback, this, std::placeholders::_1));

        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("/odom", 10, std::bind(&ResultsLoggerNode::odomCallback, this, std::placeholders::_1));

        RCLCPP_INFO(get_logger(), "Saving results to: %s", output_file_.c_str());
    }

private:
    void pathCallback(const nav_msgs::msg::Path::SharedPtr msg){
        reference_path_ = *msg;
        have_reference_ = !reference_path_.poses.empty();
    }

    static double wrapAngle(double angle){
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg){
        const auto &p = msg->pose.pose.position;
        const auto &q = msg->pose.pose.orientation;

        const double theta = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

        const double v = msg->twist.twist.linear.x;
        const double omega = msg->twist.twist.angular.z;

        const double stamp = rclcpp::Time(msg->header.stamp).seconds();

        if (!have_start_time_) {
            start_time_ = stamp;
            have_start_time_ = true;
        }

        double ref_x = std::numeric_limits<double>::quiet_NaN();
        double ref_y = std::numeric_limits<double>::quiet_NaN();
        double position_error = std::numeric_limits<double>::quiet_NaN();
        double heading_error = std::numeric_limits<double>::quiet_NaN();

        if (have_reference_) {
            double best_distance_squared = std::numeric_limits<double>::max();

            double best_heading = 0.0;

            for (const auto &pose : reference_path_.poses) {
                const double dx = p.x - pose.pose.position.x;
                const double dy = p.y - pose.pose.position.y;
                const double distance_squared = dx * dx + dy * dy;

                if (distance_squared < best_distance_squared) {
                    best_distance_squared = distance_squared;
                    ref_x = pose.pose.position.x;
                    ref_y = pose.pose.position.y;

                    const auto &rq = pose.pose.orientation;
                    best_heading = std::atan2(2.0 * (rq.w * rq.z + rq.x * rq.y), 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z));
                }
            }

            position_error = std::sqrt(best_distance_squared);
            heading_error = wrapAngle(best_heading - theta);
        }

        file_ << stamp - start_time_ << ','
              << p.x << ',' << p.y << ',' << theta << ','
              << v << ',' << omega << ','
              << ref_x << ',' << ref_y << ','
              << position_error << ',' << heading_error << '\n';

        // Flush each row so a run is still useful if interrupted.
        file_.flush();
    }

    std::string output_file_;
    std::ofstream file_;

    nav_msgs::msg::Path reference_path_;
    bool have_reference_{false};
    bool have_start_time_{false};
    double start_time_{0.0};

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

int main(int argc, char **argv){
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ResultsLoggerNode>());
    rclcpp::shutdown();
    return 0;
}