// Odometry of the car from its wheel sensors and gyro.
// In:  /hil/ego/wheels (rear wheel angles), /hil/ego/imu (yaw rate)
// Out: /hil/odom (position and heading since the node started, speed, yaw rate)
#include <cmath>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "parallax_car/odometry.hpp"
#include "parallax_car/ros_common.hpp"

namespace parallax {

class OdometryNode : public rclcpp::Node {
 public:
  explicit OdometryNode(const rclcpp::NodeOptions& options) : rclcpp::Node("odometry", options) {
    pub_ = create_publisher<nav_msgs::msg::Odometry>("/hil/odom", 10);
    imu_ = create_subscription<sensor_msgs::msg::Imu>("/hil/ego/imu", 50, [this](const sensor_msgs::msg::Imu& m) {
      const double t = seconds(m.header.stamp);
      if (gyro_t_) odometry_.gyro(m.angular_velocity.z, t - *gyro_t_);
      gyro_t_ = t;
      rate_ = m.angular_velocity.z - odometry_.bias();
    });
    wheels_ = create_subscription<sensor_msgs::msg::JointState>(
        "/hil/ego/wheels", 50, [this](const sensor_msgs::msg::JointState& m) { on_wheels(m); });
  }

 private:
  void on_wheels(const sensor_msgs::msg::JointState& m) {
    const double t = seconds(m.header.stamp);
    const double ds = odometry_.wheel(m.position.at(0), m.position.at(1));
    auto out = std::make_unique<nav_msgs::msg::Odometry>();
    out->header.stamp = m.header.stamp;
    out->header.frame_id = "odom";
    out->child_frame_id = "rear_axle";
    out->pose.pose.position.x = odometry_.x();
    out->pose.pose.position.y = odometry_.y();
    out->pose.pose.orientation.z = std::sin(odometry_.heading() / 2);
    out->pose.pose.orientation.w = std::cos(odometry_.heading() / 2);
    if (wheel_t_ && t > *wheel_t_) out->twist.twist.linear.x = ds / (t - *wheel_t_);
    out->twist.twist.angular.z = odometry_.still() ? 0.0 : rate_;
    wheel_t_ = t;
    pub_->publish(std::move(out));
  }

  Odometry odometry_;
  std::optional<double> gyro_t_, wheel_t_;
  double rate_ = 0.0;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr wheels_;
};

}  // namespace parallax

RCLCPP_COMPONENTS_REGISTER_NODE(parallax::OdometryNode)
