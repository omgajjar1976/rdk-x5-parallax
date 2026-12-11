// Safety gate: the only publisher of the car's command.
// In:  /hil/planner/cmd, /hil/estop (true latches), /hil/estop_reset
// Out: /hil/cmd_drive, at once for each command and e-stop, and at 15 Hz. Speed 0 means full brake in the bridge.
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>

#include "parallax_car/safety_gate.hpp"

namespace parallax {
using ackermann_msgs::msg::AckermannDriveStamped;

class SafetyNode : public rclcpp::Node {
 public:
  explicit SafetyNode(const rclcpp::NodeOptions& options) : rclcpp::Node("safety", options) {
    command_ =
        create_subscription<AckermannDriveStamped>("/hil/planner/cmd", 1, [this](const AckermannDriveStamped& m) {
          gate_.command(m.drive.speed, m.drive.steering_angle, now().seconds());
          source_stamp_ = m.header.stamp;
          tick();  // forward at once through the same gate; the timer keeps braking if commands stop
        });
    estop_ = create_subscription<std_msgs::msg::Bool>("/hil/estop", 10, [this](const std_msgs::msg::Bool& m) {
      if (!m.data) return;
      gate_.estop();
      RCLCPP_WARN(get_logger(), "E-STOP latched (reset on /hil/estop_reset)");
      tick();
    });
    reset_ = create_subscription<std_msgs::msg::Empty>("/hil/estop_reset", 10, [this](const std_msgs::msg::Empty&) {
      gate_.reset();
      RCLCPP_INFO(get_logger(), "e-stop reset");
    });
    pub_ = create_publisher<AckermannDriveStamped>("/hil/cmd_drive", 1);
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / 15), [this]() { tick(); });
  }

 private:
  void tick() {
    const rclcpp::Time time = now();
    if (time.seconds() == 0) return;
    const SafetyGate::Out gated = gate_.gate(time.seconds());
    auto out = std::make_unique<AckermannDriveStamped>();
    out->header.stamp = source_stamp_ ? *source_stamp_ : static_cast<builtin_interfaces::msg::Time>(time);
    out->drive.speed = static_cast<float>(gated.speed);
    out->drive.steering_angle = static_cast<float>(gated.steer);
    pub_->publish(std::move(out));
  }

  SafetyGate gate_;
  std::optional<builtin_interfaces::msg::Time> source_stamp_;
  rclcpp::Subscription<AckermannDriveStamped>::SharedPtr command_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_;
  rclcpp::Publisher<AckermannDriveStamped>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace parallax

RCLCPP_COMPONENTS_REGISTER_NODE(parallax::SafetyNode)
