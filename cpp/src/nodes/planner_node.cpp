// Planner: the ROS side of driver.hpp. Messages in, one command out; the decisions are made there.
//
// In:  /stereo_yolo/detections, /stereo_yolo/lane, /image_combine_raw/right/camera_info, /hil/ego/speed,
//      /hil/odom (use_odom), /hil/lidar/points (use_lidar), /StereoNetNode/stereonet_depth (net_check_m)
// Out: /hil/planner/cmd (at once for each result and at 15 Hz; header.stamp = the image the command is based on),
//      /hil/planner/state (JSON), /hil/planner/held (JSON: the line held through a junction, or null),
//      /hil/planner/heads (JSON: where our signal heads are in the picture, or null)
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <cmath>
#include <cstring>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>

#include "parallax_car/driver.hpp"
#include "parallax_car/ros_common.hpp"

namespace parallax {
namespace {
using ackermann_msgs::msg::AckermannDriveStamped;
using std_msgs::msg::String;
constexpr double kCommandHz = 15.0;

}  // namespace

class PlannerNode : public rclcpp::Node {
 public:
  explicit PlannerNode(const rclcpp::NodeOptions& options) : rclcpp::Node("planner", options) {
    Settings set;
    set.cruise_mps = declare_parameter("cruise_mps", set.cruise_mps);
    set.cam_height_m = declare_parameter("cam_height_m", set.cam_height_m);
    set.steer = declare_parameter("steer", set.steer);
    set.stop_line = declare_parameter("stop_line", set.stop_line);
    set.use_lidar = declare_parameter("use_lidar", set.use_lidar);
    set.use_odom = declare_parameter("use_odom", set.use_odom);
    set.net_check_m = declare_number("net_check_m", 0.0);
    set.signal_heads = declare_parameter("signal_heads", set.signal_heads);
    set.map_file = declare_parameter("map_file", set.map_file);
    set.route_from = declare_parameter("route_from", set.route_from);
    set.route_to = declare_parameter("route_to", set.route_to);
    set.lane_change = declare_parameter("lane_change", set.lane_change);
    driver_ = std::make_unique<Driver>(set);

    if (set.use_lidar)  // no LiDAR publishing = no effect
      lidar_ = create_subscription<sensor_msgs::msg::PointCloud2>(
          "/hil/lidar/points", rclcpp::SensorDataQoS(),
          [this](const sensor_msgs::msg::PointCloud2& m) { on_lidar(m); });
    if (set.lane_change)  // the blind-spot LiDAR: without it (or without this setting) the car never changes lanes
      side_ = create_subscription<sensor_msgs::msg::PointCloud2>(
          "/hil/lidar_side/points", rclcpp::SensorDataQoS(),
          [this](const sensor_msgs::msg::PointCloud2& m) { on_side(m); });
    if (set.use_odom)
      odom_ = create_subscription<nav_msgs::msg::Odometry>("/hil/odom", 50,
                                                           [this](const nav_msgs::msg::Odometry& m) { on_odom(m); });
    lane_ = create_subscription<String>("/stereo_yolo/lane", 1, [this](const String& m) { on_lane(m); });
    info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "/image_combine_raw/right/camera_info", 1, [this](const sensor_msgs::msg::CameraInfo& m) { on_info(m); });
    detections_ = create_subscription<ai_msgs::msg::PerceptionTargets>(
        "/stereo_yolo/detections", 1, [this](const ai_msgs::msg::PerceptionTargets& m) { on_detections(m); });
    plan_ = create_subscription<String>("/v2x/signal_plan", 1,
                                        [this](const String& m) { driver_->signal_plan(m.data, now().seconds()); });
    traffic_ = create_subscription<String>("/v2x/traffic", 1,
                                           [this](const String& m) { driver_->traffic(m.data, now().seconds()); });
    destination_ = create_subscription<String>(
        "/v2x/destination", 1, [this](const String& m) { driver_->destination(m.data, now().seconds()); });
    speed_ = create_subscription<std_msgs::msg::Float32>("/hil/ego/speed", 10, [this](const std_msgs::msg::Float32& m) {
      driver_->speedometer(m.data, now().seconds());
    });
    if (set.net_check_m != 0.0)
      depth_ = create_subscription<sensor_msgs::msg::Image>("/StereoNetNode/stereonet_depth", 5,
                                                            [this](const sensor_msgs::msg::Image& m) { on_depth(m); });
    command_pub_ = create_publisher<AckermannDriveStamped>("/hil/planner/cmd", 1);
    state_pub_ = create_publisher<String>("/hil/planner/state", 10);
    held_pub_ = create_publisher<String>("/hil/planner/held", 1);
    heads_pub_ = create_publisher<String>("/hil/planner/heads", 1);
    indicator_pub_ = create_publisher<String>("/hil/planner/indicator", 1);
    timer_ =
        rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / kCommandHz), [this]() { tick(); });
  }

 private:
  // both 22 and 22.0 are accepted
  double declare_number(const std::string& name, double fallback) {
    rcl_interfaces::msg::ParameterDescriptor any;
    any.dynamic_typing = true;
    const rclcpp::ParameterValue value = declare_parameter(name, rclcpp::ParameterValue(fallback), any);
    return value.get_type() == rclcpp::PARAMETER_INTEGER ? static_cast<double>(value.get<int64_t>())
                                                         : value.get<double>();
  }

  void on_info(const sensor_msgs::msg::CameraInfo& ci) {
    if (!driver_->camera(ci.p[0], ci.p[5], ci.p[2], ci.p[6], static_cast<int>(ci.height))) return;
    const double height = driver_->settings().cam_height_m;
    RCLCPP_INFO(get_logger(), "camera fx=%.1f cx=%.0f, cruise %.0f km/h, road distance %s", ci.p[0], ci.p[2],
                driver_->settings().cruise_mps * 3.6, height != 0.0 ? "on" : "off");
  }

  void on_depth(const sensor_msgs::msg::Image& m) {
    if (m.encoding != "mono16" && m.encoding != "16UC1") return;
    const cv::Mat depth(static_cast<int>(m.height), static_cast<int>(m.width), CV_16U,
                        const_cast<uint8_t*>(m.data.data()), m.step);
    driver_->stereonet_depth(stamp_key(m.header.stamp), depth);
  }

  void on_side(const sensor_msgs::msg::PointCloud2& m) {
    std::vector<Point> points(m.data.size() / m.point_step);
    for (size_t i = 0; i < points.size(); ++i) std::memcpy(&points[i], m.data.data() + i * m.point_step, sizeof(Point));
    driver_->side_scan(points, now().seconds());
  }

  void on_lidar(const sensor_msgs::msg::PointCloud2& m) {
    std::vector<Point> points(m.data.size() / m.point_step);
    for (size_t i = 0; i < points.size(); ++i) std::memcpy(&points[i], m.data.data() + i * m.point_step, sizeof(Point));
    driver_->lidar_scan(points, seconds(m.header.stamp), now().seconds());
  }

  void on_odom(const nav_msgs::msg::Odometry& m) {
    const auto& p = m.pose.pose.position;
    const auto& q = m.pose.pose.orientation;
    driver_->odometry(p.x, p.y, 2.0 * std::atan2(q.z, q.w), m.twist.twist.linear.x, now().seconds());
  }

  void on_lane(const String& m) {
    if (const auto lane = to_lane(m.data)) driver_->lane_seen(*lane, now().seconds());
  }

  void on_detections(const ai_msgs::msg::PerceptionTargets& msg) {
    if (!driver_->has_camera()) return;
    source_stamp_ = msg.header.stamp;
    driver_->detections(stamp_key(msg.header.stamp), seconds(msg.header.stamp), to_detections(msg), now().seconds());
    tick();  // decide and send at once: waiting for the 15 Hz timer added up to 67 ms
  }

  void tick() {
    const rclcpp::Time time = now();
    const double t = time.seconds();
    if (t == 0 || !driver_->ready()) return;  // the car stays braked
    const auto [command, status] = driver_->step(t);
    auto out = std::make_unique<AckermannDriveStamped>();
    // the IMAGE's stamp, so the bridge can measure image-to-command
    out->header.stamp = source_stamp_ ? *source_stamp_ : static_cast<builtin_interfaces::msg::Time>(time);
    out->drive.speed = static_cast<float>(command.speed);
    out->drive.steering_angle = static_cast<float>(command.steer);
    command_pub_->publish(std::move(out));
    String text;
    text.data = status.dump();
    state_pub_->publish(text);
    text.data = status["held"].dump();
    held_pub_->publish(text);
    text.data = status["heads"].dump();
    heads_pub_->publish(text);
    text.data = status["indicator"].get<std::string>();
    indicator_pub_->publish(text);
    log_changes(t, command, status["gap"]);
  }

  void log_changes(double t, const Command& command, const nlohmann::json& gap) {
    const std::optional<Stage> stage = driver_->junction_stage();
    if (stage && stage != stage_) {
      RCLCPP_INFO(get_logger(), "sim %.2fs  junction: %s", t, to_string(*stage));
      stage_ = stage;
    }
    if (command.reason != reason_) {
      RCLCPP_INFO(get_logger(), "sim %.2fs  %s -> %s  speed %.1f m/s  gap %s m", t,
                  reason_.empty() ? "None" : reason_.c_str(), command.reason.c_str(), command.speed,
                  gap.is_null() ? "None" : gap.dump().c_str());
      reason_ = command.reason;
    }
  }

  std::unique_ptr<Driver> driver_;
  std::optional<builtin_interfaces::msg::Time> source_stamp_;
  std::string reason_;
  std::optional<Stage> stage_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_, side_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<String>::SharedPtr lane_, plan_, traffic_, destination_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::Subscription<ai_msgs::msg::PerceptionTargets>::SharedPtr detections_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr speed_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_;
  rclcpp::Publisher<AckermannDriveStamped>::SharedPtr command_pub_;
  rclcpp::Publisher<String>::SharedPtr state_pub_, held_pub_, heads_pub_, indicator_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace parallax

RCLCPP_COMPONENTS_REGISTER_NODE(parallax::PlannerNode)
