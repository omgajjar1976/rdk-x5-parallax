// YOLO on the BPU + a stereo distance per object + the lane, for the RDK X5 with a stereo camera.
//
// In:  /image_combine_raw (nv12, left above right, rectified), /image_combine_raw/right/camera_info,
//      /hil/ego/speed and /hil/planner/held (lane work only)
// Out: /stereo_yolo/detections, /stereo_yolo/lane (with lane_cam_height_m > 0), /stereo_yolo/perf
#include <ai_msgs/msg/perception_targets.hpp>
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>

#include "parallax_car/numeric.hpp"
#include "parallax_car/perception.hpp"
#include "parallax_car/ros_common.hpp"

namespace parallax {
using std_msgs::msg::String;
using Clock = std::chrono::steady_clock;
namespace {
constexpr int kSummaryFrames = 30;  // one log line per this many frames
double ms(Clock::time_point a, Clock::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); }
}  // namespace

class StereoYoloNode : public rclcpp::Node {
 public:
  explicit StereoYoloNode(const rclcpp::NodeOptions& options) : rclcpp::Node("stereo_yolo", options) {
    const auto model = declare_parameter<std::string>(
        "model", "/app/pydev_demo/models/yolo11m_detect_bayese_640x640_nv12_modified.bin");
    const double score = declare_parameter("score_thres", 0.25);
    const double light_score = declare_parameter("light_score_thres", 0.12);  // traffic lights only
    const double nms_iou = declare_parameter("nms_thres", 0.45);
    PerceptionSettings set;
    set.nms_iou = nms_iou;
    set.min_distance_m = declare_parameter("min_distance_m", set.min_distance_m);
    set.lane_cam_height_m = declare_parameter("lane_cam_height_m", set.lane_cam_height_m);
    set.lane_cam_forward_m = declare_parameter("lane_cam_forward_m", set.lane_cam_forward_m);
    set.lane_cam_left_m = declare_parameter("lane_cam_left_m", set.lane_cam_left_m);
    set.lane_width_m = declare_parameter("lane_width_m", set.lane_width_m);
    set.closer_look = declare_parameter("closer_look", set.closer_look);
    set.blob_lamps = declare_parameter("blob_lamps", set.blob_lamps);
    // the lane-line network, when there is one: without it (or if it cannot be loaded) the lane comes from the paint
    // finder
    const auto lane_model = declare_parameter<std::string>("lane_model", "none");
    std::unique_ptr<LaneSegmenter> segmenter;
    if (lane_model != "none" && !lane_model.empty()) {
      try {
        segmenter = make_bpu_lane_segmenter(lane_model);
        RCLCPP_INFO(get_logger(), "lane lines from %s", segmenter->name().c_str());
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "no lane model, lane from paint only: %s", e.what());
      }
    }
    perception_ = std::make_unique<Perception>(
        set, make_bpu_detector(model, static_cast<float>(score), static_cast<float>(light_score), nms_iou),
        std::move(segmenter));

    // test hook, as in the Python node: "from,to" simulation seconds in which the camera's lane is not sent
    const auto blackout = declare_parameter<std::string>("lane_blackout", "none");
    if (const size_t comma = blackout.find(','); comma != std::string::npos) {
      blackout_from_ = std::stod(blackout.substr(0, comma));
      blackout_to_ = std::stod(blackout.substr(comma + 1));
    }
    lane_pub_ = create_publisher<String>("/stereo_yolo/lane", 10);
    mask_pub_ =
        create_publisher<sensor_msgs::msg::Image>("/stereo_yolo/lane_mask", 2);  // the network's lane lines, half size
    pub_ = create_publisher<ai_msgs::msg::PerceptionTargets>("/stereo_yolo/detections", 10);
    perf_pub_ = create_publisher<String>("/stereo_yolo/perf", 10);
    info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "/image_combine_raw/right/camera_info", 1, [this](const sensor_msgs::msg::CameraInfo& m) { on_info(m); });
    // depth 1: newest frame, no backlog; reliable, because best effort drops whole frames of this size
    image_ = create_subscription<sensor_msgs::msg::Image>(
        "/image_combine_raw", rclcpp::QoS(1).reliable(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) { on_image(*m); });
    held_ = create_subscription<String>("/hil/planner/held", 1,
                                        [this](const String& m) { perception_->held_line(to_held(m.data)); });
    heads_ = create_subscription<String>("/hil/planner/heads", 1, [this](const String& m) {
      std::vector<std::array<double, 4>> rois;
      const auto parsed = nlohmann::json::parse(m.data, nullptr, false);
      if (parsed.is_array())
        for (const auto& r : parsed)
          if (r.is_array() && r.size() == 4) rois.push_back({r[0], r[1], r[2], r[3]});
      perception_->head_rois(std::move(rois));
    });
    speed_ = create_subscription<std_msgs::msg::Float32>(
        "/hil/ego/speed", 1, [this](const std_msgs::msg::Float32& m) { perception_->ego_speed(m.data); });
    window_start_ = Clock::now();
    RCLCPP_INFO(get_logger(), "model %s loaded | stereo distance: C++", perception_->detector_name().c_str());
  }

 private:
  void on_info(const sensor_msgs::msg::CameraInfo& ci) {
    const bool had = perception_->ready();
    perception_->camera(ci.p[0], ci.p[5], ci.p[2], ci.p[6], ci.p[3]);
    if (!had && perception_->ready())
      RCLCPP_INFO(get_logger(), "rectified fx=%.2fpx  fx*B=%.3fpx*m  B=%.2fmm", ci.p[0], perception_->fx_b(),
                  perception_->fx_b() / ci.p[0] * 1000);
  }

  void on_image(const sensor_msgs::msg::Image& msg) {
    if (!perception_->ready()) return;
    const int width = static_cast<int>(msg.width), both = static_cast<int>(msg.height), height = both / 2;
    if (msg.encoding != "nv12" || msg.data.size() < static_cast<size_t>(width) * both * 3 / 2) return;
    const auto t0 = Clock::now();
    auto* data = const_cast<uint8_t*>(msg.data.data());
    const cv::Mat grey(both, width, CV_8U, data);
    const cv::Mat left = grey.rowRange(0, height), right = grey.rowRange(height, both);
    const cv::Mat uv(height / 2, width / 2, CV_8UC2, data + static_cast<size_t>(width) * both);  // the left half
    if (perception_->lane_enabled()) publish_lane(left, uv, msg.header);  // steering must not wait
    const auto t1 = Clock::now();
    const std::vector<RawBox> boxes = perception_->detect(left, uv);
    const auto t2 = Clock::now();
    const std::vector<Target> targets = perception_->targets(left, right, uv, boxes);
    pub_->publish(to_message(msg.header, targets));
    const auto t3 = Clock::now();
    const double age = static_cast<double>(now().nanoseconds() - stamp_key(msg.header.stamp)) / 1e6;
    report({ms(t0, t1), ms(t1, t2), ms(t2, t3), ms(t0, t3), age, static_cast<double>(boxes.size())}, targets);
  }

  void publish_mask(const cv::Mat& mask, const std_msgs::msg::Header& header) {
    sensor_msgs::msg::Image out;
    out.header = header;
    out.height = mask.rows / 2;
    out.width = mask.cols / 2;
    out.encoding = "mono8";
    out.step = out.width;
    out.data.resize(static_cast<size_t>(out.width) * out.height);
    for (uint32_t r = 0; r < out.height; ++r)
      for (uint32_t c = 0; c < out.width; ++c)
        out.data[static_cast<size_t>(r) * out.width + c] = mask.at<uint8_t>(2 * r, 2 * c);
    mask_pub_->publish(out);
  }

  void publish_lane(const cv::Mat& left, const cv::Mat& uv, const std_msgs::msg::Header& header) {
    const auto t0 = Clock::now();
    const LaneMessage lane = perception_->find_lane(left, seconds(header.stamp), uv);
    if (!perception_->lane_mask().empty()) publish_mask(perception_->lane_mask(), header);
    nlohmann::json out = {{"stamp", lane.stamp}, {"fit", nullptr}, {"stop", nullptr}, {"arm", nullptr}};
    if (lane.fit && !(lane.stamp >= blackout_from_ && lane.stamp <= blackout_to_)) out["fit"] = *lane.fit;
    if (lane.stop) out["stop"] = *lane.stop;
    if (lane.arm) out["arm"] = *lane.arm;
    out["source"] = perception_->lane_from_network() ? "network" : "paint";
    out["ms"] = round_to(ms(t0, Clock::now()), 2);
    String text;
    text.data = out.dump();
    lane_pub_->publish(text);
  }

  struct Timing {
    double unpack, yolo, stereo, total, age, n;
  };

  void report(const Timing& t, const std::vector<Target>& targets) {
    String text;
    text.data = nlohmann::json{{"unpack_ms", round_to(t.unpack, 2)}, {"yolo_ms", round_to(t.yolo, 2)},
                               {"stereo_ms", round_to(t.stereo, 2)}, {"total_ms", round_to(t.total, 2)},
                               {"age_ms", round_to(t.age, 2)},       {"n", static_cast<int>(t.n)}}
                    .dump();
    perf_pub_->publish(text);
    sum_ = {sum_.unpack + t.unpack, sum_.yolo + t.yolo, sum_.stereo + t.stereo,
            sum_.total + t.total,   sum_.age + t.age,   sum_.n + t.n};
    if (++frames_ < kSummaryFrames) return;
    const double dt = std::chrono::duration<double>(Clock::now() - window_start_).count();
    std::string seen;
    for (const Target& target : targets) seen += (seen.empty() ? "" : ", ") + target.label;
    const double k = kSummaryFrames;
    RCLCPP_INFO(get_logger(),
                "%.1f fps | yolo %.1f ms, stereo %.1f ms, total %.1f ms, frame age %.0f ms, objects %.1f | %s", k / dt,
                sum_.yolo / k, sum_.stereo / k, sum_.total / k, sum_.age / k, sum_.n / k, seen.c_str());
    sum_ = {};
    frames_ = 0;
    window_start_ = Clock::now();
  }

  std::unique_ptr<Perception> perception_;
  Timing sum_{};
  int frames_ = 0;
  Clock::time_point window_start_;
  rclcpp::Publisher<String>::SharedPtr lane_pub_, perf_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr mask_pub_;
  double blackout_from_ = 1.0, blackout_to_ = 0.0;  // empty unless the test hook is set
  rclcpp::Publisher<ai_msgs::msg::PerceptionTargets>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_;
  rclcpp::Subscription<String>::SharedPtr held_, heads_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr speed_;
};

}  // namespace parallax

RCLCPP_COMPONENTS_REGISTER_NODE(parallax::StereoYoloNode)
