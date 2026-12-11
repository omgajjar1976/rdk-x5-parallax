// Simulator stereo -> the real camera's topics.
// In:  /hil/stereo/{left,right}/image_raw (bgr8, same stamp for a pair) + camera_info (Tx in px*m),
//      or /hil/stereo/nv12/image_raw (the pair already stacked by the sender; passed on unchanged)
// Out: /image_combine_raw (nv12, left above right), /image_combine_raw/{left,right}/camera_info (Tx in px*mm)
#include <array>
#include <chrono>
#include <map>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <string>

#include "parallax_car/ros_common.hpp"
#include "parallax_car/stereo_geom.hpp"

namespace parallax {
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
namespace {
const std::array<std::string, 2> kSides = {"left", "right"};
}

class HilInputNode : public rclcpp::Node {
 public:
  explicit HilInputNode(const rclcpp::NodeOptions& options) : rclcpp::Node("hil_input", options) {
    max_age_ = declare_parameter("max_age_s", 0.2);
    pub_ = create_publisher<Image>("/image_combine_raw", rclcpp::QoS(1).reliable());
    for (size_t s = 0; s < 2; ++s) {
      info_pub_[s] = create_publisher<CameraInfo>("/image_combine_raw/" + kSides[s] + "/camera_info", 10);
      images_[s] = create_subscription<Image>("/hil/stereo/" + kSides[s] + "/image_raw", rclcpp::SensorDataQoS(),
                                              [this, s](Image::ConstSharedPtr m) { on_image(s, std::move(m)); });
      infos_[s] = create_subscription<CameraInfo>("/hil/stereo/" + kSides[s] + "/camera_info", rclcpp::SensorDataQoS(),
                                                  [this, s](const CameraInfo& m) { info_[s] = m; });
    }
    nv12_ = create_subscription<Image>("/hil/stereo/nv12/image_raw", rclcpp::SensorDataQoS(),
                                       [this](Image::UniquePtr m) { on_nv12(std::move(m)); });
    log_time_ = std::chrono::steady_clock::now();
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.2), [this]() { log(); });
  }

 private:
  void on_image(size_t side, Image::ConstSharedPtr msg) {
    ++count_[side];
    const int64_t key = stamp_key(msg->header.stamp);
    auto& pair = pending_[key];
    pair[side] = std::move(msg);
    if (!pair[0] || !pair[1]) {
      while (pending_.size() > 4) {  // the other eye of the oldest ones is not coming
        pending_.erase(pending_.begin());
        ++unpaired_;
      }
      return;
    }
    const Image::ConstSharedPtr left = pair[0], right = pair[1];
    pending_.erase(key);
    if (!usable(key)) return;
    if (left->encoding != "bgr8" || right->encoding != "bgr8" || left->width != right->width ||
        left->height != right->height) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "refused: not a matching bgr8 pair");
      return;
    }
    const auto t0 = std::chrono::steady_clock::now();
    const auto view = [](const Image& m) {
      return cv::Mat(static_cast<int>(m.height), static_cast<int>(m.width), CV_8UC3,
                     const_cast<uint8_t*>(m.data.data()), m.step);
    };
    auto out = std::make_unique<Image>();
    out->header = left->header;
    out->height = 2 * left->height;
    out->width = left->width;
    out->step = left->width;
    out->encoding = "nv12";
    out->data = bgr_pair_to_nv12(view(*left), view(*right));
    convert_ms_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    ++converted_;
    send(std::move(out));
  }

  void on_nv12(Image::UniquePtr msg) {
    if (msg->encoding != "nv12" || msg->step != msg->width || msg->height % 4 ||
        msg->data.size() != static_cast<size_t>(msg->width) * msg->height * 3 / 2) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "refused: not a stacked NV12 pair (%s %ux%u, %zu bytes)",
                            msg->encoding.c_str(), msg->width, msg->height, msg->data.size());
      return;
    }
    ++count_[0];
    ++count_[1];
    if (usable(stamp_key(msg->header.stamp))) send(std::move(msg));
  }

  // both camera_infos known and the image not older than max_age_s
  bool usable(int64_t key) {
    if (!info_[0] || !info_[1]) return false;
    const int64_t time = now().nanoseconds();
    if (time && static_cast<double>(time - key) * 1e-9 > max_age_) {
      ++stale_;
      return false;
    }
    return true;
  }

  void send(Image::UniquePtr out) {
    const auto stamp = out->header.stamp;
    pub_->publish(std::move(out));
    for (size_t s = 0; s < 2; ++s) {
      CameraInfo copy = *info_[s];
      copy.header.stamp = stamp;
      copy.p[3] *= 1000.0;  // Tx in px*m -> px*mm, the unit the camera driver publishes
      info_pub_[s]->publish(copy);
    }
    ++sent_;
  }

  void log() {
    const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - log_time_).count();
    if (dt < 5.0) return;
    RCLCPP_INFO(
        get_logger(), "per wall second: in L %.1f R %.1f, out %.1f | dropped unpaired %d stale %d | convert %.1f ms",
        count_[0] / dt, count_[1] / dt, sent_ / dt, unpaired_, stale_, converted_ ? convert_ms_ / converted_ : 0.0);
    count_ = {0, 0};
    sent_ = unpaired_ = stale_ = converted_ = 0;
    convert_ms_ = 0;
    log_time_ = std::chrono::steady_clock::now();
  }

  double max_age_ = 0.2, convert_ms_ = 0;
  std::map<int64_t, std::array<Image::ConstSharedPtr, 2>> pending_;
  std::array<std::optional<CameraInfo>, 2> info_;
  std::array<int, 2> count_{0, 0};
  int sent_ = 0, unpaired_ = 0, stale_ = 0, converted_ = 0;
  std::chrono::steady_clock::time_point log_time_;
  rclcpp::Publisher<Image>::SharedPtr pub_;
  std::array<rclcpp::Publisher<CameraInfo>::SharedPtr, 2> info_pub_;
  std::array<rclcpp::Subscription<Image>::SharedPtr, 2> images_;
  std::array<rclcpp::Subscription<CameraInfo>::SharedPtr, 2> infos_;
  rclcpp::Subscription<Image>::SharedPtr nv12_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace parallax

RCLCPP_COMPONENTS_REGISTER_NODE(parallax::HilInputNode)
