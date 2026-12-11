// Small conversions shared by the nodes.
#pragma once

#include <ai_msgs/msg/perception_targets.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "parallax_car/driver.hpp"
#include "parallax_car/perception.hpp"

namespace parallax {

inline double seconds(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }
inline int64_t stamp_key(const builtin_interfaces::msg::Time& t) {
  return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
}

// The perception node's lane message (JSON); nothing if it cannot be read.
inline std::optional<LaneMessage> to_lane(const std::string& text) {
  const nlohmann::json j = nlohmann::json::parse(text, nullptr, false);
  if (!j.is_object()) return std::nullopt;
  const auto has = [&j](const char* key) { return j.contains(key) && !j[key].is_null(); };
  LaneMessage lane;
  lane.stamp = j.value("stamp", 0.0);
  if (has("fit")) lane.fit = j["fit"].get<LaneFit>();
  if (has("arm")) lane.arm = j["arm"].get<ArmFit>();
  if (has("stop")) lane.stop = j["stop"].get<double>();
  return lane;
}

// The planner's held junction line (JSON list of 4, or null).
inline std::optional<LaneFit> to_held(const std::string& text) {
  const nlohmann::json j = nlohmann::json::parse(text, nullptr, false);
  if (j.is_array() && j.size() == 4) return j.get<LaneFit>();
  return std::nullopt;
}

// ai_msgs targets from the perception node -> the driver's detections.
inline std::vector<Detection> to_detections(const ai_msgs::msg::PerceptionTargets& msg) {
  std::vector<Detection> out;
  for (const auto& target : msg.targets) {
    const auto& rect = target.rois.at(0).rect;
    Detection d{target.type,
                {static_cast<int>(rect.x_offset), static_cast<int>(rect.y_offset), static_cast<int>(rect.width),
                 static_cast<int>(rect.height)},
                std::numeric_limits<double>::quiet_NaN(),
                std::nullopt};
    bool have_z = false;
    for (const auto& a : target.attributes) {
      if (a.type == "distance_m" && !have_z) {
        d.z = a.value;
        have_z = true;
      } else if (a.type == "lamp" && !d.lamp) {
        d.lamp = a.value;
      }
    }
    out.push_back(std::move(d));
  }
  return out;
}

inline ai_msgs::msg::PerceptionTargets to_message(const std_msgs::msg::Header& header,
                                                  const std::vector<Target>& targets) {
  ai_msgs::msg::PerceptionTargets out;
  out.header = header;
  for (const Target& t : targets) {
    ai_msgs::msg::Target target;
    target.type = t.name;
    ai_msgs::msg::Roi roi;
    roi.type = t.label;
    roi.rect.x_offset = static_cast<uint32_t>(t.box[0]);
    roi.rect.y_offset = static_cast<uint32_t>(t.box[1]);
    roi.rect.width = static_cast<uint32_t>(t.box[2]);
    roi.rect.height = static_cast<uint32_t>(t.box[3]);
    roi.confidence = t.confidence;
    target.rois.push_back(roi);
    for (const auto& [key, value] : t.attributes) {
      ai_msgs::msg::Attribute a;
      a.type = key;
      a.value = static_cast<float>(value);
      target.attributes.push_back(a);
    }
    out.targets.push_back(std::move(target));
  }
  return out;
}

}  // namespace parallax
