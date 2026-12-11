// The car's dimensions and limits (Webots BmwX5). The car's origin is the middle of the rear axle.
#pragma once

namespace parallax::car {

inline constexpr double kCamForwardM = 1.72;  // left camera ahead of the rear axle
inline constexpr double kCamLeftM = 0.04;     // ...left of the centre line
inline constexpr double kCamHeightM = 1.70;   // ...above the road
inline constexpr double kFrontM = 3.85;       // front bumper ahead of the rear axle
inline constexpr double kBumperM = 2.13;      // front bumper ahead of the camera
inline constexpr double kWheelbaseM = 2.995;
inline constexpr double kWheelRadiusM = 0.374;  // rear tyre
inline constexpr double kMaxSteerRad = 0.5;

}  // namespace parallax::car
