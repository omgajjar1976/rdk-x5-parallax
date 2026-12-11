// What the left camera shows at a junction: stop line, traffic light heads, the straight lane ahead. No ROS.
#pragma once

#include <array>
#include <opencv2/core.hpp>
#include <optional>
#include <vector>

#include "parallax_car/lane_geom.hpp"

namespace parallax {

enum LampColour { kNoLamp = 0, kRed = 1, kAmber = 2, kGreen = 3 };
const char* lamp_name(int colour);

class StopLine {
 public:
  StopLine(double fx, double fy, double cx, double cy);
  // Distance (m, from the rear axle) of the nearest paint across our lane, or nothing.
  std::optional<double> find(const cv::Mat& grey, const std::optional<LaneFit>& fit) const;

 private:
  double fx_, fy_, cx_, cy_;
  std::vector<double> xs_, offs_;
  cv::Mat kernel_;
};

// The pixels to read for a traffic-light box (x0, y0, x1, y1) of a BGR image.
cv::Mat lamp_crop(const cv::Mat& bgr, const float box[4]);
// The lit lamp in a traffic-light box.
int lamp_colour(const cv::Mat& bgr);

// A lit signal lamp found by its own look, whatever the detector says: a compact, saturated, bright blob of a lamp's
// hue with a dark housing around it. A red wall, the sky, blue glass or a car's tail light (no housing) are not. score:
// how well it fills its box and how dark the ring is.
struct LampBlob {
  int x, y, w, h, colour;
  double score;
};
// horizon: the picture row of the camera's own height (a signal's lamps hang above it, road paint does not); negative:
// the whole picture.
std::vector<LampBlob> find_lamps(const cv::Mat& bgr, double horizon = -1.0);
// The lit lamp in the region where the map says one of our heads is (centre u, v and size w x h in pixels), read
// directly at 3x: a lit lamp that is one clear blob in its dark housing gives its colour (two colours: the larger
// blob); none, the pixel count. 0: nothing lit.
int read_region(const cv::Mat& bgr, double u, double v, double w, double h);
// The lit lamp of an arrow head by where it is among its lamps (red, amber, green from the left), for when its colour
// is lost. 0: unclear.
int lit_lamp_position(const cv::Mat& bgr);
// The lit lamp of a detected traffic light: the blob finder first, the pixel count of the box where it finds none.
int head_colour(const cv::Mat& bgr, const float box[4]);

struct Head {
  std::array<int, 4> box;  // x, y, w, h
  int colour;
};
// Colour of the overhead head for going straight: it can take a state away, never give one.
int overhead_colour(const std::vector<Head>& heads, double centre_x);
// The state for driving straight, 0 = not known.
int straight_signal(const std::vector<Head>& heads, double centre_x);

using ArmFit = std::array<double, 3>;  // centre y(x) = a + b x, lines at +/- half

// One straight lane through the paint ahead, looked for while waiting at a line.
class ArmLine {
 public:
  ArmLine(double fx, double fy, double cx, double cy);
  std::optional<ArmFit> find(const cv::Mat& grey) const;

 private:
  struct Best {
    int score;
    double a, b, half;
  };
  std::optional<Best> best_of(const std::vector<int>& row, const std::vector<double>& x, const std::vector<double>& y,
                              const std::vector<double>& slopes) const;

  std::vector<double> xs_, ys_, slopes_, halves_;
  cv::Mat map_u_, map_v_, kernel_;
};

}  // namespace parallax
