// Three frames of a picture with a network mask: prints where the points came from and the last fit, for
// tests/test_lane_mask.py.
#include <cstdio>
#include <opencv2/imgcodecs.hpp>

#include "parallax_car/lane_geom.hpp"

int main(int, char** argv) {
  using namespace parallax;
  const cv::Mat grey = cv::imread(argv[1], cv::IMREAD_GRAYSCALE), mask = cv::imread(argv[2], cv::IMREAD_GRAYSCALE);
  LaneTracker tracker(284.109, 284.109, 320.0, 176.0, 1.70, 1.72, 0.0);
  std::optional<LaneFit> fit;
  for (int i = 0; i < 3; ++i) fit = tracker.update(grey, mask);
  if (!fit) return 1;
  std::printf("%s %.4f %.4f %.4f %.4f\n", tracker.from_network() ? "network" : "paint", (*fit)[0], (*fit)[1], (*fit)[2],
              (*fit)[3]);
  return 0;
}
