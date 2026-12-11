// A tracker holding a prior held 1.2 m to the side looks at a frame of a lane the car stands 1.5 m off in: prints each
// answer, for tests/test_lane_geom.py.
#include <cstdio>
#include <opencv2/imgcodecs.hpp>

#include "parallax_car/lane_geom.hpp"

int main(int, char** argv) {
  using namespace parallax;
  const cv::Mat frame = cv::imread(argv[1], cv::IMREAD_GRAYSCALE);
  LaneTracker tracker(284.109, 284.109, 320.0, 176.0, 1.70, 1.72, 0.0);
  tracker.set_prior({0.3, 0.0, 0.0, kLaneWidthM / 2});
  for (int i = 0; i < 10; ++i) {
    if (const auto fit = tracker.update(frame))
      std::printf("%.4f %.4f %.4f %.4f\n", (*fit)[0], (*fit)[1], (*fit)[2], (*fit)[3]);
    else std::printf("none\n");
  }
  return 0;
}
