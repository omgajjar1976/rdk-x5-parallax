// Prints the lit lamps find_lamps() and head_colour() read in the pictures given, for tests/test_lamps.py.
#include <cstdio>
#include <opencv2/imgcodecs.hpp>

#include "parallax_car/junction_vision.hpp"

int main(int argc, char** argv) {
  using namespace parallax;
  for (int i = 1; i < argc; ++i) {
    const cv::Mat image = cv::imread(argv[i], cv::IMREAD_COLOR);
    const double horizon = image.rows > 60 ? 30.0 : -1.0;  // the tall pictures are the ones with a horizon row
    const float box[4] = {24, 15, 36, 45};
    std::printf("%d", head_colour(image, box));
    for (const LampBlob& b : find_lamps(image, horizon))
      std::printf(" %d,%d,%d,%d,%d,%.3f", b.x, b.y, b.w, b.h, b.colour, b.score);
    std::printf(" | %d\n", read_region(image, 42, 39, 12, 30));
  }
  return 0;
}
