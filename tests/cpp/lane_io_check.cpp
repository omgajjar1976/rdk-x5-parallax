// Reads y, uv and the two score layouts from a folder; writes the shrunk frame and both masks, for
// tests/test_lane_io.py.
#include <fstream>
#include <string>
#include <vector>

#include "parallax_car/perception.hpp"

template <class T>
static std::vector<T> read(const std::string& path, size_t n) {
  std::vector<T> v(n);
  std::ifstream(path, std::ios::binary).read(reinterpret_cast<char*>(v.data()), n * sizeof(T));
  return v;
}

static void write(const std::string& path, const cv::Mat& m) {
  std::ofstream f(path, std::ios::binary);
  for (int r = 0; r < m.rows; ++r) f.write(reinterpret_cast<const char*>(m.ptr(r)), m.cols * m.elemSize());
}

int main(int, char** argv) {
  using namespace parallax;
  const std::string d = std::string(argv[1]) + "/";
  auto y = read<uint8_t>(d + "y", 352 * 640);
  auto uv = read<uint8_t>(d + "uv", 176 * 320 * 2);
  write(d + "small", nv12_resized(cv::Mat(352, 640, CV_8U, y.data()), cv::Mat(176, 320, CV_8UC2, uv.data()), 176, 320));
  const auto planar = read<float>(d + "planar", 2 * 176 * 320);
  write(d + "mask_planar", lines_mask(planar.data(), planar.data() + 176 * 320, 176, 320, 320, 1, cv::Size(640, 352)));
  const auto mixed = read<float>(d + "interleaved", 2 * 176 * 320);
  write(d + "mask_interleaved", lines_mask(mixed.data(), mixed.data() + 1, 176, 320, 640, 2, cv::Size(640, 352)));
  return 0;
}
