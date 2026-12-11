// The enlargement used by the second look. Own header: stereo_geom.hpp is included nearly everywhere.
#pragma once

#include <opencv2/core.hpp>

namespace parallax {

// Twice as large in both directions, bilinear in exact integers (same arithmetic as the Python zoom2x). CV_8U or
// CV_8UC2.
cv::Mat zoom2x(const cv::Mat& src);

}  // namespace parallax
