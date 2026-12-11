// Small numeric helpers that give the same results as the Python (numpy) code the car was developed with.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace parallax {

// Python's round(x, digits): correct rounding of the binary value, halves to even.
inline double round_to(double x, int digits) {
  char text[64];
  std::snprintf(text, sizeof text, "%.*f", digits, x);
  return std::strtod(text, nullptr);
}

// numpy.arange(start, stop, step)
inline std::vector<double> arange(double start, double stop, double step) {
  const auto n = static_cast<size_t>(std::max(0.0, std::ceil((stop - start) / step)));
  const double delta = (start + step) - start;
  std::vector<double> v(n);
  for (size_t i = 0; i < n; ++i) v[i] = start + static_cast<double>(i) * delta;
  return v;
}

// numpy.percentile (linear), q in [0, 100]; v must be sorted and not empty.
template <typename T>
double percentile_sorted(const std::vector<T>& v, double q) {
  const double i = q / 100.0 * static_cast<double>(v.size() - 1);
  const auto a = static_cast<size_t>(i);
  const size_t b = std::min(a + 1, v.size() - 1);
  return v[a] + (static_cast<double>(v[b]) - v[a]) * (i - static_cast<double>(a));
}

// The median of a sorted, non-empty list: the mean of the two middle values.
inline double median_sorted(const std::vector<double>& v) { return (v[v.size() / 2] + v[(v.size() - 1) / 2]) / 2; }

inline std::vector<double> sorted(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  return v;
}

}  // namespace parallax
