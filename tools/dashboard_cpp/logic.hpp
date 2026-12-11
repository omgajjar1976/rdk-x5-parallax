// Pure helpers of the C++ dashboard (no ROS, no window), the same sums as tests/dash_reference.py.
// tests/test_dash_cpp.py compares the two on generated cases.
#pragma once
#include <QByteArray>
#include <QFile>
#include <QString>
#include <QXmlStreamReader>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <string>
#include <vector>

namespace logic {

constexpr double CAM_FORWARD_M = 1.72, CAM_LEFT_M = 0.04, CAM_HEIGHT_M = 1.70, REAR_BUMPER_M = 1.04;
constexpr double X_MIN = 7.0, X_MAX = 25.0, X_STEP = 0.25, Y_MAX = 10.0, Y_STEP = 0.05, MARK_M = 0.6;
constexpr int CONTRAST = 40;

struct Pt { double x, y; };
struct Actor { std::string id; double x, y; };
struct Row { double t = 0, x = 0, y = 0, yaw = 0; std::vector<Actor> actors; };
struct Truth { std::string id; double d; };

// Actor of a gt row -> x forward from the camera, y left.
inline Pt actorInCar(const Row& g, const Actor& a) {
    const double dx = a.x - g.x, dy = a.y - g.y, c = std::cos(g.yaw), s = std::sin(g.yaw);
    return {c * dx + s * dy - CAM_FORWARD_M, -s * dx + c * dy};
}

// Which actor the box (corners) shows: ahead, bearing inside the box, closest to the measured z and within 3 m or 30 %.
inline std::optional<Truth> matchTruth(const Row& g, const double box[4], double z, double fx, double cx) {
    std::optional<Truth> best;
    double bestKey = 0;
    for (const Actor& a : g.actors) {
        const Pt p = actorInCar(g, a);
        if (p.x < 1.0) continue;
        const double u = cx - fx * p.y / p.x, slack = 0.15 * (box[2] - box[0]);
        if (!(box[0] - slack <= u && u <= box[2] + slack)) continue;
        const double d = a.id.rfind("HIL_PED", 0) == 0 ? p.x : p.x - REAR_BUMPER_M;
        if (z == z && std::abs(d - z) > std::max(3.0, 0.3 * z)) continue;
        const double key = z == z ? std::abs(d - z) : d;
        if (!best || key < bestKey) { best = Truth{a.id, d}; bestKey = key; }
    }
    return best;
}

// The planner's own-bonnet rectangle (src/planner_logic.py BONNET); box here as corners.
inline bool isBonnet(const double box[4]) {
    const double bx = 92, by = 287, bw = 478, bh = 65;
    const double w = std::max(0.0, std::min(box[2], bx + bw) - std::max(box[0], bx));
    const double h = std::max(0.0, std::min(box[3], by + bh) - std::max(box[1], by));
    return box[1] >= by - 10 && w * h > 0.5 * bw * bh;
}

// numpy's default (linear) percentile, q in 0..100.
inline double percentile(std::vector<double> v, double q) {
    std::sort(v.begin(), v.end());
    const double i = q / 100.0 * (v.size() - 1);
    const size_t a = static_cast<size_t>(i), b = std::min(a + 1, v.size() - 1);
    return v[a] + (v[b] - v[a]) * (i - a);
}

// Top of a chart's y axis and the grid step: fits the data, a lone spike (above the 98th percentile) is clipped.
inline std::pair<double, double> axis(const std::vector<double>& seen, double floor) {
    double top = std::max(floor, seen.empty() ? 0.0 : percentile(seen, 98)) * 1.15, step = 5000;
    for (double s : {1., 2., 5., 10., 25., 50., 100., 250., 500., 1000., 5000.})
        if (top / s <= 4) { step = s; break; }
    return {step * std::ceil(top / step), step};
}

inline double centreY(const double fit[4], double x) { return fit[0] + fit[1] * x + fit[2] * x * x; }

struct TopView {
    cv::Mat mapU, mapV;
    TopView(double fx, double fy, double cx, double cy) {
        const int rows = static_cast<int>(std::ceil((X_MAX - X_MIN + 1e-6) / X_STEP));
        const int cols = static_cast<int>(std::ceil((2 * Y_MAX + 1e-6) / Y_STEP));
        mapU.create(rows, cols, CV_32F);
        mapV.create(rows, cols, CV_32F);
        for (int r = 0; r < rows; ++r) {
            const double z = X_MIN + r * X_STEP - CAM_FORWARD_M;
            for (int c = 0; c < cols; ++c) {
                mapU.at<float>(r, c) = static_cast<float>(cx - fx * (Y_MAX - c * Y_STEP - CAM_LEFT_M) / z);
                mapV.at<float>(r, c) = static_cast<float>(cy + fy * CAM_HEIGHT_M / z);
            }
        }
    }
    // The road from above, FAR at the top.
    cv::Mat down(const cv::Mat& grey) const {
        cv::Mat top;
        cv::remap(grey, top, mapU, mapV, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
        cv::flip(top, top, 0);
        return top;
    }
    static cv::Mat ridge(const cv::Mat& top) {
        cv::Mat out;
        const cv::Mat kernel = cv::Mat::ones(1, static_cast<int>(MARK_M / Y_STEP) | 1, CV_8U);
        cv::morphologyEx(top, out, cv::MORPH_TOPHAT, kernel);
        return out;
    }
};

// True lane centre ahead of the car, in the frame of the lane fit (x forward from the rear axle).
inline std::vector<Pt> pathInCar(const std::vector<Pt>& path, const Row& g) {
    std::vector<Pt> out;
    if (path.empty()) return out;
    size_t best = 0;
    double bd = 1e300;
    for (size_t i = 0; i < path.size(); ++i) {
        const double d = std::hypot(path[i].x - g.x, path[i].y - g.y);
        if (d < bd) { bd = d; best = i; }
    }
    const double c = std::cos(g.yaw), s = std::sin(g.yaw);
    for (size_t i = best; i < std::min(path.size(), best + 320); ++i) {
        const double dx = path[i].x - g.x, dy = path[i].y - g.y;
        out.push_back({c * dx + s * dy, -s * dx + c * dy});
    }
    return out;
}

// The city test route's true lane centre from the SUMO net, a point every 0.1 m (sim/scenarios/lane_score.route_path).
inline std::vector<Pt> routePath(const QString& netFile) {
    QFile f(netFile);
    if (!f.open(QIODevice::ReadOnly)) return {};
    QXmlStreamReader x(&f);
    double ox = 0, oy = 0;
    std::map<QString, std::vector<Pt>> shapes;
    std::map<std::pair<QString, QString>, QString> via;
    while (!x.atEnd()) {
        if (x.readNext() != QXmlStreamReader::StartElement) continue;
        const auto a = x.attributes();
        if (x.name() == QLatin1String("location")) {
            const auto v = a.value("netOffset").toString().split(',');
            if (v.size() == 2) { ox = v[0].toDouble(); oy = v[1].toDouble(); }
        } else if (x.name() == QLatin1String("lane")) {
            auto& p = shapes[a.value("id").toString()];
            for (const QString& s : a.value("shape").toString().split(' ', Qt::SkipEmptyParts)) {
                const auto v = s.split(',');
                p.push_back({v[0].toDouble(), v[1].toDouble()});
            }
        } else if (x.name() == QLatin1String("connection") && a.value("fromLane") == QLatin1String("1") && a.value("toLane") == QLatin1String("1")) {
            via[{a.value("from").toString(), a.value("to").toString()}] = a.value("via").toString();
        }
    }
    const std::vector<QString> loop = {"1", "-2", "3", "-4", "-5", "-6", "-7", "-0", "1"};
    std::vector<Pt> out;
    auto add = [&](const QString& id) {
        auto it = shapes.find(id);
        if (it == shapes.end() || it->second.size() < 2) return false;
        std::vector<Pt> p = it->second;
        for (Pt& q : p) { q.x -= ox; q.y -= oy; }
        std::vector<double> d{0};
        for (size_t i = 1; i < p.size(); ++i) d.push_back(d.back() + std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y));
        size_t seg = 1;
        auto at = [&](double s) {
            while (seg + 1 < p.size() && d[seg] < s) ++seg;
            const double len = d[seg] - d[seg - 1], k = len > 0 ? std::min(1.0, std::max(0.0, (s - d[seg - 1]) / len)) : 0;
            out.push_back({p[seg - 1].x + k * (p[seg].x - p[seg - 1].x), p[seg - 1].y + k * (p[seg].y - p[seg - 1].y)});
        };
        const int n = static_cast<int>(std::ceil(d.back() / 0.1));
        for (int i = 0; i < n; ++i) at(i * 0.1);
        at(d.back());
        return true;
    };
    for (size_t i = 0; i + 1 < loop.size(); ++i)
        if (!add(loop[i] + "_1") || !add(via[{loop[i], loop[i + 1]}])) return {};
    return out;
}

// Python's json.dumps writes NaN and Infinity, which JSON parsers refuse.
inline QByteArray cleanJson(QByteArray b) {
    b.replace("-Infinity", "null");
    b.replace("Infinity", "null");
    b.replace("NaN", "null");
    return b;
}

// `xwd` output (4 bytes per pixel, little-endian) -> BGR image, empty for anything else.
inline cv::Mat parseXwd(const QByteArray& data) {
    if (data.size() < 100) return {};
    uint32_t h[25];
    for (int i = 0; i < 25; ++i) {
        const auto* p = reinterpret_cast<const unsigned char*>(data.constData()) + 4 * i;
        h[i] = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
    }
    const uint32_t size = h[0], w = h[4], ht = h[5], order = h[7], bpp = h[11], bpl = h[12], ncolors = h[19];
    const uint64_t off = uint64_t(size) + 12ull * ncolors;
    if (order != 0 || w == 0 || ht == 0 || w > 16384 || ht > 16384 || bpl < 4ull * w || (bpp != 24 && bpp != 32) ||
        uint64_t(data.size()) < off + uint64_t(bpl) * ht)
        return {};
    cv::Mat bgra(ht, w, CV_8UC4, const_cast<char*>(data.constData()) + off, bpl), bgr;
    cv::cvtColor(bgra, bgr, cv::COLOR_BGRA2BGR);
    return bgr;
}

}  // namespace logic
