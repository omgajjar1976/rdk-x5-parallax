// Parallax dashboard (C++, Qt + rclcpp): one window with everything a run shows.
// A laptop-side subscriber only. Keys: q quit | r record on/off | s screenshot | p freeze | f full screen.
// Recording is OFF unless asked for (--record or key r) and stops by itself after --max-record-min (default 5).
#include <QApplication>
#include <QCommandLineParser>
#include <QMouseEvent>
#include <QDateTime>
#include <QDir>
#include <QFontMetricsF>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QKeyEvent>
#include <QPainter>
#include <QPainterPath>
#include <QProcess>
#include <QRegularExpression>
#include <QTimer>
#include <QWidget>
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <ai_msgs/msg/perception_targets.hpp>
#include <atomic>
#include <chrono>
#include <deque>
#include <fstream>
#include <memory>
#include <mutex>
#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <thread>

#include "logic.hpp"
#include "map_view.hpp"
#include "ride_queue.hpp"

using logic::Pt;
using sensor_msgs::msg::Image;

namespace {

constexpr int W = 1920, H = 1080;
constexpr int kMapSmall = 250;  // the map's inset on the camera picture, px
constexpr double KEEP_S = 20.0;
const QColor BG("#0b0e13"), CARD("#141922"), CARD2("#1b212d"), LINE("#273040"), INK("#eef1f6"), DIM("#98a2b5"), FAINT("#5b6579"),
    ACC("#ff7a3d"), GREEN("#3ddc97"), RED("#ff5c6c"), AMBER("#ffc857"), BLUE("#5aa9ff"), VIOLET("#c792ff"), BLACK("#0b0e13");

double wall() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
double stampOf(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }
cv::Scalar bgr(const QColor& c) { return cv::Scalar(c.blue(), c.green(), c.red()); }

using Series = std::deque<std::pair<double, double>>;            // (wall time, value)
// kept by AGE: the charts show the last KEEP_S seconds, and a fast series (the speed, 50 Hz) held 400 samples = a third of them
void push(Series& s, double t, double v) {
    s.emplace_back(t, v);
    while (!s.empty() && t - s.front().first > KEEP_S + 2.0) s.pop_front();
}

struct Det {
    QString name;
    double box[4];                                                // corners
    double z = NAN;
    bool hasTruth = false;
    double truth = 0;
};

struct Perf { double t, unpack, yolo, stereo, total; };

// Everything the window is drawn from. Images are never changed after they are stored, so copies of this are cheap.
struct Data {
    std::deque<std::pair<double, cv::Mat>> frames;               // image stamp -> left BGR
    cv::Mat right, depth, webots;
    std::deque<std::pair<double, cv::Mat>> masks;                // image stamp -> the network's lane lines (half size)
    std::vector<cv::Point3f> cloud;                              // front LiDAR, car frame (x forward from the rear axle)
    bool haveK = false;
    double fx = 0, cx = 0, cy = 0;
    double detStamp = -1;
    std::vector<Det> dets;
    std::deque<std::pair<double, std::array<double, 4>>> lanes;  // (stamp, fit)
    QJsonObject state, traffic;
    bool haveCmd = false, estop = false;
    double cmdSpeed = 0, speed = 0, simT = 0;
    std::deque<Perf> perf;
    Series delay, spd, cmdspd, clock;                            // clock: (wall, sim time)
    std::deque<logic::Row> gt;
    std::deque<std::pair<double, double>> errs;                  // (true distance, measured - true)
};

const logic::Row* nearestRow(const std::deque<logic::Row>& rows, double t) {
    const logic::Row* best = nullptr;
    const size_t from = rows.size() > 200 ? rows.size() - 200 : 0;
    for (size_t i = from; i < rows.size(); ++i)
        if (!best || std::abs(rows[i].t - t) < std::abs(best->t - t)) best = &rows[i];
    return best;
}

class Feed : public rclcpp::Node {
public:
    std::mutex m;
    Data d;

    void send_destination(const QString& road, double offset) {
        std_msgs::msg::String out;
        out.data = QString("%1,%2").arg(road).arg(offset, 0, 'f', 1).toStdString();
        destination->publish(out);
        fprintf(stderr, "dashboard: new destination %s\n", out.data.c_str());
    }

    Feed() : Node("parallax_dashboard") {
        const auto sensor = rclcpp::SensorDataQoS();
        sub<rosgraph_msgs::msg::Clock>("/clock", 10, [this](const rosgraph_msgs::msg::Clock& c) {
            d.simT = stampOf(c.clock);
            d.clock.emplace_back(wall(), d.simT);
            if (d.clock.size() > 200) d.clock.pop_front();
        });
        sub<Image>("/hil/stereo/nv12/image_raw", sensor, [this](const Image& i) {
            if (i.data.size() < size_t(i.width) * i.height * 3 / 2) return;
            const cv::Mat yuv(i.height * 3 / 2, i.width, CV_8UC1, const_cast<uint8_t*>(i.data.data()));
            cv::Mat both;
            cv::cvtColor(yuv, both, cv::COLOR_YUV2BGR_NV12);
            d.right = both.rowRange(i.height / 2, i.height).clone();
            keep(stampOf(i.header.stamp), both.rowRange(0, i.height / 2).clone());
        });
        sub<Image>("/hil/stereo/left/image_raw", sensor, [this](const Image& i) {     // only when no NV12 pair is arriving
            if (wall() - lastImage <= 1.0 || i.step < i.width * 3 || i.data.size() < size_t(i.step) * i.height) return;
            keep(stampOf(i.header.stamp), cv::Mat(i.height, i.width, CV_8UC3, const_cast<uint8_t*>(i.data.data()), i.step).clone());
        });
        sub<sensor_msgs::msg::CameraInfo>("/hil/stereo/left/camera_info", sensor, [this](const sensor_msgs::msg::CameraInfo& c) {
            d.haveK = true; d.fx = c.k[0]; d.cx = c.k[2]; d.cy = c.k[5];
        });
        sub<sensor_msgs::msg::PointCloud2>("/hil/lidar/points", sensor, [this](const sensor_msgs::msg::PointCloud2& m) {
            if (m.point_step < 12 || m.data.size() < size_t(m.width) * m.point_step) return;
            d.cloud.resize(m.width);
            for (size_t i = 0; i < m.width; ++i) std::memcpy(&d.cloud[i], m.data.data() + i * m.point_step, 12);
        });
        sub<Image>("/hil/ground_truth/depth", sensor, [this](const Image& i) {
            if (i.data.size() < size_t(i.width) * i.height * 4) return;
            d.depth = cv::Mat(i.height, i.width, CV_32FC1, const_cast<uint8_t*>(i.data.data())).clone();
        });
        sub<ai_msgs::msg::PerceptionTargets>("/stereo_yolo/detections", 10, [this](const ai_msgs::msg::PerceptionTargets& msg) { onDets(msg); });
        sub<std_msgs::msg::String>("/stereo_yolo/lane", 10, [this](const std_msgs::msg::String& s) {
            const QJsonObject o = json(s.data);
            const QJsonArray f = o["fit"].toArray();
            if (f.size() != 4) return;
            d.lanes.push_back({o["stamp"].toDouble(), {f[0].toDouble(), f[1].toDouble(), f[2].toDouble(), f[3].toDouble()}});
            if (d.lanes.size() > 60) d.lanes.pop_front();
        });
        sub<Image>("/stereo_yolo/lane_mask", 2, [this](const Image& i) {
            if (i.step < i.width || i.data.size() < size_t(i.step) * i.height) return;
            d.masks.emplace_back(stampOf(i.header.stamp), cv::Mat(i.height, i.width, CV_8UC1, const_cast<uint8_t*>(i.data.data()), i.step).clone());
            if (d.masks.size() > 30) d.masks.pop_front();
        });
        sub<std_msgs::msg::String>("/stereo_yolo/perf", 10, [this](const std_msgs::msg::String& s) {
            const QJsonObject o = json(s.data);
            d.perf.push_back({wall(), o["unpack_ms"].toDouble(), o["yolo_ms"].toDouble(), o["stereo_ms"].toDouble(), o["total_ms"].toDouble()});
            while (!d.perf.empty() && wall() - d.perf.front().t > KEEP_S + 2.0) d.perf.pop_front();
        });
        destination = create_publisher<std_msgs::msg::String>("/v2x/destination", 10);
        sub<std_msgs::msg::String>("/v2x/traffic", 1, [this](const std_msgs::msg::String& s) { d.traffic = json(s.data); });
        sub<std_msgs::msg::String>("/hil/planner/state", 10, [this](const std_msgs::msg::String& s) { d.state = json(s.data); });
        sub<ackermann_msgs::msg::AckermannDriveStamped>("/hil/cmd_drive", 1, [this](const ackermann_msgs::msg::AckermannDriveStamped& c) {
            d.haveCmd = true;
            d.cmdSpeed = c.drive.speed;
            push(d.delay, wall(), 1e3 * (d.simT - stampOf(c.header.stamp)));
            push(d.cmdspd, wall(), c.drive.speed);
        });
        sub<std_msgs::msg::Float32>("/hil/ego/speed", 10, [this](const std_msgs::msg::Float32& f) { d.speed = f.data; push(d.spd, wall(), f.data); });
        // as the safety node: true latches (false does not release), only the reset topic clears it
        sub<std_msgs::msg::Bool>("/hil/estop", 10, [this](const std_msgs::msg::Bool& b) { d.estop = d.estop || b.data; });
        sub<std_msgs::msg::Empty>("/hil/estop_reset", 10, [this](const std_msgs::msg::Empty&) { d.estop = false; });
    }

private:
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr destination;
    double lastImage = 0;

    template <class T, class F>
    void sub(const char* topic, const rclcpp::QoS& qos, F f) {
        subs.push_back(create_subscription<T>(topic, qos, [this, f](const typename T::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(m);
            f(*msg);
        }));
    }
    static QJsonObject json(const std::string& s) { return QJsonDocument::fromJson(logic::cleanJson(QByteArray::fromStdString(s))).object(); }
    void keep(double stamp, const cv::Mat& image) {
        lastImage = wall();
        d.frames.emplace_back(stamp, image);
        if (d.frames.size() > 30) d.frames.pop_front();
    }
    void onDets(const ai_msgs::msg::PerceptionTargets& msg) {
        const double stamp = stampOf(msg.header.stamp);
        std::vector<Det> out;
        const logic::Row* g = d.haveK ? nearestRow(d.gt, stamp) : nullptr;
        for (const auto& t : msg.targets) {
            if (t.rois.empty()) continue;
            const auto& r = t.rois[0].rect;
            Det det{QString::fromStdString(t.type),
                    {double(r.x_offset), double(r.y_offset), double(r.x_offset + r.width), double(r.y_offset + r.height)}};
            for (const auto& a : t.attributes)
                if (a.type == "distance_m") det.z = a.value;
            if (g && std::abs(g->t - stamp) < 0.15) {
                if (const auto tr = logic::matchTruth(*g, det.box, det.z, d.fx, d.cx)) {
                    det.hasTruth = true;
                    det.truth = tr->d;
                    if (det.z == det.z) {
                        d.errs.emplace_back(tr->d, det.z - tr->d);
                        if (d.errs.size() > 500) d.errs.pop_front();
                    }
                }
            }
            out.push_back(det);
        }
        d.detStamp = stamp;
        d.dets = std::move(out);
    }
};

// ---- the look: cards, tiles, charts and text
struct Draw {
    QPainter& p;
    static QFont font(int size, char weight = 'r') {
        QFont f("Roboto");
        f.setPixelSize(size);
        f.setWeight(weight == 'b' ? QFont::Bold : weight == 'm' ? QFont::Medium : QFont::Normal);
        return f;
    }
    static double width(const QString& s, int size, char weight = 'r') { return QFontMetricsF(font(size, weight)).horizontalAdvance(s); }
    static QString fit(const QString& s, int size, char weight, double maxW) { return QFontMetricsF(font(size, weight)).elidedText(s, Qt::ElideRight, int(maxW)); }
    // a small label in capitals with air between the letters
    void label(double x, double y, const QString& s, int size, const QColor& c, const char* anchor = "ls") {
        spacing = 1.1;
        text(x, y, s.toUpper(), size, c, 'm', anchor);
        spacing = 0;
    }
    // anchor: first letter l/m/r (horizontal), second s/m (baseline / middle), as in Pillow
    double spacing = 0;  // letter spacing in px for the next text() calls (small caps labels)
    void text(double x, double y, const QString& s, int size = 15, const QColor& c = INK, char weight = 'r', const char* anchor = "ls") {
        QFont f = font(size, weight);
        if (spacing != 0) f.setLetterSpacing(QFont::AbsoluteSpacing, spacing);
        const QFontMetricsF fm(f);
        if (anchor[0] == 'r') x -= fm.horizontalAdvance(s);
        if (anchor[0] == 'm') x -= fm.horizontalAdvance(s) / 2;
        if (anchor[1] == 'm') y += (fm.ascent() - fm.descent()) / 2;
        p.setFont(f);
        p.setPen(c);
        p.drawText(QPointF(x, y), s);
    }
    void rect(double x, double y, double w, double h, const QColor& c, double r = 10) {
        p.setPen(Qt::NoPen);
        p.setBrush(c);
        r = std::max(0.0, std::min({r, w / 2, h / 2}));
        p.drawRoundedRect(QRectF(x, y, w, h), r, r);
    }
    double pill(double x, double y, const QString& s, const QColor& c, int size = 15, int h = 28) {
        const double w = std::floor(width(s, size, 'b')) + 24;
        rect(x, y - h / 2, w, h, c, h / 2);
        text(x + w / 2, y, s, size, BLACK, 'b', "mm");
        return w;
    }
    // a panel: a soft vertical gradient, a hairline edge, and a small orange tab beside its title
    void panel(double x, double y, double w, double h, double radius = 14) {
        QLinearGradient g(x, y, x, y + h);
        g.setColorAt(0, QColor(25, 32, 44));
        g.setColorAt(1, QColor(17, 22, 31));
        p.setPen(QPen(QColor(255, 255, 255, 20), 1));
        p.setBrush(g);
        p.drawRoundedRect(QRectF(x + 0.5, y + 0.5, w - 1, h - 1), radius, radius);
    }
    QRect card(int x, int y, int w, int h, const QString& title, const QString& note = "", const QColor& noteColor = DIM) {
        panel(x, y, w, h);
        QLinearGradient tab(x + 14, y + 10, x + 14, y + 28);
        tab.setColorAt(0, ACC);
        tab.setColorAt(1, QColor(255, 176, 96));
        p.setPen(Qt::NoPen);
        p.setBrush(tab);
        p.drawRoundedRect(QRectF(x + 14, y + 11, 4, 16), 2, 2);
        label(x + 26, y + 24, title, 12, INK);
        if (!note.isEmpty()) text(x + w - 14, y + 24, fit(note, 12, 'r', w * 0.62), 12, noteColor, 'r', "rs");
        return QRect(x + 10, y + 36, w - 20, h - 46);
    }
    // the last seconds of a series as a small line with its area, for the KPI tiles
    void spark(double x, double y, double w, double h, const Series& series, double now, const QColor& col) {
        std::vector<std::pair<double, double>> pts;
        double top = 1e-9;
        for (const auto& [t, v] : series)
            if (now - t >= 0 && now - t <= KEEP_S) pts.emplace_back(t, v), top = std::max(top, v);
        if (pts.size() < 3) return;
        QPolygonF poly;
        for (const auto& [t, v] : pts) poly << QPointF(x + w - w * (now - t) / KEEP_S, y + h - h * std::clamp(v / (top * 1.1), 0.0, 1.0));
        QPolygonF area = poly;
        area << QPointF(poly.last().x(), y + h) << QPointF(poly.first().x(), y + h);
        QColor shade = col;
        shade.setAlpha(36);
        p.setPen(Qt::NoPen);
        p.setBrush(shade);
        p.drawPolygon(area);
        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(col, 1.8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.drawPolyline(poly);
    }
    // Fit the image into the box, aspect kept. It is resized to the screen's own pixels first (cheap and sharp).
    // -> the logical rectangle it covers; `scale` = logical pixels per image pixel.
    QRectF image(const cv::Mat& img, const QRect& box, double* scale = nullptr, const QString& empty = "waiting") {
        rect(box.x(), box.y(), box.width(), box.height(), BLACK, 6);
        if (img.empty()) {
            text(box.x() + box.width() / 2.0, box.y() + box.height() / 2.0, empty, 14, FAINT, 'r', "mm");
            return {};
        }
        const double s = std::min(double(box.width()) / img.cols, double(box.height()) / img.rows);
        const int w = int(img.cols * s), h = int(img.rows * s);
        const QRectF to(box.x() + (box.width() - w) / 2, box.y() + (box.height() - h) / 2, w, h);
        const QRect device = p.transform().mapRect(to).toRect();
        cv::Mat small;
        cv::resize(img, small, cv::Size(std::max(1, device.width()), std::max(1, device.height())), 0, 0,
                   device.width() < img.cols ? cv::INTER_AREA : cv::INTER_LINEAR);
        const QImage q(small.data, small.cols, small.rows, int(small.step), QImage::Format_BGR888);
        p.save();
        p.resetTransform();
        p.drawImage(device.topLeft(), q);
        p.restore();
        if (scale) *scale = s;
        return to;
    }
    void tile(int x, int y, int w, int h, const QString& name, const QString& value, const QString& unit, const QString& sub, const QColor& c,
              const Series* trend = nullptr, double now = 0) {
        panel(x, y, w, h);
        label(x + 18, y + 25, name, 11, DIM);
        text(x + 18, y + 66, value, 40, c, 'b');
        if (!unit.isEmpty()) text(x + 24 + width(value, 40, 'b'), y + 66, unit, 16, DIM, 'm');
        text(x + w - 16, y + 25, fit(sub, 12, 'r', w * 0.5), 12, FAINT, 'r', "rs");
        if (trend) spark(x + w - 118, y + 38, 102, 36, *trend, now, c == INK ? ACC : c);
    }
    struct Line { QString label; QColor color; Series pts; };
    void chart(int x, int y, int w, int h, const std::vector<Line>& lines, double now, double floor) {
        std::vector<double> seen;
        for (const auto& l : lines)
            for (const auto& [t, v] : l.pts)
                if (now - t <= KEEP_S) seen.push_back(v);
        const auto [top, step] = logic::axis(seen, floor);
        double lx = x;
        for (const auto& l : lines) {
            rect(lx, y + 4, 10, 10, l.color, 3);
            const QString label = l.pts.empty() ? l.label : QString("%1 %2").arg(l.label).arg(l.pts.back().second, 0, 'f', 0);
            text(lx + 15, y + 13, label, 13, DIM, 'm');
            lx += 30 + width(label, 13, 'm');
        }
        const double px0 = x + 34, py0 = y + 24, py1 = y + h - 4;
        for (int k = 0; k * step <= top + 1e-9; ++k) {
            const double gy = int(py1 - (py1 - py0) * k * step / top) + 0.5;
            p.setPen(QPen(LINE, 1));
            p.drawLine(QPointF(px0, gy), QPointF(x + w, gy));
            text(px0 - 8, gy, QString::number(k * step), 11, FAINT, 'r', "rm");
        }
        for (size_t i = 0; i < lines.size(); ++i) {
            QPolygonF poly;
            for (const auto& [t, v] : lines[i].pts)
                if (now - t >= 0 && now - t <= KEEP_S)
                    poly << QPointF(x + w - (x + w - px0) * (now - t) / KEEP_S, py1 - (py1 - py0) * std::clamp(v, 0.0, top) / top);
            if (poly.size() < 2) continue;
            if (i == 0) {
                QPolygonF area = poly;
                area << QPointF(poly.last().x(), py1) << QPointF(poly.first().x(), py1);
                QColor shade = lines[i].color;
                shade.setAlphaF(0.18);
                p.setPen(Qt::NoPen);
                p.setBrush(shade);
                p.drawPolygon(area);
            }
            p.setPen(QPen(lines[i].color, 2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            p.drawPolyline(poly);
        }
    }
};

class Window : public QWidget {
public:
    struct Options { QString gt, out, net, map; bool record = false, webots = false; double maxRecordMin = 5, hz = 12; };

    Window(std::shared_ptr<Feed> feed, const Options& options) : feed(std::move(feed)), opt(options), wantRecord(options.record) {
        setWindowTitle("Parallax");
        if (!town.load(opt.map)) fprintf(stderr, "dashboard: no map (%s)\n", qPrintable(opt.map));
        resize(1600, 900);
        if (!opt.gt.isEmpty()) path = logic::routePath(opt.net);
        if (!opt.gt.isEmpty() && path.empty()) fprintf(stderr, "dashboard: no true lane (%s)\n", qPrintable(opt.net));
        auto* timer = new QTimer(this);
        connect(timer, &QTimer::timeout, this, [this] { tick(); });
        timer->start(int(1000 / opt.hz));
    }
    ~Window() override { stopRecording(); }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.fillRect(rect(), BG);
        const double s = std::min(width() / double(W), height() / double(H));
        p.translate(int((width() - W * s) / 2), int((height() - H * s) / 2));
        p.scale(s, s);
        const double t0 = wall();
        render(p, true);
        if (qEnvironmentVariableIsSet("DASH_TIMING")) {         // median draw time, printed every 100 frames
            drawMs.push_back(1e3 * (wall() - t0));
            if (drawMs.size() == 100) { fprintf(stderr, "dashboard: draw median %.1f ms\n", logic::percentile(drawMs, 50)); drawMs.clear(); }
        }
    }
    // a click: on the small map it opens the large one; on the large one it sends the road there as the new destination
    void mousePressEvent(QMouseEvent* e) override {
        const double s = std::min(width() / double(W), height() / double(H));
        const QPointF at((e->position().x() - int((width() - W * s) / 2)) / s, (e->position().y() - int((height() - H * s) / 2)) / s);
        if (!mapShown) return;
        if (!bigMap) {
            bigMap = smallArea.contains(at);
        } else if (largeArea.contains(at)) {
            pick(town.world(at, artArea(largeArea, true)), e->button() == Qt::RightButton);
        } else {
            bigMap = false;
        }
        update();
    }
    void keyPressEvent(QKeyEvent* e) override {
        if (e->key() == Qt::Key_M) bigMap = !bigMap;
        if (e->key() == Qt::Key_C) rides.clear();
        if (e->key() == Qt::Key_Q) close();
        if (e->key() == Qt::Key_F) isFullScreen() ? showNormal() : showFullScreen();
        if (e->key() == Qt::Key_P) frozen = !frozen;
        if (e->key() == Qt::Key_R) {
            if (video.isOpened()) { stopRecording(); wantRecord = false; }
            else wantRecord = true;
        }
        if (e->key() == Qt::Key_S && !snap.frames.empty()) {
            QDir().mkpath(opt.out);
            const QString file = opt.out + "/" + QDateTime::currentDateTime().toString("MMdd_HHmmss") + ".png";
            fullFrame().save(file);
            fprintf(stderr, "dashboard: screenshot %s\n", qPrintable(file));
        }
        update();
    }

private:
    TownMap town;
    RideQueue rides;
    std::deque<QPointF> trail;  // where the car has been, for the map
    double scriptStart = -1;
    size_t scriptNext = 0;
    bool bigMap = qEnvironmentVariableIsSet("DASH_MAP"), mapShown = false, picked = false;
    const QRectF smallArea{36, 216, kMapSmall, kMapSmall}, largeArea{480, 150, 960, 880};
    std::shared_ptr<Feed> feed;
    Options opt;
    Data snap;
    double snapT = 0;
    std::vector<Pt> path;
    std::unique_ptr<logic::TopView> top;
    cv::VideoWriter video;
    QString videoFile;
    double recordStart = 0, webotsNext = 0, webotsFound = -10;
    bool wantRecord = false, frozen = false;
    std::ifstream gtFile;
    std::string gtPartial;
    std::vector<double> drawMs;
    QProcess xwd;
    QString webotsId;
    cv::Mat webotsImage;

    void tick() {
        if (!rclcpp::ok()) { close(); return; }        // TERM or INT: the window closes and the mp4 is finished
        readTruth();
        if (opt.webots) captureWebots();
        if (!frozen) {
            std::lock_guard<std::mutex> lock(feed->m);
            feed->d.webots = webotsImage;
            snap = feed->d;
            snapT = wall();
        }
        scriptedClicks();
        if (const auto go = rides.next(arrived(), wall())) feed->send_destination(QString::fromStdString(go->first), go->second);
        if (wantRecord && !video.isOpened() && !frozen) startRecording();
        if (video.isOpened()) {
            if (wall() - recordStart > 60 * opt.maxRecordMin) { stopRecording(); wantRecord = false; }
            else {
                const QImage frame = fullFrame();       // the REC badge is for the screen only
                const cv::Mat m(frame.height(), frame.width(), CV_8UC3, const_cast<uchar*>(frame.constBits()), frame.bytesPerLine());
                video.write(m);
            }
        }
        update();
    }

    QImage fullFrame() {
        QImage img(W, H, QImage::Format_BGR888);
        img.fill(BG);
        QPainter p(&img);
        render(p, false);
        return img;
    }
    void startRecording() {
        QDir().mkpath(opt.out);
        videoFile = opt.out + "/" + QDateTime::currentDateTime().toString("MMdd_HHmmss") + ".mp4";
        video.open(videoFile.toStdString(), cv::VideoWriter::fourcc('m', 'p', '4', 'v'), opt.hz, cv::Size(W, H));
        if (!video.isOpened()) { fprintf(stderr, "dashboard: cannot record to %s\n", qPrintable(videoFile)); wantRecord = false; return; }
        recordStart = wall();
        fprintf(stderr, "dashboard: recording to %s (stops after %g min)\n", qPrintable(videoFile), opt.maxRecordMin);
    }
    void stopRecording() {
        if (!video.isOpened()) return;
        video.release();
        fprintf(stderr, "dashboard: recording saved to %s\n", qPrintable(videoFile));
    }

    void readTruth() {
        if (opt.gt.isEmpty()) return;
        if (!gtFile.is_open()) { gtFile.open(opt.gt.toStdString()); if (!gtFile.is_open()) return; }
        std::string line;
        std::vector<logic::Row> rows;
        while (std::getline(gtFile, line)) {
            if (gtFile.eof()) { gtPartial += line; break; }          // no newline yet: the rest comes later
            const QJsonObject o = QJsonDocument::fromJson(logic::cleanJson(QByteArray::fromStdString(gtPartial + line))).object();
            gtPartial.clear();
            if (o.isEmpty()) continue;
            logic::Row r{o["t"].toDouble(), o["x"].toDouble(), o["y"].toDouble(), o["yaw"].toDouble(), {}};
            for (const auto& v : o["actors"].toArray()) {
                const QJsonObject a = v.toObject();
                r.actors.push_back({a["id"].toString().toStdString(), a["x"].toDouble(), a["y"].toDouble()});
            }
            rows.push_back(std::move(r));
        }
        gtFile.clear();
        std::lock_guard<std::mutex> lock(feed->m);
        for (auto& r : rows) feed->d.gt.push_back(std::move(r));
        while (feed->d.gt.size() > 1500) feed->d.gt.pop_front();
    }

    // The Webots window as it is on screen, a few frames a second (optional; the two windows must not overlap).
    void captureWebots() {
        if (xwd.state() != QProcess::NotRunning || wall() < webotsNext) return;
        webotsNext = wall() + 0.4;
        if (wall() - webotsFound > 5) {
            webotsFound = wall();
            QProcess tree;
            tree.start("xwininfo", {"-root", "-tree"});
            tree.waitForFinished(1000);
            const QRegularExpression size("(\\d+)x(\\d+)\\+");
            qint64 best = 0;
            for (const QString& ln : QString::fromUtf8(tree.readAllStandardOutput()).split('\n')) {
                const auto m = size.match(ln);
                if (m.hasMatch() && ln.contains("webots-bin") && m.captured(1).toLongLong() * m.captured(2).toLongLong() > best) {
                    best = m.captured(1).toLongLong() * m.captured(2).toLongLong();
                    webotsId = ln.trimmed().section(' ', 0, 0);
                }
            }
        }
        if (webotsId.isEmpty()) return;
        disconnect(&xwd, nullptr, this, nullptr);
        connect(&xwd, &QProcess::finished, this, [this] { webotsImage = logic::parseXwd(xwd.readAllStandardOutput()); });
        xwd.start("xwd", {"-silent", "-id", webotsId});
    }

    // ---- drawing, all in 1920x1080
    std::pair<QString, QColor> verdict(QString* reason) const {
        *reason = snap.state.value("reason").toString("-");
        if (snap.estop) return {"E-STOP", RED};
        const QColor c = (*reason == "brake" || *reason == "stop" || *reason == "estop" || *reason == "no lane") ? RED
                         : (*reason == "clear" || *reason == "cruise") ? GREEN : AMBER;
        return {snap.state.value("state").toString("waiting"), snap.state.isEmpty() ? FAINT : c};
    }

    void render(QPainter& p, bool onScreen) {
        p.setRenderHint(QPainter::Antialiasing);
        p.setRenderHint(QPainter::TextAntialiasing);
        p.fillRect(QRect(0, 0, W, H), BG);
        Draw c{p};
        if (snap.frames.empty()) {
            c.text(W / 2.0, H / 2.0 - 20, "PARALLAX", 64, INK, 'b', "mm");
            c.rect(W / 2.0 - 40, H / 2.0 + 26, 80, 4, ACC, 2);
            c.text(W / 2.0, H / 2.0 + 70, "waiting for the camera images", 22, DIM, 'r', "mm");
            return;
        }
        const double now = snapT;
        // boxes are drawn on the image they were computed from; the lane is the one of that same image
        double shown = snap.frames.back().first;
        cv::Mat image = snap.frames.back().second;
        for (const auto& [stamp, img] : snap.frames)
            if (stamp == snap.detStamp) { shown = stamp; image = img; }
        const std::array<double, 4>* fit = nullptr;
        double best = 1.0;
        for (const auto& [stamp, f] : snap.lanes)
            if (std::abs(stamp - shown) < best) { best = std::abs(stamp - shown); fit = &f; }
        const logic::Row* g = nearestRow(snap.gt, shown);

        header(c, now);
        cv::Mat lines;  // the network's lines of that same image
        double nearest = 0.5;
        for (const auto& [stamp, m] : snap.masks)
            if (std::abs(stamp - shown) < nearest) { nearest = std::abs(stamp - shown); lines = m; }
        hero(c, image, fit, lines);
        mapShown = !town.lanes.empty() && town.has(snap.state.value("map").toObject().value("road").toString());
        eyes(c, image);
        topView(c, image, fit, g);
        truthPanel(c);
        Series total, model, stereo;
        for (const Perf& q : snap.perf)
            if (now - q.t <= KEEP_S) { total.emplace_back(q.t, q.total); model.emplace_back(q.t, q.yolo); stereo.emplace_back(q.t, q.stereo); }
        QRect a = c.card(1112, 580, 392, 228, "Perception time", "ms per frame");
        c.chart(a.x() + 4, a.y(), a.width() - 8, a.height(), {{"total", ACC, total}, {"model", BLUE, model}, {"stereo", GREEN, stereo}}, now, 40);
        a = c.card(1516, 580, 392, 228, "Image to command", "ms, camera to car");
        c.chart(a.x() + 4, a.y(), a.width() - 8, a.height(), {{"delay", VIOLET, recent(snap.delay, now)}}, now, 150);
        Series car = snap.spd, cmd = snap.cmdspd;
        for (auto& v : car) v.second *= 3.6;
        for (auto& v : cmd) v.second *= 3.6;
        a = c.card(1112, 820, 392, 248, "Speed", "km/h");
        c.chart(a.x() + 4, a.y(), a.width() - 8, a.height(), {{"car", GREEN, car}, {"command", AMBER, cmd}}, now, 20);
        decision(c);
        if (mapShown) drawMap(c, bigMap ? largeArea : smallArea, bigMap);
        if (mapShown && !picked && qEnvironmentVariableIsSet("DASH_PICK")) {  // "sim time,x,y": a click on the map, for testing
            const QStringList pickAt = qEnvironmentVariable("DASH_PICK").split(',');
            if (pickAt.size() == 3 && snap.simT >= pickAt[0].toDouble()) {
                picked = true;
                pick({pickAt[1].toDouble(), pickAt[2].toDouble()});
            }
        }
        if (onScreen && video.isOpened()) {
            const int t = int(wall() - recordStart);
            c.pill(1170, 34, QString("● REC %1:%2 / %3 min").arg(t / 60).arg(t % 60, 2, 10, QChar('0')).arg(opt.maxRecordMin), RED, 15, 36);
        }
        if (onScreen && frozen) c.pill(1040, 34, "FROZEN (p)", AMBER, 15, 36);
    }

    static Series recent(const Series& s, double now) {
        Series out;
        for (const auto& v : s)
            if (now - v.first <= KEEP_S) out.push_back(v);
        return out;
    }

    // Is the car on a ride (it has a destination and has not arrived)? Then a click adds a stop behind it; otherwise it goes there now.
    bool onRide() const { return snap.state.value("map").toObject().value("goal").toArray().size() == 2 && !arrived(); }
    bool arrived() const { return snap.state.value("reason").toString() == "arrived"; }
    void request(const QString& road, double offset, bool goNow) {
        if (const auto go = rides.request({road.toStdString(), offset}, onRide(), goNow))
            feed->send_destination(QString::fromStdString(go->first), go->second);
    }
    void pick(const QPointF& world, bool goNow = false) {
        if (const auto where = town.nearest(world)) request(where->first, where->second, goNow);
    }
    // DASH_RIDES="road,metres;road,metres": stops asked for the way a passenger would click them, a second apart from 3 s on (for tests and demos)
    void scriptedClicks() {
        const QString script = qEnvironmentVariable("DASH_RIDES");
        if (script.isEmpty() || snap.state.isEmpty()) return;
        if (scriptStart < 0) scriptStart = wall();
        const auto stops = script.split(';', Qt::SkipEmptyParts);
        while (scriptNext < size_t(stops.size()) && wall() - scriptStart >= 3.0 + scriptNext) {
            const auto part = stops[int(scriptNext++)].split(',');
            if (part.size() == 2) request(part[0], part[1].toDouble(), false);
        }
    }

    // The town as a map: city blocks, one road band per street with its centre line, the route drawn on it with arrows, the destination and the
    // stops asked for as pins, the car with the way it has come. All of it from the car's own map and its own idea of where it is.
    static QRectF artArea(const QRectF& a, bool large) { return large ? QRectF(a.x(), a.y() + 62, a.width(), a.height() - 100) : a; }
    void drawMap(Draw& c, const QRectF& card, bool large) {
        const QRectF area = artArea(card, large);
        const QJsonObject car = snap.state.value("map").toObject();
        c.rect(card.x() - 6, card.y() - 6, card.width() + 12, card.height() + 12, QColor(9, 12, 18, large ? 250 : 225), 14);
        c.p.setRenderHint(QPainter::Antialiasing, true);
        c.p.save();
        c.p.setClipRect(area);
        QStringList route;
        for (const auto& r : car.value("route").toArray()) route << r.toString();
        const double px = town.scale(area);
        const double band = 2 * TownMap::kHalfRoadM * px * 0.92;
        auto to_screen = [&](const std::vector<QPointF>& pts) {
            QPolygonF poly;
            for (const QPointF& q : pts) poly << town.screen(q, area);
            return poly;
        };
        // blocks between the signalled junctions
        std::vector<double> xs, ys;
        for (const auto& j : town.junctions)
            if (j.signalled) xs.push_back(j.at.x()), ys.push_back(j.at.y());
        std::sort(xs.begin(), xs.end());
        std::sort(ys.begin(), ys.end());
        xs.erase(std::unique(xs.begin(), xs.end(), [](double a, double b) { return std::abs(a - b) < 1; }), xs.end());
        ys.erase(std::unique(ys.begin(), ys.end(), [](double a, double b) { return std::abs(a - b) < 1; }), ys.end());
        const double inset = TownMap::kHalfRoadM + 1.5;
        c.p.setPen(QPen(QColor(38, 47, 62), 1.2));
        c.p.setBrush(QColor(22, 28, 39));
        for (size_t i = 0; i + 1 < xs.size(); ++i)
            for (size_t j = 0; j + 1 < ys.size(); ++j) {
                const QPointF a = town.screen({xs[i] + inset, ys[j + 1] - inset}, area), b = town.screen({xs[i + 1] - inset, ys[j] + inset}, area);
                c.p.drawRoundedRect(QRectF(a, b), 7, 7);
            }
        // roads: an edge, then the asphalt on top, so the junctions are clean
        for (const int pass : {0, 1}) {
            c.p.setBrush(Qt::NoBrush);
            c.p.setPen(QPen(pass == 0 ? QColor(74, 87, 108) : QColor(36, 43, 56), pass == 0 ? band + 3.0 : band, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin));
            for (const auto& r : town.roads) c.p.drawPolyline(to_screen(r.centre));
        }
        QPen dash(QColor(176, 186, 204, 120), std::max(1.0, 0.45 * px));
        dash.setDashPattern({5.0, 5.0});
        c.p.setPen(dash);
        for (const auto& r : town.roads) c.p.drawPolyline(to_screen(r.core));
        // blocked roads
        for (const auto& r : town.roads) {
            const bool blocked = std::any_of(r.lanes.begin(), r.lanes.end(), [&](const QString& id) { return snap.traffic.contains(id); });
            if (!blocked) continue;
            c.p.setPen(QPen(QColor(RED.red(), RED.green(), RED.blue(), 150), band * 0.55, Qt::SolidLine, Qt::FlatCap));
            c.p.drawPolyline(to_screen(r.core));
        }
        if (large)
            for (const auto& j : town.junctions)
                if (j.signalled) c.text(town.screen(j.at, area).x(), town.screen(j.at, area).y() + 4, j.name, 11, QColor(120, 132, 152), 'm', "ms");
        // the route: a soft glow, the line, and arrows along it
        const QJsonArray goal = car.value("goal").toArray(), at = car.value("at").toArray();
        std::optional<QPointF> here;
        if (at.size() == 2) here = QPointF(at[0].toDouble(), at[1].toDouble());
        const QPolygonF line = to_screen(town.route_path(route, here));
        if (line.size() >= 2) {
            c.p.setBrush(Qt::NoBrush);
            c.p.setPen(QPen(QColor(ACC.red(), ACC.green(), ACC.blue(), 50), band * 0.28 + 5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            c.p.drawPolyline(line);
            c.p.setPen(QPen(ACC, std::max(3.0, band * 0.2), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            c.p.drawPolyline(line);
            const double every = large ? 46 : 30;
            double carried = every / 2;
            c.p.setPen(QPen(QColor(255, 255, 255, 235), large ? 2.2 : 1.6, Qt::SolidLine, Qt::RoundCap));
            for (int i = 0; i + 1 < line.size(); ++i) {
                const QPointF d = line[i + 1] - line[i];
                const double len = std::hypot(d.x(), d.y());
                if (len < 1e-6) continue;
                const QPointF u = d / len, n(-u.y(), u.x());
                for (double t = carried; t < len; t += every) {
                    const QPointF m = line[i] + u * t, k = large ? QPointF(5, 5) : QPointF(3.5, 3.5);
                    c.p.drawLine(m - u * k.x() + n * k.y(), m + u * k.x());
                    c.p.drawLine(m - u * k.x() - n * k.y(), m + u * k.x());
                    carried = every - std::fmod(len - t, every);
                }
                carried = std::fmod(carried, every);
            }
        }
        // pins: the destination, and the stops asked for after it (numbered)
        auto pin = [&](const QPointF& q, const QColor& colour, const QString& label) {
            const double r = large ? 12 : 7;
            QPainterPath path;
            path.moveTo(q);
            path.lineTo(q + QPointF(-r * 0.75, -r * 1.45));
            path.arcTo(QRectF(q.x() - r, q.y() - r * 2.45, 2 * r, 2 * r), 215, -250);
            path.closeSubpath();
            c.p.setPen(QPen(QColor(9, 12, 18), 1.5));
            c.p.setBrush(colour);
            c.p.drawPath(path);
            c.p.setBrush(QColor(9, 12, 18));
            c.p.drawEllipse(QPointF(q.x(), q.y() - r * 1.45), r * 0.42, r * 0.42);
            if (large && !label.isEmpty()) c.text(q.x(), q.y() - r * 1.45 + 5, label, 13, colour, 'b', "ms");
        };
        int stop = 2;
        for (const auto& [road, offset] : rides.waiting()) {
            if (const auto p = town.point(QString::fromStdString(road), offset)) pin(town.screen(*p, area), QColor(255, 196, 94), QString::number(stop));
            ++stop;
        }
        if (goal.size() == 2)
            if (const auto p = town.point(goal[0].toString(), goal[1].toDouble())) pin(town.screen(*p, area), AMBER, "");
        // the car: where it has been, and where it is, pointing the way it is going
        if (here && (trail.empty() || std::hypot((*here - trail.back()).x(), (*here - trail.back()).y()) > 1.5)) {
            trail.push_back(*here);
            if (trail.size() > 80) trail.pop_front();
        }
        for (size_t i = 0; i + 1 < trail.size(); ++i) {
            c.p.setPen(QPen(QColor(GREEN.red(), GREEN.green(), GREEN.blue(), int(30 + 190.0 * i / trail.size())), large ? 4 : 2.5, Qt::SolidLine, Qt::RoundCap));
            c.p.drawLine(town.screen(trail[i], area), town.screen(trail[i + 1], area));
        }
        if (here) {
            const QPointF q = town.screen(*here, area);
            double heading = 0;
            for (int i = int(trail.size()) - 2; i >= 0; --i) {
                const QPointF d = *here - trail[size_t(i)];
                if (std::hypot(d.x(), d.y()) > 4) { heading = std::atan2(-d.y(), d.x()); break; }
            }
            const double r = large ? 13 : 8;
            c.p.setPen(Qt::NoPen);
            c.p.setBrush(QColor(GREEN.red(), GREEN.green(), GREEN.blue(), 55));
            c.p.drawEllipse(q, r * 1.9, r * 1.9);
            QPolygonF tri;
            tri << QPointF(r * 1.1, 0) << QPointF(-r * 0.8, r * 0.75) << QPointF(-r * 0.35, 0) << QPointF(-r * 0.8, -r * 0.75);
            QTransform tf;
            tf.translate(q.x(), q.y());
            tf.rotateRadians(heading);
            c.p.setPen(QPen(QColor(9, 12, 18), 1.5));
            c.p.setBrush(GREEN);
            c.p.drawPolygon(tf.map(tri));
        }
        c.p.restore();
        const QString note = car.value("note").toString();
        if (large) {
            c.label(card.x() + 16, card.y() + 28, "Town map", 15, INK);
            c.text(card.x() + 16, card.y() + 50, "click a road to add a stop  ·  right click: go there now  ·  C: clear the stops  ·  M or a click outside closes", 14, DIM);
            c.text(card.x() + 16, card.bottom() - 14,
                   QString("green arrow: the car  ·  orange line: its route  ·  pin: destination  ·  red: reported blocked%1").arg(note.isEmpty() ? "" : "   |   " + note), 14, DIM);
        } else {
            c.text(card.x() + 8, card.y() + 16, note.isEmpty() ? QString("route  (click or M)") : note, 13, DIM);
        }
    }

    void header(Draw& c, double now) {
        // the mark: two views of one scene, offset (parallax)
        c.p.setPen(Qt::NoPen);
        c.p.setBrush(QColor(ACC.red(), ACC.green(), ACC.blue(), 230));
        c.p.drawEllipse(QPointF(34, 36), 13, 13);
        c.p.setBrush(QColor(BLUE.red(), BLUE.green(), BLUE.blue(), 200));
        c.p.drawEllipse(QPointF(46, 36), 13, 13);
        c.text(70, 47, "PARALLAX", 32, INK, 'b');
        double x = 70 + Draw::width("PARALLAX", 32, 'b') + 20;
        const bool live = !snap.state.isEmpty();
        const bool board = qEnvironmentVariable("MODE") == "board";
        auto chip = [&](const QString& s, const QColor& col, bool dot) {
            const double w = Draw::width(s, 12, 'b') + 1.0 * s.size() + 28 + (dot ? 14 : 0);
            c.p.setPen(QPen(QColor(col.red(), col.green(), col.blue(), 120), 1));
            c.p.setBrush(QColor(col.red(), col.green(), col.blue(), 28));
            c.p.drawRoundedRect(QRectF(x, 25, w, 24), 12, 12);
            if (dot) {
                c.p.setPen(Qt::NoPen);
                c.p.setBrush(col);
                c.p.drawEllipse(QPointF(x + 14, 37), 3.5, 3.5);
            }
            c.spacing = 1.0;
            c.text(x + (dot ? 26 : 14), 41, s, 12, col, 'b');
            c.spacing = 0;
            x += w + 8;
        };
        chip(live ? "LIVE" : "WAITING", live ? GREEN : AMBER, true);
        chip(board ? "RDK X5 · BOARD IN THE LOOP" : "LAPTOP STAND-IN", ACC, false);
        chip("ROS 2 · C++", QColor(140, 156, 186), false);
        QString reason;
        const auto [state, color] = verdict(&reason);
        const QString badge = QString("%1  ·  %2").arg(state, reason);
        c.pill(1904 - std::floor(Draw::width(badge, 17, 'b')) - 24, 36, badge, color, 17, 36);
        c.text(1560, 42, QString("SIM TIME  %1 s").arg(snap.simT, 6, 'f', 1), 13, DIM, 'm', "rs");

        std::vector<double> tot, del, perfT;
        for (const Perf& q : snap.perf)
            if (now - q.t <= KEEP_S) { tot.push_back(q.total); perfT.push_back(q.t); }
        for (const auto& [t, v] : snap.delay)
            if (now - t <= KEEP_S) del.push_back(v);
        std::vector<std::pair<double, double>> clk;
        for (const auto& v : snap.clock)
            if (now - v.first <= 5) clk.push_back(v);
        auto num = [](bool ok, double v, int dp = 0) { return ok ? QString::number(v, 'f', dp) : QString("–"); };
        const bool fpsOk = perfT.size() > 2 && perfT.back() > perfT.front();
        const bool rtfOk = clk.size() > 2 && clk.back().first > clk.front().first;
        const QJsonValue gap = snap.state.value("gap");
        struct T { QString label, value, unit, sub; QColor color; };
        const std::vector<T> tiles = {
            {"Perception", num(!tot.empty(), tot.empty() ? 0 : logic::percentile(tot, 50)), "ms",
             QString("95th %1 ms").arg(num(!tot.empty(), tot.empty() ? 0 : logic::percentile(tot, 95))), INK},
            {"Image to command", num(!del.empty(), del.empty() ? 0 : logic::percentile(del, 50)), "ms",
             QString("95th %1 ms").arg(num(!del.empty(), del.empty() ? 0 : logic::percentile(del, 95))), INK},
            {"Frame rate", num(fpsOk, fpsOk ? (perfT.size() - 1) / (perfT.back() - perfT.front()) : 0, 1), "/s", "perception results", INK},
            {"Simulation speed", num(rtfOk, rtfOk ? (clk.back().second - clk.front().second) / (clk.back().first - clk.front().first) : 0, 2),
             "×", "1.00 = real time", INK},
            {"Car speed", QString::number(3.6 * snap.speed, 'f', 1), "km/h",
             QString("wants %1").arg(3.6 * snap.state.value("speed").toDouble(), 0, 'f', 0), ACC},
            {"Gap ahead", num(gap.isDouble(), gap.toDouble(), 1), gap.isDouble() ? "m" : "", "in our lane", INK}};
        Series totSeries, speedKmh = snap.spd;
        for (const Perf& q : snap.perf) totSeries.emplace_back(q.t, q.total);
        for (auto& v : speedKmh) v.second *= 3.6;
        const Series delSeries = recent(snap.delay, now);
        const Series* trends[] = {&totSeries, &delSeries, nullptr, nullptr, &speedKmh, nullptr};
        for (size_t i = 0; i < tiles.size(); ++i)
            c.tile(12 + 317 * int(i), 68, 305, 88, tiles[i].label, tiles[i].value, tiles[i].unit, tiles[i].sub, tiles[i].color, trends[i], now);
    }

    void hero(Draw& c, const cv::Mat& image, const std::array<double, 4>* fit, const cv::Mat& lines) {
        const QRect a = c.card(12, 168, 1088, 628, "What the car sees",
                               lines.empty() ? "lane region from the lane fit, no segmentation network"
                                             : "yellow: lane lines segmented by the network · green: the lane fitted to them");
        cv::Mat view = image;
        if (!lines.empty()) {
            cv::Mat full;
            cv::resize(lines, full, image.size(), 0, 0, cv::INTER_NEAREST);
            view = image.clone();
            view.setTo(cv::Scalar(0, 215, 255), full);  // BGR
        }
        double s = 1;
        const QRectF at = c.image(view, a, &s);
        if (at.isNull()) return;
        QPainter& p = c.p;
        auto map = [&](double u, double v) { return QPointF(at.x() + u * s, at.y() + v * s); };
        if (fit && snap.haveK) {
            QPolygonF side[2];
            for (int k = 0; k < 2; ++k)
                for (int i = 0; i < 30; ++i) {
                    const double xm = logic::X_MIN + i * (logic::X_MAX - logic::X_MIN) / 29, z = xm - logic::CAM_FORWARD_M;
                    const double lat = logic::centreY(fit->data(), xm) + (k ? 1 : -1) * (*fit)[3];
                    side[k] << map(snap.fx * -(lat - logic::CAM_LEFT_M) / z + snap.cx, snap.cy + snap.fx * logic::CAM_HEIGHT_M / z);
                }
            QPolygonF area = side[0];
            for (int i = side[1].size() - 1; i >= 0; --i) area << side[1][i];
            p.save();
            p.setClipRect(at);
            QColor shade = GREEN;
            shade.setAlphaF(0.22);
            p.setPen(Qt::NoPen);
            p.setBrush(shade);
            p.drawPolygon(area);
            p.setPen(QPen(GREEN, 3 * s, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));     // as wide as 3 camera pixels
            for (const auto& line : side) p.drawPolyline(line);
            p.restore();
        }
        std::vector<Det> dets = snap.dets;
        std::sort(dets.begin(), dets.end(), [](const Det& x, const Det& y) { return x.box[0] < y.box[0]; });
        std::vector<QRectF> used;
        for (const Det& d : dets) {
            const QPointF p0 = map(d.box[0], d.box[1]), p1 = map(d.box[2], d.box[3]);
            const double x0 = p0.x(), y0 = p0.y(), x1 = p1.x(), y1 = p1.y();
            p.setBrush(Qt::NoBrush);
            if (logic::isBonnet(d.box)) {                       // the planner ignores the car's own bonnet: so does the truth table
                p.setPen(QPen(FAINT, 1));
                p.drawRect(QRectF(p0, p1));
                c.text(x0 + 8, y0 + 18, d.name + ": own bonnet, ignored", 13, DIM);
                continue;
            }
            const double z = d.z;
            const QColor col = z != z ? DIM : z > 12 ? GREEN : z > 6 ? AMBER : RED;
            const double arm = std::max(6.0, std::min({20.0, (x1 - x0) / 3, (y1 - y0) / 3}));
            p.setPen(QPen(col, 1));
            p.drawRect(QRectF(p0, p1));
            p.setPen(QPen(col, 4, Qt::SolidLine, Qt::RoundCap));
            const double corners[4][4] = {{x0, y0, 1, 1}, {x1, y0, -1, 1}, {x0, y1, 1, -1}, {x1, y1, -1, -1}};
            for (const auto& k : corners) {
                p.drawLine(QPointF(k[0], k[1]), QPointF(k[0] + k[2] * arm, k[1]));
                p.drawLine(QPointF(k[0], k[1]), QPointF(k[0], k[1] + k[3] * arm));
            }
            const QString main = z == z ? QString("%1  %2 m").arg(d.name).arg(z, 0, 'f', 1) : d.name + "  ? m";
            const QString truth = d.hasTruth ? QString("true %1").arg(d.truth, 0, 'f', 1) : QString();
            const double lw = std::floor(Draw::width(main, 16, 'b') + (truth.isEmpty() ? 0 : Draw::width(truth, 13) + 10)) + 16;
            double lx = std::min(x0, at.right() - lw - 4), ly = std::max(at.y() + 2, y0 - 28);
            auto taken = [&] {
                for (const QRectF& b : used)
                    if (lx < b.right() && lx + lw > b.left() && ly < b.bottom() && ly + 24 > b.top()) return true;
                return false;
            };
            while (taken() && ly > at.y() + 28) ly -= 27;
            used.emplace_back(lx, ly, lw, 24);
            c.rect(lx, ly, lw, 24, col, 5);
            c.text(lx + 8, ly + 12, main, 16, BLACK, 'b', "lm");
            if (!truth.isEmpty()) c.text(lx + lw - 8, ly + 13, truth, 13, BLACK, 'r', "rm");
        }
    }

    // what the LiDAR returns, seen from above: our car at the bottom, forward up
    void lidarView(Draw& c, const QRect& a) {
        QPainter& p = c.p;
        c.rect(a.x(), a.y(), a.width(), a.height(), BLACK, 6);
        const double S = a.height() / 31.0, cx = a.center().x(), bottom = a.bottom() - 6;
        auto px = [&](double x, double y) { return QPointF(cx - y * S, bottom - (x - 3.85) * S); };
        p.save();
        p.setClipRect(a);
        for (int m = 10; m <= 30; m += 10) {
            p.setPen(QPen(LINE, 1));
            p.drawLine(QPointF(a.x(), bottom - m * S), QPointF(a.right(), bottom - m * S));
            c.text(a.x() + 6, bottom - m * S - 3, QString("%1 m").arg(m), 11, FAINT);
        }
        const QJsonObject lidar = snap.state.value("lidar").toObject();
        std::array<double, 4> lane{0, 0, 0, 2.69};
        const QJsonArray fit = snap.state.value(snap.state.value("junction").toString() == "crossing" ? "held" : "lane").toArray();
        if (fit.size() >= 3)
            for (int i = 0; i < 3; ++i) lane[i] = fit[i].toDouble();
        for (const double side : {1.30, -1.30}) {                // the strip the planner watches
            QPolygonF line;
            for (double x = 3.85; x <= 34; x += 1.0) line << px(x, logic::centreY(lane.data(), std::min(x, 25.0)) + side);
            p.setPen(QPen(GREEN, 1, Qt::DashLine));
            p.drawPolyline(line);
        }
        p.setPen(Qt::NoPen);
        for (const cv::Point3f& q : snap.cloud) {
            if (q.x > 34 || std::abs(q.y) > 22) continue;
            // the lower layers hit the flat road in rings around the car at fixed distances: that is the ground, not an object
            if (q.z <= 0.12f) continue;
            const bool solid = q.z < 2.2f;  // in the height the car must not touch: bright; above it (a wall's upper part): dim, so far walls still show
            p.setBrush(solid ? ACC : QColor(94, 118, 160, 150));
            p.drawEllipse(px(q.x, q.y), solid ? 1.9 : 1.4, solid ? 1.9 : 1.4);
        }
        p.setBrush(INK);
        p.drawRoundedRect(QRectF(cx - 1.07 * S, bottom - 1, 2.14 * S, 7), 2, 2);       // our front bumper
        const QJsonValue gap = lidar.value("gap");
        if (gap.isDouble()) {
            const double g = gap.toDouble(), y = lidar.value("y").toDouble();
            p.setBrush(Qt::NoBrush);
            p.setPen(QPen(RED, 2));
            p.drawEllipse(px(g + 3.85, y), 9, 9);
            c.pill(a.x() + 8, a.y() + 18, QString("in our lane: %1 m").arg(g, 0, 'f', 1), RED, 13, 24);
        } else {
            c.pill(a.x() + 8, a.y() + 18, "lane clear", GREEN, 13, 24);
        }
        p.restore();
    }

    void eyes(Draw& c, const cv::Mat& image) {
        cv::Mat depth;
        if (!snap.depth.empty()) {
            cv::Mat m = snap.depth.clone(), grey;
            for (float& v : cv::Mat_<float>(m)) v = std::isfinite(v) ? std::clamp(v, 0.f, 40.f) : 40.f;
            m.convertTo(grey, CV_8U, -255.0 / 40, 255);
            cv::applyColorMap(grey, depth, cv::COLORMAP_TURBO);
        }
        const QString names[3] = {"Left camera", opt.webots ? "Webots window" : "Right camera", "Depth: simulator truth"};
        const cv::Mat images[3] = {image, opt.webots ? snap.webots : snap.right, depth};
        for (int i = 0; i < 3; ++i) {
            if (i == 1 && !opt.webots && !snap.cloud.empty()) { lidarView(c, c.card(379, 808, 354, 260, "Front LiDAR from above", "30 m ahead")); continue; }
            const QRect a = c.card(12 + 367 * i, 808, 354, 260, names[i], i == 2 ? "not used by the car" : "");
            c.image(images[i], a, nullptr, i == 1 && opt.webots ? "Webots window not found" : "no image");
        }
    }

    void topView(Draw& c, const cv::Mat& image, const std::array<double, 4>* fit, const logic::Row* g) {
        std::vector<Pt> truth;
        if (g && !path.empty())
            for (const Pt& q : logic::pathInCar(path, *g))
                if (q.x > logic::X_MIN - 1 && q.x < logic::X_MAX + 1) truth.push_back(q);
        bool haveErr = false;
        double err = 0;
        if (fit) {
            double sx = 0, sy = 0;
            int n = 0;
            for (const Pt& q : truth)
                if (q.x > 7 && q.x < 12) { sx += q.x; sy += q.y; ++n; }
            if (n) { haveErr = true; err = logic::centreY(fit->data(), sx / n) - sy / n; }
        }
        const QString note = !fit ? "no lane" : !haveErr ? "" : QString::asprintf("error at 7-12 m: %+.0f cm", 100 * err);
        const QRect a = c.card(1112, 168, 392, 400, "Lane from above", note, !fit ? AMBER : haveErr && std::abs(err) >= 0.3 ? RED : GREEN);
        const QRect box(a.x(), a.y(), a.width(), a.height() - 28);
        if (!snap.haveK) { c.image(cv::Mat(), box); return; }
        if (!top) top = std::make_unique<logic::TopView>(snap.fx, snap.fx, snap.cx, snap.cy);
        cv::Mat grey;
        cv::cvtColor(image, grey, cv::COLOR_BGR2GRAY);
        const cv::Mat road = top->down(grey), ridge = logic::TopView::ridge(road);
        const double S = 18.6;                                  // px per metre
        const cv::Size size(int(2 * logic::Y_MAX * S), int((logic::X_MAX - logic::X_MIN) * S));
        cv::Mat big, marks, view;
        cv::resize(road, big, size);
        cv::resize(ridge, marks, size);
        cv::cvtColor(big, view, cv::COLOR_GRAY2BGR);
        view /= 3;
        view.setTo(bgr(AMBER), marks > logic::CONTRAST);
        auto px = [&](double xm, double ym) { return cv::Point(int((logic::Y_MAX - ym) * S), int(size.height - (xm - logic::X_MIN) * S)); };
        if (truth.size() > 1) {
            std::vector<cv::Point> line;
            for (const Pt& q : truth) line.push_back(px(q.x, q.y));
            cv::polylines(view, line, false, bgr(VIOLET), 5, cv::LINE_AA);
        }
        if (fit)
            for (const double off : {0.0, (*fit)[3], -(*fit)[3]}) {
                std::vector<cv::Point> line;
                for (int i = 0; i < 40; ++i) {
                    const double xm = logic::X_MIN + i * (logic::X_MAX - logic::X_MIN) / 39;
                    line.push_back(px(xm, logic::centreY(fit->data(), xm) + off));
                }
                cv::polylines(view, line, false, bgr(GREEN), off != 0 ? 1 : 2, cv::LINE_AA);
            }
        for (const Det& d : snap.dets)
            if (d.z == d.z && d.z + logic::CAM_FORWARD_M >= logic::X_MIN && d.z + logic::CAM_FORWARD_M <= logic::X_MAX && !logic::isBonnet(d.box)) {
                const double u = (d.box[0] + d.box[2]) / 2;
                cv::circle(view, px(d.z + logic::CAM_FORWARD_M, -(u - snap.cx) * d.z / snap.fx + logic::CAM_LEFT_M), 7, bgr(ACC), -1, cv::LINE_AA);
            }
        c.image(view, box);
        double lx = a.x() + 4;
        const std::pair<QString, QColor> keys[] = {{"measured", GREEN}, {"true (sim)", VIOLET}, {"paint found", AMBER}, {"objects", ACC}};
        for (const auto& [label, color] : keys) {
            c.rect(lx, a.y() + a.height() - 15, 10, 10, color, 3);
            c.text(lx + 15, a.y() + a.height() - 6, label, 12, DIM);
            lx += std::floor(Draw::width(label, 12)) + 32;
        }
    }

    void truthPanel(Draw& c) {
        const QRect a = c.card(1516, 168, 392, 400, "Distance vs truth", "truth shown only, never used");
        const int x = a.x(), y = a.y(), w = a.width(), h = a.height();
        const int cols[4] = {x + 6, x + 192, x + 272, x + w - 6};
        const char* anchors[4] = {"ls", "rs", "rs", "rs"};
        const char* head[4] = {"object", "measured", "true", "error"};
        for (int i = 0; i < 4; ++i) c.text(cols[i], y + 14, head[i], 12, FAINT, 'm', anchors[i]);
        std::vector<const Det*> shown;
        for (const Det& d : snap.dets)
            if (!logic::isBonnet(d.box) && shown.size() < 7) shown.push_back(&d);
        if (opt.gt.isEmpty()) c.text(x + w / 2.0, y + 90, "no truth file (real hardware has none)", 14, FAINT, 'r', "ms");
        else if (shown.empty()) c.text(x + w / 2.0, y + 90, "no objects in view", 14, FAINT, 'r', "ms");
        for (size_t i = 0; i < shown.size(); ++i) {
            const Det& d = *shown[i];
            const int yy = y + 40 + 25 * int(i);
            const bool both = d.hasTruth && d.z == d.z;
            const QColor col = !both ? FAINT : std::abs(d.z - d.truth) <= std::max(0.5, 0.05 * d.truth) ? GREEN : RED;
            if (i % 2 == 0) c.rect(x, yy - 17, w, 24, CARD2, 5);
            c.text(cols[0], yy, d.name.left(16), 15, INK);
            c.text(cols[1], yy, d.z != d.z ? "?" : QString::asprintf("%.2f m", d.z), 15, INK, 'm', "rs");
            c.text(cols[2], yy, d.hasTruth ? QString::asprintf("%.2f m", d.truth) : QString("–"), 15, DIM, 'r', "rs");
            c.text(cols[3], yy, both ? QString::asprintf("%+.2f m", d.z - d.truth) : QString("–"), 15, col, 'b', "rs");
        }
        const int yy = y + h - 104;
        c.rect(x + 6, yy, w - 12, 1, LINE, 0);
        const char* head2[4] = {"range", "readings", "median", "95th"};
        for (int i = 0; i < 4; ++i) c.text(cols[i], yy + 19, head2[i], 12, FAINT, 'm', anchors[i]);
        const int bands[3][2] = {{0, 10}, {10, 20}, {20, 99}};
        for (int i = 0; i < 3; ++i) {
            std::vector<double> e;
            for (const auto& [t, err] : snap.errs)
                if (t >= bands[i][0] && t < bands[i][1]) e.push_back(std::abs(err));
            const int row = yy + 42 + 22 * i;
            c.text(cols[0], row, bands[i][1] < 99 ? QString("%1–%2 m").arg(bands[i][0]).arg(bands[i][1]) : QString("over %1 m").arg(bands[i][0]), 14, DIM);
            const QString v[3] = {e.empty() ? "–" : QString::number(e.size()),
                                  e.empty() ? "–" : QString::asprintf("%.2f m", logic::percentile(e, 50)),
                                  e.empty() ? "–" : QString::asprintf("%.2f m", logic::percentile(e, 95))};
            for (int k = 0; k < 3; ++k) c.text(cols[k + 1], row, v[k], 14, INK, 'm', "rs");
        }
    }

    void decision(Draw& c) {
        const QRect a = c.card(1516, 820, 392, 248, "Planner and safety");
        const int x = a.x(), y = a.y(), w = a.width();
        QString reason;
        const auto [state, color] = verdict(&reason);
        c.text(x + 6, y + 30, state, 30, color, 'b');
        c.pill(x + w - std::floor(Draw::width(reason, 14, 'b')) - 28, y + 20, reason, color, 14);
        const double steer = snap.state.value("steer").toDouble() * 180 / M_PI;
        const QJsonArray near = snap.state.value("near").toArray();
        const QString nearest = near.size() < 3 ? QString("–")
            : QString("%1  %2 m").arg(near[0].toString(), near[2].isDouble() ? QString::number(near[2].toDouble(), 'f', 1) : QString("?"));
        // four values in a grid: a small label, the value under it, shortened if it does not fit its cell
        const double cell = (w - 12) / 2.0;
        auto value = [&](int col, int row, const QString& name, const QString& v, const QColor& vc) {
            const double cx = x + 6 + col * cell, cy = y + 56 + row * 52;
            c.label(cx, cy, name, 11, FAINT);
            c.text(cx, cy + 24, Draw::fit(v, 19, 'b', cell - 10), 19, vc, 'b');
        };
        value(0, 0, "Speed sent", QString("%1 km/h").arg(3.6 * (snap.haveCmd ? snap.cmdSpeed : 0), 0, 'f', 1), INK);
        value(1, 0, "Nearest in lane", nearest, INK);
        value(0, 1, "Steering", QString("%1° %2").arg(std::abs(steer), 0, 'f', 1).arg(steer > 0.05 ? "left" : steer < -0.05 ? "right" : "straight"), INK);
        value(1, 1, "E-stop", snap.estop ? "ACTIVE" : "not pressed", snap.estop ? RED : GREEN);
        // the steering as a bar from the middle, under its value
        const double bx = x + 6, bw = cell - 16, by = y + 56 + 52 + 32;
        c.rect(bx, by, bw, 4, CARD2, 2);
        const double end = bx + bw / 2 - std::clamp(steer / 20.0, -1.0, 1.0) * bw / 2;  // left steer fills leftwards
        c.rect(std::min(bx + bw / 2, end), by, std::max(3.0, std::abs(end - (bx + bw / 2))), 4, ACC, 2);
        // the junction: its stage, what the camera reads, what the timetable says - as chips that never run over each other
        const QString stage = snap.state.value("junction").toString();
        if (!stage.isEmpty()) {
            const QJsonArray told = snap.state.value("signal").toArray();
            std::vector<std::pair<QString, QColor>> chips = {{stage.toUpper(), ACC}, {QString("camera: %1").arg(snap.state.value("light").toString("–")), DIM}};
            if (told.size() == 2) chips.push_back({QString("timed: %1 %2 s").arg(told[0].toString()).arg(told[1].toDouble(), 0, 'f', 0), AMBER});
            double chipX = x + 6;
            const double chipY = y + 56 + 104 + 14;
            for (const auto& [text, col] : chips) {
                const double chipW = Draw::width(text, 12, 'b') + 22;
                if (chipX + chipW > x + w - 4) break;
                c.p.setPen(QPen(QColor(col.red(), col.green(), col.blue(), 110), 1));
                c.p.setBrush(QColor(col.red(), col.green(), col.blue(), 26));
                c.p.drawRoundedRect(QRectF(chipX, chipY - 11, chipW, 22), 11, 11);
                c.text(chipX + chipW / 2, chipY, text, 12, col == DIM ? INK : col, 'b', "mm");
                chipX += chipW + 6;
            }
        }
        const QJsonArray odom = snap.state.value("odom").toArray();
        if (odom.size() >= 3)
            c.text(x + 6, y + 56 + 104 + 44,
                   QString("%1 m driven  ·  heading %2°").arg(std::hypot(odom[0].toDouble(), odom[1].toDouble()), 0, 'f', 0).arg(QString::asprintf("%+.0f", odom[2].toDouble() * 180 / M_PI)),
                   12, FAINT);
    }
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    QApplication app(argc, argv);
    cv::setNumThreads(1);                       // the images are small: worker threads cost more than they save
    QCommandLineParser args;
    args.setApplicationDescription("Parallax dashboard (C++)");
    args.addHelpOption();
    const QString here = QCoreApplication::applicationDirPath();
    args.addOptions({{"gt", "gt.jsonl of the running simulation (truth panels); omit on real hardware", "file"},
                     {"record", "start recording at once (default: off; key r toggles)"},
                     {"max-record-min", "a recording stops by itself after this many minutes", "min", "5"},
                     {"out", "folder for recordings and screenshots", "dir", QString(SOURCE_DIR) + "/../../sim/data/dashboard"},
                     {"net", "SUMO net for the true lane", "file", QString(SOURCE_DIR) + "/../../sim/worlds/rdk_city_net/sumo.net.xml"},
                     {"webots", "show a capture of the Webots window instead of the right camera"},
                     {"map", "the car's map, for the route view", "file", QString(SOURCE_DIR) + "/../../config/maps/town_map.json"},
                     {"hz", "frames per second", "hz", "12"}});
    args.process(app);
    Window::Options o;
    o.gt = args.value("gt");
    o.out = args.value("out");
    o.net = args.value("net");
    o.map = args.value("map");
    o.record = args.isSet("record");
    o.webots = args.isSet("webots");
    o.maxRecordMin = args.value("max-record-min").toDouble();
    o.hz = std::clamp(args.value("hz").toDouble(), 1.0, 30.0);
    auto feed = std::make_shared<Feed>();
    std::thread spin([feed] { rclcpp::spin(feed); });
    int rc;
    {
        Window window(feed, o);
        window.show();
        rc = app.exec();
    }
    rclcpp::shutdown();
    spin.join();
    return rc;
}
