// The car's map in the dashboard: the roads, where the car believes it is, the route and the destination - and picking a new destination by
// clicking a road. The map is the car's own (config/maps/<world>_map.json); nothing here is simulator truth.
#pragma once

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QPointF>
#include <QRectF>
#include <QString>
#include <QStringList>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

struct TownMap {
    struct Lane {
        QString road;
        std::vector<QPointF> shape;
    };
    std::vector<Lane> lanes;
    QRectF bounds;  // world metres, y up

    bool load(const QString& path) {
        QFile f(path);
        if (!f.open(QIODevice::ReadOnly)) return false;
        for (const auto& item : QJsonDocument::fromJson(f.readAll()).object().value("lanes").toArray()) {
            const QJsonObject o = item.toObject();
            Lane lane{o.value("road").toString(), {}};
            for (const auto& p : o.value("shape").toArray()) lane.shape.emplace_back(p.toArray()[0].toDouble(), p.toArray()[1].toDouble());
            if (lane.shape.size() >= 2) lanes.push_back(std::move(lane));
        }
        double x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18;
        for (const Lane& l : lanes)
            for (const QPointF& p : l.shape) x0 = std::min(x0, p.x()), x1 = std::max(x1, p.x()), y0 = std::min(y0, p.y()), y1 = std::max(y1, p.y());
        if (lanes.empty()) return false;
        bounds = QRectF(x0 - 8, y0 - 8, x1 - x0 + 16, y1 - y0 + 16);
        return true;
    }
    bool has(const QString& road) const {
        return std::any_of(lanes.begin(), lanes.end(), [&](const Lane& l) { return l.road == road; });
    }
    double scale(const QRectF& area) const { return std::min(area.width() / bounds.width(), area.height() / bounds.height()); }
    QPointF screen(const QPointF& world, const QRectF& area) const {  // north up, centred in the area
        const double s = scale(area);
        return {area.center().x() + (world.x() - bounds.center().x()) * s, area.center().y() - (world.y() - bounds.center().y()) * s};
    }
    QPointF world(const QPointF& at, const QRectF& area) const {
        const double s = scale(area);
        return {bounds.center().x() + (at.x() - area.center().x()) / s, bounds.center().y() - (at.y() - area.center().y()) / s};
    }
    // the point `offset` metres along the first lane of a road
    std::optional<QPointF> point(const QString& road, double offset) const {
        for (const Lane& l : lanes) {
            if (l.road != road) continue;
            double left = std::max(offset, 0.0);
            for (size_t i = 0; i + 1 < l.shape.size(); ++i) {
                const QPointF d = l.shape[i + 1] - l.shape[i];
                const double n = std::hypot(d.x(), d.y());
                if (left <= n && n > 0) return l.shape[i] + d * (left / n);
                left -= n;
            }
            return l.shape.back();
        }
        return std::nullopt;
    }
    // (road, metres along it) of the lane nearest to a world point, within `reach` metres
    std::optional<std::pair<QString, double>> nearest(const QPointF& at, double reach = 12.0) const {
        std::optional<std::pair<QString, double>> best;
        double best_off = reach;
        for (const Lane& l : lanes) {
            double start = 0;
            for (size_t i = 0; i + 1 < l.shape.size(); ++i) {
                const QPointF d = l.shape[i + 1] - l.shape[i], r = at - l.shape[i];
                const double n = std::hypot(d.x(), d.y());
                const double t = n > 0 ? std::clamp((r.x() * d.x() + r.y() * d.y()) / (n * n), 0.0, 1.0) : 0.0;
                const double off = std::hypot(r.x() - t * d.x(), r.y() - t * d.y());
                if (off < best_off) best_off = off, best = std::make_pair(l.road, start + t * n);
                start += n;
            }
        }
        return best;
    }
};
