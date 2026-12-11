// The car's map in the dashboard: the roads, where the car believes it is, the route and the destination - and picking
// a new destination by clicking a road. The map is the car's own (config/maps/<world>_map.json); nothing here is
// simulator truth.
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
    QString road, from, to;
    std::vector<QPointF> shape;
  };
  // A road as a person sees it: one line between two junctions, however many lanes and directions it has.
  struct Road {
    std::vector<QPointF> centre;                    // from one junction centre to the other
    std::vector<QPointF> core;                      // the same between the junctions' edges (where the lane markings run)
    QStringList lanes;                              // the directed roads (lane groups) of the map that it stands for
    std::vector<std::pair<QString, bool>> forward;  // each of them: does it run along `centre` (true) or against it
  };
  struct Junction {
    QString name;
    QPointF at;
    bool signalled;
  };
  static constexpr double kHalfRoadM = 10.75;  // the town's roads are 21.5 m wide
  std::vector<Junction> junctions;
  std::vector<Lane> lanes;
  std::vector<Road> roads;
  QRectF bounds;  // world metres, y up

  bool load(const QString& path) {
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return false;
    const QJsonObject map = QJsonDocument::fromJson(f.readAll()).object();
    std::vector<std::pair<QString, QPointF>> nodes;  // junction centres and road ends: the roads are drawn up to them
    for (const auto& item : map.value("junctions").toArray()) {
      const QJsonObject o = item.toObject();
      nodes.emplace_back(o.value("id").toString(), QPointF(o.value("x").toDouble(), o.value("y").toDouble()));
      junctions.push_back({o.value("id").toString(), nodes.back().second, o.value("signalled").toBool()});
    }
    auto node = [&](const QString& id) -> std::optional<QPointF> {
      for (const auto& [name, at] : nodes)
        if (name == id) return at;
      return std::nullopt;
    };
    for (const auto& item : map.value("lanes").toArray()) {
      const QJsonObject o = item.toObject();
      Lane lane{o.value("road").toString(), o.value("from").toString(), o.value("to").toString(), {}};
      for (const auto& p : o.value("shape").toArray())
        lane.shape.emplace_back(p.toArray()[0].toDouble(), p.toArray()[1].toDouble());
      if (lane.shape.size() >= 2) lanes.push_back(std::move(lane));
    }
    double x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18;
    for (const Lane& l : lanes)
      for (const QPointF& p : l.shape)
        x0 = std::min(x0, p.x()), x1 = std::max(x1, p.x()), y0 = std::min(y0, p.y()), y1 = std::max(y1, p.y());
    if (lanes.empty()) return false;
    // the lanes between the same two junctions, both directions, are drawn once: their points averaged, the way each
    // runs lined up
    std::vector<std::pair<QString, std::vector<const Lane*>>> groups;
    for (const Lane& l : lanes) {
      const QString key = l.from < l.to ? l.from + "|" + l.to : l.to + "|" + l.from;
      auto it = std::find_if(groups.begin(), groups.end(), [&](const auto& g) { return g.first == key; });
      if (it == groups.end()) it = groups.insert(groups.end(), {key, {}});
      it->second.push_back(&l);
    }
    for (const auto& [key, members] : groups) {
      Road road;
      const Lane& base = *members.front();
      road.centre = base.shape;
      int n = 1;
      for (size_t i = 1; i < members.size(); ++i) {
        const Lane& l = *members[i];
        if (l.shape.size() != base.shape.size()) continue;
        const bool flip =
            std::hypot((l.shape.front() - base.shape.front()).x(), (l.shape.front() - base.shape.front()).y()) >
            std::hypot((l.shape.back() - base.shape.front()).x(), (l.shape.back() - base.shape.front()).y());
        for (size_t k = 0; k < l.shape.size(); ++k) road.centre[k] += l.shape[flip ? l.shape.size() - 1 - k : k];
        ++n;
      }
      for (QPointF& p : road.centre) p /= n;
      road.core = road.centre;
      for (const Lane* l : members) road.forward.emplace_back(l->road, l->from == base.from);
      if (const auto a = node(base.from)) road.centre.insert(road.centre.begin(), *a);  // through the junction, to its centre
      if (const auto b = node(base.to)) road.centre.push_back(*b);
      for (const Lane* l : members)
        if (!road.lanes.contains(l->road)) road.lanes << l->road;
      roads.push_back(std::move(road));
    }
    bounds = QRectF(x0 - 16, y0 - 16, x1 - x0 + 32, y1 - y0 + 32);
    return true;
  }
  // The route as one line on the map: the roads still to drive in order, the part the car has not yet passed.
  std::vector<QPointF> route_path(const QStringList& route, const std::optional<QPointF>& car) const {
    std::vector<QPointF> path;
    for (const QString& id : route) {
      for (const Road& r : roads) {
        const auto it = std::find_if(r.forward.begin(), r.forward.end(), [&](const auto& f) { return f.first == id; });
        if (it == r.forward.end()) continue;
        std::vector<QPointF> pts = r.centre;
        if (!it->second) std::reverse(pts.begin(), pts.end());
        for (const QPointF& p : pts)
          if (path.empty() || std::hypot((p - path.back()).x(), (p - path.back()).y()) > 1.0) path.push_back(p);
        break;
      }
    }
    if (car && path.size() >= 2) {  // start at the point of the line nearest the car
      size_t best = 0;
      double best_d = 1e18;
      QPointF best_p = path.front();
      for (size_t i = 0; i + 1 < path.size(); ++i) {
        const QPointF d = path[i + 1] - path[i], r = *car - path[i];
        const double n2 = d.x() * d.x() + d.y() * d.y();
        const double t = n2 > 0 ? std::clamp((r.x() * d.x() + r.y() * d.y()) / n2, 0.0, 1.0) : 0.0;
        const QPointF q = path[i] + d * t;
        const double dist = std::hypot((q - *car).x(), (q - *car).y());
        if (dist < best_d) best_d = dist, best = i, best_p = q;
      }
      path.erase(path.begin(), path.begin() + best + 1);
      path.insert(path.begin(), best_p);
    }
    return path;
  }
  bool has(const QString& road) const {
    return std::any_of(lanes.begin(), lanes.end(), [&](const Lane& l) { return l.road == road; });
  }
  double scale(const QRectF& area) const {
    return std::min(area.width() / bounds.width(), area.height() / bounds.height());
  }
  QPointF screen(const QPointF& world, const QRectF& area) const {  // north up, centred in the area
    const double s = scale(area);
    return {area.center().x() + (world.x() - bounds.center().x()) * s,
            area.center().y() - (world.y() - bounds.center().y()) * s};
  }
  QPointF world(const QPointF& at, const QRectF& area) const {
    const double s = scale(area);
    return {bounds.center().x() + (at.x() - area.center().x()) / s,
            bounds.center().y() - (at.y() - area.center().y()) / s};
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
