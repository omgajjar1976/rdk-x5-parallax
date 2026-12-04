// Runs the C++ dashboard's pure helpers on cases read from a JSON file, for tests/test_dash_cpp.py to compare with Python.
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <cstdio>
#include <fstream>

#include "logic.hpp"

int main(int argc, char** argv) {
    if (argc != 3) { std::fprintf(stderr, "usage: dash_parity <cases.json> <net.xml>\n"); return 2; }
    QFile f(argv[1]);
    if (!f.open(QIODevice::ReadOnly)) return 2;
    const QJsonObject in = QJsonDocument::fromJson(logic::cleanJson(f.readAll())).object();
    auto row = [](const QJsonObject& o) {
        logic::Row r{o["t"].toDouble(), o["x"].toDouble(), o["y"].toDouble(), o["yaw"].toDouble(), {}};
        for (const auto& v : o["actors"].toArray()) {
            const QJsonObject a = v.toObject();
            r.actors.push_back({a["id"].toString().toStdString(), a["x"].toDouble(), a["y"].toDouble()});
        }
        return r;
    };
    auto box = [](const QJsonValue& v, double* b) { for (int i = 0; i < 4; ++i) b[i] = v.toArray()[i].toDouble(); };
    auto list = [](const QJsonValue& v) { std::vector<double> out; for (const auto& x : v.toArray()) out.push_back(x.toDouble()); return out; };

    QJsonObject out;
    QJsonArray match, bonnet, stats, axis, path;
    for (const auto& v : in["match"].toArray()) {
        const QJsonObject o = v.toObject();
        double b[4];
        box(o["box"], b);
        const auto t = logic::matchTruth(row(o["g"].toObject()), b, o["z"].isNull() ? NAN : o["z"].toDouble(), o["fx"].toDouble(), o["cx"].toDouble());
        if (t) match.append(QJsonArray{QString::fromStdString(t->id), t->d});
        else match.append(QJsonValue());
    }
    for (const auto& v : in["bonnet"].toArray()) {
        double b[4];
        box(v, b);
        bonnet.append(logic::isBonnet(b));
    }
    for (const auto& v : in["stats"].toArray()) {
        const auto e = list(v);
        stats.append(QJsonArray{logic::percentile(e, 50), logic::percentile(e, 95), logic::percentile(e, 98)});
    }
    for (const auto& v : in["axis"].toArray()) {
        const auto a = logic::axis(list(v.toObject()["seen"]), v.toObject()["floor"].toDouble());
        axis.append(QJsonArray{a.first, a.second});
    }
    const auto route = logic::routePath(argv[2]);
    out["route_n"] = int(route.size());
    QJsonArray sample;
    for (size_t i = 0; i < route.size(); i += 97) sample.append(QJsonArray{route[i].x, route[i].y});
    out["route"] = sample;
    for (const auto& v : in["path"].toArray()) {
        const auto p = logic::pathInCar(route, row(v.toObject()));
        QJsonArray a;
        for (size_t i = 0; i < p.size(); i += 40) a.append(QJsonArray{p[i].x, p[i].y});
        path.append(QJsonObject{{"n", int(p.size())}, {"pts", a}});
    }
    const QJsonObject top = in["top"].toObject();
    const int w = top["w"].toInt(), h = top["h"].toInt();
    std::vector<unsigned char> grey(size_t(w) * h);
    std::ifstream(top["grey"].toString().toStdString(), std::ios::binary).read(reinterpret_cast<char*>(grey.data()), grey.size());
    const logic::TopView tv(top["fx"].toDouble(), top["fx"].toDouble(), top["cx"].toDouble(), top["cy"].toDouble());
    const cv::Mat down = tv.down(cv::Mat(h, w, CV_8U, grey.data())), ridge = logic::TopView::ridge(down);
    std::ofstream o(top["out"].toString().toStdString(), std::ios::binary);
    o.write(reinterpret_cast<const char*>(down.data), down.total());
    o.write(reinterpret_cast<const char*>(ridge.data), ridge.total());
    out["top_shape"] = QJsonArray{down.rows, down.cols};
    out["match"] = match;
    out["bonnet"] = bonnet;
    out["stats"] = stats;
    out["axis"] = axis;
    out["path"] = path;
    std::puts(QJsonDocument(out).toJson(QJsonDocument::Compact).constData());
    return 0;
}
