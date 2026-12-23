#include "Cam/Geometry/curve_sampling.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopoDS.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cmath>

namespace camx::cam {

namespace {

void appendUnique(std::vector<Vec3>& out, const Vec3& p, double tolerance = 1e-6) {
    if (!out.empty() && distance(out.back(), p) <= tolerance)
        return;
    out.push_back(p);
}

} // namespace

std::vector<Vec3> sampleEdge3d(const TopoDS_Edge& edge, double maxStep) {
    std::vector<Vec3> out;
    if (edge.IsNull())
        return out;
    BRepAdaptor_Curve curve(edge);
    const double first = curve.FirstParameter();
    const double last = curve.LastParameter();
    if (!(last > first) || !std::isfinite(first) || !std::isfinite(last)) {
        const gp_Pnt p = curve.Value(first);
        out.push_back({p.X(), p.Y(), p.Z()});
        return out;
    }

    double length = 0.0;
    try {
        length = GCPnts_AbscissaPoint::Length(curve, first, last, 1e-7);
    } catch (...) {
        length = 0.0;
    }
    const double step = std::max(maxStep, 1e-3);
    int segments = 1;
    if (length > 1e-9)
        segments = static_cast<int>(std::ceil(length / step));
    else
        segments = 8;   // 退化参数区间仍给出可用点列
    segments = std::clamp(segments, 1, 5000);

    out.reserve(static_cast<std::size_t>(segments) + 1);
    for (int i = 0; i <= segments; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(segments);
        const gp_Pnt p = curve.Value(first + (last - first) * t);
        appendUnique(out, {p.X(), p.Y(), p.Z()});
    }
    return out;
}

std::vector<Vec3> sampleWire3d(const TopoDS_Wire& wire, double maxStep) {
    std::vector<Vec3> out;
    if (wire.IsNull())
        return out;

    BRepTools_WireExplorer explorer(wire);
    for (; explorer.More(); explorer.Next()) {
        const TopoDS_Edge edge = explorer.Current();
        std::vector<Vec3> points = sampleEdge3d(edge, maxStep);
        if (explorer.Orientation() == TopAbs_REVERSED)
            std::reverse(points.begin(), points.end());
        for (const auto& p : points)
            appendUnique(out, p);
    }

    // 闭合环去掉重复的末点（2D 折线约定：不重复首点）。
    const bool closed = out.size() > 2 && distance(out.front(), out.back()) < 1e-5;
    if (closed)
        out.pop_back();
    return out;
}

std::vector<Vec2> projectTo2d(const std::vector<Vec3>& points, const Frame& frame) {
    std::vector<Vec2> out;
    out.reserve(points.size());
    for (const auto& p : points)
        out.push_back(frame.toLocal2d(p));
    return out;
}

bool wirePolygon2d(const TopoDS_Wire& wire, const Frame& frame, double maxStep,
                   std::vector<Vec2>& polygon, bool& closed) {
    // sampleWire3d 会去掉闭合环重复的末点，因此不能只靠首末点判断闭合；
    // 先用拓扑属性判断，再兼容开放环首末点重合的情况。
    closed = BRep_Tool::IsClosed(wire);
    const std::vector<Vec3> points = sampleWire3d(wire, maxStep);
    if (points.size() < 2)
        return false;
    polygon = projectTo2d(points, frame);
    if (!closed && distance(points.front(), points.back()) < 1e-5)
        closed = true;
    if (closed && polygon.size() > 3 &&
        distance(polygon.front(), polygon.back()) < 1e-7) {
        polygon.pop_back();
    }
    return polygon.size() >= 2;
}

} // namespace camx::cam
