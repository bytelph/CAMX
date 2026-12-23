#include "Cam/Geometry/planar_region.h"

#include "Cam/CadAdapter/topology.h"
#include "Cam/Geometry/curve_sampling.h"

#include <TopoDS.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cmath>

namespace camx::cam {

double PlanarContour::signedArea() const {
    if (points.size() < 3)
        return 0.0;
    double a = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const Vec2& p = points[i];
        const Vec2& q = points[(i + 1) % points.size()];
        a += p.cross(q);
    }
    return 0.5 * a;
}

const PlanarContour* PlanarRegion::outer() const {
    for (const auto& c : contours)
        if (c.isOuter)
            return &c;
    return contours.empty() ? nullptr : &contours.front();
}

std::vector<Vec2> PlanarRegion::outerPoints() const {
    const PlanarContour* o = outer();
    return o ? o->points : std::vector<Vec2>{};
}

std::vector<std::vector<Vec2>> PlanarRegion::holePoints() const {
    std::vector<std::vector<Vec2>> out;
    for (const auto& c : contours)
        if (!c.isOuter)
            out.push_back(c.points);
    return out;
}

std::vector<std::vector<Vec2>> PlanarRegion::allLoops() const {
    std::vector<std::vector<Vec2>> out;
    for (const auto& c : contours)
        out.push_back(c.points);
    return out;
}

std::vector<std::vector<Vec2>> PlanarRegion::allClosedLoops() const {
    std::vector<std::vector<Vec2>> out;
    for (const auto& c : contours)
        if (c.closed && c.points.size() >= 3)
            out.push_back(c.points);
    return out;
}

bool planarFrame(const TopoDS_Face& face, Frame& frame) {
    gp_Pln plane;
    if (!topology::planeOfFace(face, plane))
        return false;
    const gp_Ax3 ax = plane.Position();
    const gp_Pnt o = ax.Location();
    const gp_Dir dz = ax.Direction();
    const gp_Dir dx = ax.XDirection();

    Vec3 z{dz.X(), dz.Y(), dz.Z()};
    // 加工区域统一取朝上方向；底面（法向 -Z）也用 +Z，刀轴始终朝下。
    if (z.z < -0.5)
        z = -z;
    Vec3 x{dx.X(), dx.Y(), dx.Z()};
    x = x - z * x.dot(z);
    if (x.lengthSquared() < 1e-12) {
        const Vec3 ref = std::abs(z.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
        x = ref - z * ref.dot(z);
    }
    frame.origin = {o.X(), o.Y(), o.Z()};
    frame.zAxis = z.normalized();
    frame.xAxis = x.normalized();
    frame.yAxis = frame.zAxis.cross(frame.xAxis).normalized();
    return true;
}

bool extractPlanarRegion(const TopoDS_Face& face, PlanarRegion& region, double maxStep) {
    if (face.IsNull() || !topology::isPlanarFace(face))
        return false;
    PlanarRegion result;
    if (!planarFrame(face, result.frame))
        return false;
    result.face = face;

    const TopoDS_Wire outerWire = topology::outerWire(face);
    const std::vector<TopoDS_Wire> wires = topology::allWires(face);
    if (wires.empty() && !outerWire.IsNull())
        return false;

    for (const auto& wire : wires) {
        std::vector<Vec2> polygon;
        bool closed = false;
        if (!wirePolygon2d(wire, result.frame, maxStep, polygon, closed))
            continue;
        if (polygon.size() < 3)
            continue;

        const bool isOuter = !outerWire.IsNull() && wire.IsSame(outerWire);
        double area = 0.0;
        for (std::size_t i = 0; i < polygon.size(); ++i)
            area += polygon[i].cross(polygon[(i + 1) % polygon.size()]);
        area *= 0.5;

        // 外环逆时针（正），孔顺时针（负）。
        if ((isOuter && area < 0.0) || (!isOuter && area > 0.0))
            std::reverse(polygon.begin(), polygon.end());

        PlanarContour contour;
        contour.points = std::move(polygon);
        contour.isOuter = isOuter;
        contour.closed = closed;
        result.contours.push_back(std::move(contour));
    }

    if (result.contours.empty())
        return false;

    result.area = 0.0;
    for (const auto& c : result.contours)
        result.area += c.signedArea();
    result.area = std::abs(result.area);
    region = std::move(result);
    return true;
}

std::vector<PlanarRegion> extractPlanarRegions(const TopoDS_Shape& shape, double maxStep) {
    std::vector<PlanarRegion> out;
    for (const auto& face : topology::faces(shape)) {
        PlanarRegion region;
        if (extractPlanarRegion(face, region, maxStep))
            out.push_back(std::move(region));
    }
    return out;
}

} // namespace camx::cam
