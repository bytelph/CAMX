#include "Cam/Geometry/hole_detection.h"

#include "Cam/CadAdapter/topology.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax1.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>

namespace camx::cam {

namespace {

bool cylinderNormalInward(const TopoDS_Face& face, const gp_Cylinder& cylinder) {
    // 取向后的面法向朝材料外：孔壁法向指向轴线，凸台法向背离轴线。
    BRepAdaptor_Surface surface(face);
    const double u1 = surface.FirstUParameter();
    const double u2 = surface.LastUParameter();
    const double v1 = surface.FirstVParameter();
    const double v2 = surface.LastVParameter();
    gp_Pnt p;
    gp_Vec du, dv;
    try {
        surface.D1(0.5 * (u1 + u2), 0.5 * (v1 + v2), p, du, dv);
    } catch (...) {
        return false;
    }
    Vec3 n{du.Crossed(dv).X(), du.Crossed(dv).Y(), du.Crossed(dv).Z()};
    if (face.Orientation() == TopAbs_REVERSED)
        n = -n;
    if (n.lengthSquared() < 1e-20)
        return false;

    const gp_Pnt loc = cylinder.Axis().Location();
    Vec3 radial{p.X() - loc.X(), p.Y() - loc.Y(), 0.0};
    if (radial.lengthSquared() < 1e-12)
        return true;
    return n.normalized().dot(radial.normalized()) < -0.1;
}

bool boundsOfFace(const TopoDS_Face& face, Vec3& lo, Vec3& hi) {
    Bnd_Box box;
    BRepBndLib::Add(face, box);
    if (box.IsVoid())
        return false;
    const gp_Pnt a = box.CornerMin();
    const gp_Pnt b = box.CornerMax();
    lo = {a.X(), a.Y(), a.Z()};
    hi = {b.X(), b.Y(), b.Z()};
    return true;
}

} // namespace

std::vector<HoleFeature> detectHolesInFaces(const std::vector<TopoDS_Face>& faces,
                                            double tolerance) {
    std::vector<HoleFeature> holes;
    const double tol = std::max(tolerance, 1e-4);

    for (const auto& face : faces) {
        if (face.IsNull())
            continue;
        BRepAdaptor_Surface surface(face);
        if (surface.GetType() != GeomAbs_Cylinder)
            continue;
        const gp_Cylinder cylinder = surface.Cylinder();
        const gp_Dir dir = cylinder.Axis().Direction();
        if (std::abs(dir.Z()) < 0.99)
            continue;   // P1 只识别竖直孔，斜孔/侧孔留给 multi-axis
        if (!cylinderNormalInward(face, cylinder))
            continue;

        Vec3 lo, hi;
        if (!boundsOfFace(face, lo, hi))
            continue;
        if (hi.z - lo.z < 1e-6)
            continue;

        const gp_Pnt loc = cylinder.Axis().Location();
        HoleFeature hole;
        hole.radius = cylinder.Radius();
        hole.diameter = 2.0 * hole.radius;
        hole.topZ = hi.z;
        hole.bottomZ = lo.z;
        hole.centerAtTop = {loc.X(), loc.Y(), hi.z};
        hole.axis = {0.0, 0.0, -1.0};
        hole.valid = true;

        // 合并同一轴线的分段圆柱（倒角/沉孔会产生多个面）。
        bool merged = false;
        for (auto& existing : holes) {
            const Vec2 da{existing.centerAtTop.x - hole.centerAtTop.x,
                          existing.centerAtTop.y - hole.centerAtTop.y};
            if (std::abs(existing.radius - hole.radius) > tol || da.length() > tol)
                continue;
            const bool overlapping = !(hole.topZ < existing.bottomZ - tol ||
                                       hole.bottomZ > existing.topZ + tol);
            if (!overlapping)
                continue;
            existing.topZ = std::max(existing.topZ, hole.topZ);
            existing.bottomZ = std::min(existing.bottomZ, hole.bottomZ);
            existing.centerAtTop.z = existing.topZ;
            merged = true;
            break;
        }
        if (!merged)
            holes.push_back(hole);
    }

    std::sort(holes.begin(), holes.end(), [](const HoleFeature& a, const HoleFeature& b) {
        if (std::abs(a.centerAtTop.y - b.centerAtTop.y) > 1e-6)
            return a.centerAtTop.y < b.centerAtTop.y;
        return a.centerAtTop.x < b.centerAtTop.x;
    });
    return holes;
}

std::vector<HoleFeature> detectHoles(const TopoDS_Shape& shape, double tolerance) {
    return detectHolesInFaces(topology::faces(shape), tolerance);
}

} // namespace camx::cam
