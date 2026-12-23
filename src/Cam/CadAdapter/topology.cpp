#include "Cam/CadAdapter/topology.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <cmath>

namespace camx::cam::topology {

std::vector<TopoDS_Shape> subShapes(const TopoDS_Shape& shape, TopAbs_ShapeEnum type) {
    std::vector<TopoDS_Shape> out;
    if (shape.IsNull())
        return out;
    TopExp_Explorer explorer(shape, type);
    for (; explorer.More(); explorer.Next())
        out.push_back(explorer.Current());
    return out;
}

TopoDS_Shape compound(const std::vector<TopoDS_Shape>& shapes) {
    TopoDS_Compound c;
    BRep_Builder builder;
    builder.MakeCompound(c);
    for (const auto& s : shapes)
        if (!s.IsNull())
            builder.Add(c, s);
    return c;
}

std::vector<TopoDS_Face> faces(const TopoDS_Shape& shape) {
    std::vector<TopoDS_Face> out;
    TopExp_Explorer explorer(shape, TopAbs_FACE);
    for (; explorer.More(); explorer.Next())
        out.push_back(TopoDS::Face(explorer.Current()));
    return out;
}

std::vector<TopoDS_Edge> edges(const TopoDS_Shape& shape) {
    std::vector<TopoDS_Edge> out;
    TopExp_Explorer explorer(shape, TopAbs_EDGE);
    for (; explorer.More(); explorer.Next())
        out.push_back(TopoDS::Edge(explorer.Current()));
    return out;
}

std::vector<TopoDS_Wire> wires(const TopoDS_Shape& shape) {
    std::vector<TopoDS_Wire> out;
    TopExp_Explorer explorer(shape, TopAbs_WIRE);
    for (; explorer.More(); explorer.Next())
        out.push_back(TopoDS::Wire(explorer.Current()));
    return out;
}

bool isPlanarFace(const TopoDS_Face& face) {
    if (face.IsNull())
        return false;
    BRepAdaptor_Surface surface(face);
    return surface.GetType() == GeomAbs_Plane;
}

bool planeOfFace(const TopoDS_Face& face, gp_Pln& plane) {
    if (!isPlanarFace(face))
        return false;
    BRepAdaptor_Surface surface(face);
    plane = surface.Plane();
    return true;
}

Vec3 faceNormal(const TopoDS_Face& face, double u, double v) {
    if (face.IsNull())
        return {0.0, 0.0, 1.0};
    BRepAdaptor_Surface surface(face);
    const double u1 = surface.FirstUParameter();
    const double u2 = surface.LastUParameter();
    const double v1 = surface.FirstVParameter();
    const double v2 = surface.LastVParameter();
    const double um = u1 + (u2 - u1) * u;
    const double vm = v1 + (v2 - v1) * v;
    gp_Pnt p;
    gp_Vec du, dv;
    surface.D1(um, vm, p, du, dv);
    const gp_Vec n = du.Crossed(dv);
    Vec3 out{n.X(), n.Y(), n.Z()};
    if (out.lengthSquared() < 1e-24) {
        // 退化参数点：平面直接取平面轴。
        if (surface.GetType() == GeomAbs_Plane) {
            const gp_Dir axis = surface.Plane().Axis().Direction();
            out = {axis.X(), axis.Y(), axis.Z()};
        } else {
            out = {0.0, 0.0, 1.0};
        }
    }
    return out.normalized();
}

Vec3 faceOrientedNormal(const TopoDS_Face& face) {
    Vec3 n = faceNormal(face);
    if (face.Orientation() == TopAbs_REVERSED)
        n = -n;
    return n;
}

double faceArea(const TopoDS_Face& face) {
    if (face.IsNull())
        return 0.0;
    GProp_GProps props;
    BRepGProp::SurfaceProperties(face, props);
    return props.Mass();
}

Vec3 faceCenterOfMass(const TopoDS_Face& face) {
    if (face.IsNull())
        return {};
    GProp_GProps props;
    BRepGProp::SurfaceProperties(face, props);
    const gp_Pnt c = props.CentreOfMass();
    return {c.X(), c.Y(), c.Z()};
}

TopoDS_Wire outerWire(const TopoDS_Face& face) {
    if (face.IsNull())
        return {};
    return BRepTools::OuterWire(face);
}

std::vector<TopoDS_Wire> allWires(const TopoDS_Face& face) {
    return wires(face);
}

bool horizontalFace(const TopoDS_Face& face, double tolerance) {
    if (!isPlanarFace(face))
        return false;
    const Vec3 n = faceNormal(face);
    return std::abs(n.z) >= 1.0 - tolerance;
}

bool shapeBounds(const TopoDS_Shape& shape, Vec3& minimum, Vec3& maximum) {
    if (shape.IsNull())
        return false;
    Bnd_Box box;
    BRepBndLib::Add(shape, box);
    if (box.IsVoid())
        return false;
    const gp_Pnt lo = box.CornerMin();
    const gp_Pnt hi = box.CornerMax();
    minimum = {lo.X(), lo.Y(), lo.Z()};
    maximum = {hi.X(), hi.Y(), hi.Z()};
    return true;
}

double shapeArea(const TopoDS_Shape& shape) {
    if (shape.IsNull())
        return 0.0;
    GProp_GProps props;
    BRepGProp::SurfaceProperties(shape, props);
    return props.Mass();
}

double shapeVolume(const TopoDS_Shape& shape) {
    if (shape.IsNull())
        return 0.0;
    GProp_GProps props;
    BRepGProp::VolumeProperties(shape, props);
    return props.Mass();
}

bool edgeIsCircle(const TopoDS_Edge& edge) {
    if (edge.IsNull())
        return false;
    BRepAdaptor_Curve curve(edge);
    return curve.GetType() == GeomAbs_Circle;
}

bool circleOfEdge(const TopoDS_Edge& edge, gp_Circ& circle) {
    if (!edgeIsCircle(edge))
        return false;
    BRepAdaptor_Curve curve(edge);
    circle = curve.Circle();
    return true;
}

bool wireClosed(const TopoDS_Wire& wire) {
    if (wire.IsNull())
        return false;
    return BRep_Tool::IsClosed(wire);
}

double wireLength(const TopoDS_Wire& wire) {
    if (wire.IsNull())
        return 0.0;
    GProp_GProps props;
    BRepGProp::LinearProperties(wire, props);
    return props.Mass();
}

} // namespace camx::cam::topology
