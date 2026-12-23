#pragma once

// OCCT 拓扑查询辅助（Qt-free）。

#include "Cam/Core/cam_math.h"

#include <TopAbs_ShapeEnum.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Circ.hxx>
#include <gp_Pln.hxx>

#include <vector>

namespace camx::cam::topology {

std::vector<TopoDS_Shape> subShapes(const TopoDS_Shape& shape, TopAbs_ShapeEnum type);
TopoDS_Shape compound(const std::vector<TopoDS_Shape>& shapes);

std::vector<TopoDS_Face> faces(const TopoDS_Shape& shape);
std::vector<TopoDS_Edge> edges(const TopoDS_Shape& shape);
std::vector<TopoDS_Wire> wires(const TopoDS_Shape& shape);

bool isPlanarFace(const TopoDS_Face& face);
bool planeOfFace(const TopoDS_Face& face, gp_Pln& plane);

// 面参数域中点处的法向（单位化，未按面朝向翻转）。
Vec3 faceNormal(const TopoDS_Face& face, double u = 0.5, double v = 0.5);
// 与面朝向一致的法向。
Vec3 faceOrientedNormal(const TopoDS_Face& face);

double faceArea(const TopoDS_Face& face);
Vec3 faceCenterOfMass(const TopoDS_Face& face);

// 外环 + 内环（孔）。
TopoDS_Wire outerWire(const TopoDS_Face& face);
std::vector<TopoDS_Wire> allWires(const TopoDS_Face& face);

bool horizontalFace(const TopoDS_Face& face, double tolerance = 1e-6);

bool shapeBounds(const TopoDS_Shape& shape, Vec3& minimum, Vec3& maximum);
double shapeArea(const TopoDS_Shape& shape);
double shapeVolume(const TopoDS_Shape& shape);

bool edgeIsCircle(const TopoDS_Edge& edge);
bool circleOfEdge(const TopoDS_Edge& edge, gp_Circ& circle);

bool wireClosed(const TopoDS_Wire& wire);
double wireLength(const TopoDS_Wire& wire);

} // namespace camx::cam::topology
