#pragma once

// 平面加工区域提取（方案 §7.1）。
//
// 从平面面（可选带孔）得到：局部坐标系、外环/内环 2D 折线、材料面积。
// 外环统一为逆时针、内环为顺时针；坐标系 Z 轴取朝上法向（水平面时即 +Z）。

#include "Cam/Core/cam_types.h"

#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

#include <vector>

namespace camx::cam {

struct PlanarContour {
    std::vector<Vec2> points;
    bool isOuter = false;
    bool closed = true;

    double signedArea() const;
};

struct PlanarRegion {
    Frame frame;
    TopoDS_Face face;
    std::vector<PlanarContour> contours;
    double area = 0.0;   // 材料面积（外环 - 内环）

    bool valid() const { return !face.IsNull() && !contours.empty(); }
    const PlanarContour* outer() const;
    std::vector<Vec2> outerPoints() const;
    std::vector<std::vector<Vec2>> holePoints() const;
    std::vector<std::vector<Vec2>> allLoops() const;   // 外环在前
    std::vector<std::vector<Vec2>> allClosedLoops() const;
};

// 从平面面提取区域（非平面返回 false）。
bool extractPlanarRegion(const TopoDS_Face& face, PlanarRegion& region,
                         double maxStep = 0.1);

// 提取形状中所有平面面。
std::vector<PlanarRegion> extractPlanarRegions(const TopoDS_Shape& shape,
                                               double maxStep = 0.1);

// 为平面面构造加工用的局部坐标系：原点取平面位置，Z 朝上（水平面）。
bool planarFrame(const TopoDS_Face& face, Frame& frame);

} // namespace camx::cam
