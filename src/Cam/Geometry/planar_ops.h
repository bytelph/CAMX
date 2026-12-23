#pragma once

// 平面区域布尔/偏置/环分类（OCCT 层，方案 §7.1）。
//
// 2D 偏置通过 BRepOffsetAPI_MakeOffset 在平面上执行；方向符号在不同 OCCT
// 版本/环朝向下不一致，因此对外提供「向内缩 / 向外扩」语义并按面积自动判定。

#include "Cam/Core/cam_math.h"

#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

#include <vector>

namespace camx::cam {

enum class PlanarBoolean { Cut, Fuse, Common };

struct PlanarFaceLoops {
    std::vector<Vec2> outer;
    std::vector<std::vector<Vec2>> holes;
};

double polygonSignedArea(const std::vector<Vec2>& polygon);
bool pointInPolygon(const Vec2& p, const std::vector<Vec2>& polygon);
double loopsMaterialArea(const std::vector<std::vector<Vec2>>& loops);

// 按嵌套深度区分多个外环及其孔（支持一个面上有多块不相连区域）。
std::vector<PlanarFaceLoops> classifyLoops(const std::vector<std::vector<Vec2>>& loops);

// 由 2D 环构造平面面（点必须在 frame 平面内）。
TopoDS_Face makePlanarFace(const Frame& frame, const std::vector<Vec2>& outer,
                           const std::vector<std::vector<Vec2>>& holes = {});
TopoDS_Face makePlanarFace(const Frame& frame, const PlanarFaceLoops& loops);

// 偏置平面面轮廓；loops 为结果的 2D 折线（可能包含多个区域）。
bool offsetFaceLoops(const TopoDS_Face& face, const Frame& frame, double delta,
                     std::vector<std::vector<Vec2>>& loops, double maxStep = 0.1);

// 语义化偏置：delta>0 时 shrink = 向内缩，grow = 向外扩（单位 mm）。
bool shrinkLoops(const Frame& frame, const std::vector<std::vector<Vec2>>& loops, double delta,
                 std::vector<std::vector<Vec2>>& out, double maxStep = 0.1);
bool growLoops(const Frame& frame, const std::vector<std::vector<Vec2>>& loops, double delta,
               std::vector<std::vector<Vec2>>& out, double maxStep = 0.1);

// 用平面面做布尔，返回结果形状（可能是 compound）。
bool booleanPlanarFaces(const TopoDS_Face& a, const TopoDS_Face& b, PlanarBoolean op,
                        TopoDS_Shape& result);

// 把任意平面形状（边/环集合）按环分组采样为 2D 折线。
std::vector<std::vector<Vec2>> planarShapeToLoops(const TopoDS_Shape& shape,
                                                  const Frame& frame, double maxStep = 0.1);

} // namespace camx::cam
