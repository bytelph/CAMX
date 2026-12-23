#pragma once

// 曲线/环采样为折线（OCCT 层）。
//
// P1 阶段所有轮廓统一按弦高/最大步长离散成折线，后续可在 Toolpath 层
// 对识别出的圆/圆弧恢复 ArcGeometry（keepArcs）。

#include "Cam/Core/cam_math.h"

#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>

#include <vector>

namespace camx::cam {

// 采样单条边（3D 点，含首末端点）。
std::vector<Vec3> sampleEdge3d(const TopoDS_Edge& edge, double maxStep = 0.1);

// 按环顺序采样整条 wire，自动处理方向并去重；闭合环不重复首点。
std::vector<Vec3> sampleWire3d(const TopoDS_Wire& wire, double maxStep = 0.1);

// 投影到局部平面坐标（frame.toLocal2d）。
std::vector<Vec2> projectTo2d(const std::vector<Vec3>& points, const Frame& frame);

// 采样闭合/开放环到 2D 折线；closed 表示首尾是否重合。
bool wirePolygon2d(const TopoDS_Wire& wire, const Frame& frame, double maxStep,
                   std::vector<Vec2>& polygon, bool& closed);

} // namespace camx::cam
