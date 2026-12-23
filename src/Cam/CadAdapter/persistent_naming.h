#pragma once

// 持久化几何命名（方案 §3.2）。
//
// 方案要求：几何引用不得使用 OCCT 运行期遍历序号。这里用「类型 + 度量 + 重心 +
// 方向」构造几何签名 GeometryId；重新导入同一文件后可恢复引用。
// 签名不保证在模型修改后仍然有效（模型版本变化时由上层标记工序过期）。

#include "Cam/CadAdapter/cad_model.h"

#include <string>

namespace camx::cam {

struct ShapeSignature {
    SubShapeType type = SubShapeType::Face;
    double measure = 0.0;      // 面积/长度/体积
    Vec3 center;               // 重心
    Vec3 direction;            // 面法向 / 线段方向
    bool valid = false;
};

// 计算子形状签名并编码为 GeometryId 字符串。
ShapeSignature shapeSignature(const TopoDS_Shape& shape, SubShapeType type);
std::string encodeSignature(const ShapeSignature& signature);
bool decodeSignature(const GeometryId& id, ShapeSignature& signature);

// 重新导入后匹配签名。tolerance 为重心距离容差（mm），measure 用相对/绝对混合容差。
bool signaturesMatch(const ShapeSignature& a, const ShapeSignature& b,
                     double tolerance = 0.05);

// 在模型中解析引用：优先使用本会话 runtimeIndex，否则按 geometryId 签名匹配。
// 返回子形状在当前模型中的索引；-1 表示无法解析。
int resolveReference(const CadModel& model, const GeometryReference& reference,
                     double tolerance = 0.05);

// 为模型中的某个面生成持久引用。
GeometryReference makeFaceReference(const CadModel& model, int faceIndex);

} // namespace camx::cam
