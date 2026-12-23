#pragma once

// 运行期 CAD 模型（OCCT 层）。持久化只保存路径/名称/版本，
// TopoDS_Shape 不进入 CamProject（方案 §3.1）。

#include "Cam/Core/cam_types.h"

#include <TopoDS_Shape.hxx>

#include <cstdint>
#include <string>
#include <vector>

namespace camx::cam {

struct CadModel {
    ModelId id;
    std::string name;
    std::string sourceFile;
    TopoDS_Shape shape;
    std::uint64_t geometryVersion = 1;

    // 子形状索引（顺序稳定，仅本会话有效）。持久化引用见 persistent_naming。
    std::vector<TopoDS_Shape> vertices;
    std::vector<TopoDS_Shape> edges;
    std::vector<TopoDS_Shape> wires;
    std::vector<TopoDS_Shape> faces;
    std::vector<TopoDS_Shape> shells;
    std::vector<TopoDS_Shape> solids;

    void rebuildIndexes();
    bool empty() const { return shape.IsNull(); }

    int count(SubShapeType type) const;
    const TopoDS_Shape& subShape(SubShapeType type, int index) const;
};

} // namespace camx::cam
