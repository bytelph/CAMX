#pragma once

// CAM 公共对象模型（方案 §3、§4）——Qt-free / OCCT-free。
//
// 注意：持久化的几何引用不使用 OCCT 运行期遍历序号（方案 §3.2）。
//   * GeometryId 是几何签名（见 Cam/CadAdapter/persistent_naming），重导入后可恢复；
//   * runtimeIndex 只用于本次会话解析，写盘时恒为 -1。
// OCCT TopoDS_Shape 只存在于 Cam/CadAdapter/cad_model.h 的运行期 CadModel 中。

#include "Cam/Core/cam_math.h"

#include <cstdint>
#include <string>
#include <vector>

namespace camx::cam {

using ModelId = std::string;
using GeometryId = std::string;
using OperationId = std::string;
using ToolId = std::string;
using SetupId = std::string;
using MachineId = std::string;

enum class SubShapeType { Vertex = 0, Edge, Wire, Face, Shell, Solid };

inline const char* subShapeTypeName(SubShapeType t) {
    switch (t) {
    case SubShapeType::Vertex: return "vertex";
    case SubShapeType::Edge: return "edge";
    case SubShapeType::Wire: return "wire";
    case SubShapeType::Face: return "face";
    case SubShapeType::Shell: return "shell";
    case SubShapeType::Solid: return "solid";
    }
    return "unknown";
}

// 持久化几何引用。geometryId 为空时允许按 runtimeIndex 在当前会话内解析。
struct GeometryReference {
    ModelId modelId;
    GeometryId geometryId;
    SubShapeType type = SubShapeType::Face;
    int runtimeIndex = -1;   // 仅运行期；持久化时必须为 -1

    bool isPersistent() const { return !geometryId.empty(); }
};

struct GeometrySelection {
    std::vector<GeometryReference> selected;
    std::vector<GeometryReference> excluded;

    bool empty() const { return selected.empty(); }
};

// 加工区域类型（方案 §3.3）。
enum class RegionType {
    Planar,
    Pocket,
    Floor,
    Wall,
    Profile,
    Surface,
    Slot,
    Hole,
    Rotary,
    Tube,
    Impeller,
    Custom
};

inline const char* regionTypeName(RegionType t) {
    switch (t) {
    case RegionType::Planar: return "planar";
    case RegionType::Pocket: return "pocket";
    case RegionType::Floor: return "floor";
    case RegionType::Wall: return "wall";
    case RegionType::Profile: return "profile";
    case RegionType::Surface: return "surface";
    case RegionType::Slot: return "slot";
    case RegionType::Hole: return "hole";
    case RegionType::Rotary: return "rotary";
    case RegionType::Tube: return "tube";
    case RegionType::Impeller: return "impeller";
    case RegionType::Custom: return "custom";
    }
    return "custom";
}

// 加工区域是带语义的对象，不只是 Shape（方案 §3.3）。
// regionShape / 解析后的几何由 OCCT 层在运行时补充，不进入本结构。
struct MachiningRegion {
    std::string id;
    RegionType type = RegionType::Custom;

    GeometrySelection floors;
    GeometrySelection walls;
    GeometrySelection boundaries;
    GeometrySelection driveGeometry;

    Frame localCoordinateSystem;

    double topLevel = 0.0;
    double bottomLevel = 0.0;
    bool isClosed = false;
};

// 项目中的 CAD 模型记录（持久化部分，不含 TopoDS_Shape）。
struct CadModelRecord {
    ModelId id;
    std::string name;
    std::string sourceFile;
    std::uint64_t geometryVersion = 0;
};

// 工件定义：零件几何 + 毛坯几何（仅作为加工边界输入，方案 §3.1）。
struct WorkpieceDefinition {
    ModelId partModelId;
    ModelId stockModelId;
    bool hasStockBox = false;
    Vec3 stockMin;
    Vec3 stockMax;
};

// 工件坐标系 / 装夹方向。
struct WorkCoordinateSystem {
    SetupId setupId;
    std::string name = "G54";
    Frame frame;
};

struct SetupRecord {
    SetupId id;
    std::string name = "Setup 1";
    ModelId modelId;
    WorkCoordinateSystem wcs;
    std::string orientation;   // 例如 "Z+"，供 UI 显示
};

} // namespace camx::cam
