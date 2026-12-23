#pragma once

// 工序对象与参数（方案 §6）。
//
// 公共切削参数（CuttingParameters）与工序专用参数（OperationParameters）分离；
// UI 参数对象与算法参数对象之间通过显式映射（CamController / Project 序列化）连接。

#include "Cam/Core/cam_types.h"
#include "Cam/Tool/tool_definition.h"
#include "Cam/Toolpath/toolpath.h"

#include <string>
#include <vector>

namespace camx::cam {

enum class OperationType {
    FaceMillingZigzag,
    FaceMillingOneWay,
    FaceMillingCenter,
    PlanarProfile,
    Pocket,
    ZLevelRoughing,
    ZLevelFinishing,
    Drilling,
    DeepDrilling,
    Custom
};

inline const char* operationTypeName(OperationType t) {
    switch (t) {
    case OperationType::FaceMillingZigzag: return "mill_planar.face_zigzag";
    case OperationType::FaceMillingOneWay: return "mill_planar.face_oneway";
    case OperationType::FaceMillingCenter: return "mill_planar.face_center";
    case OperationType::PlanarProfile: return "mill_planar.profile";
    case OperationType::Pocket: return "mill_planar.pocket";
    case OperationType::ZLevelRoughing: return "mill_contour.zlevel_roughing";
    case OperationType::ZLevelFinishing: return "mill_contour.zlevel_finishing";
    case OperationType::Drilling: return "hole_making.drill";
    case OperationType::DeepDrilling: return "hole_making.deep_drill";
    case OperationType::Custom: return "custom";
    }
    return "custom";
}

inline const char* operationDisplayName(OperationType t) {
    switch (t) {
    case OperationType::FaceMillingZigzag: return "面铣-往复";
    case OperationType::FaceMillingOneWay: return "面铣-单向";
    case OperationType::FaceMillingCenter: return "面铣-中间刀路";
    case OperationType::PlanarProfile: return "2D 平面轮廓";
    case OperationType::Pocket: return "腔铣";
    case OperationType::ZLevelRoughing: return "型腔铣（分层粗加工）";
    case OperationType::ZLevelFinishing: return "等高精加工";
    case OperationType::Drilling: return "钻孔";
    case OperationType::DeepDrilling: return "深孔钻";
    case OperationType::Custom: return "自定义工序";
    }
    return "工序";
}

inline OperationType operationTypeFromName(const std::string& name,
                                           OperationType fallback = OperationType::FaceMillingZigzag) {
    if (name == "mill_planar.face_zigzag") return OperationType::FaceMillingZigzag;
    if (name == "mill_planar.face_oneway") return OperationType::FaceMillingOneWay;
    if (name == "mill_planar.face_center") return OperationType::FaceMillingCenter;
    if (name == "mill_planar.profile") return OperationType::PlanarProfile;
    if (name == "mill_planar.pocket") return OperationType::Pocket;
    if (name == "mill_contour.zlevel_roughing") return OperationType::ZLevelRoughing;
    if (name == "mill_contour.zlevel_finishing") return OperationType::ZLevelFinishing;
    if (name == "hole_making.drill") return OperationType::Drilling;
    if (name == "hole_making.deep_drill") return OperationType::DeepDrilling;
    if (name == "custom") return OperationType::Custom;
    return fallback;
}

enum class MillingPattern { Zigzag, OneWay, ContourParallel };
enum class ProfileSide { Outside, Inside };

// 工序专用参数。不是每个字段都对所有工序有意义；未使用的字段保持默认值。
struct OperationParameters {
    // —— 平面/型腔公共 ——
    MillingPattern pattern = MillingPattern::Zigzag;
    double stepover = 0.0;          // mm；<=0 时取 0.5 * 刀具直径
    double stepdown = 1.0;          // mm
    double stockAllowanceXY = 0.0;  // mm
    double stockAllowanceZ = 0.0;   // mm
    double cutAngle = 0.0;          // rad，扫描线相对 X 轴方向

    double topZ = 0.0;              // 缺省由区域顶面决定
    double bottomZ = 0.0;           // 缺省由区域底面/加工深度决定
    bool useRegionLevels = true;    // true：由 MachiningRegion 的 top/bottom 决定

    bool climbMilling = true;
    bool includeHoles = true;       // 轮廓/腔铣是否包含内孔
    bool keepArcs = true;           // 尽量保留圆弧

    double leadInLength = 0.0;      // mm，0 = 不单独插入
    double leadInRadius = 0.0;      // mm，>0 时用圆弧进刀
    double leadOutLength = 0.0;

    double safeZ = 10.0;            // 安全平面（绝对）
    double clearanceZ = 20.0;       // 初始/最终平面

    // —— 孔加工 ——
    double peckDepth = 0.0;         // mm，0 = 一次钻到底
    double dwell = 0.0;             // s
    bool useCannedCycle = true;
    double drillTipAngle = 118.0 * kPi / 180.0;

    // —— 等高精加工 ——
    double zTolerance = 0.01;       // mm，截面采样容差
    bool onlyClosedContours = false;

    // —— 进给限制 ——
    double maxFeedRate = 0.0;       // 0 = 不限制
};

// 工序的生命周期状态（方案 §6.2）。
enum class OperationState {
    New,
    OutOfDate,   // 输入版本变化
    Computing,
    Valid,
    Failed,
    Cancelled
};

inline const char* operationStateName(OperationState s) {
    switch (s) {
    case OperationState::New: return "new";
    case OperationState::OutOfDate: return "out_of_date";
    case OperationState::Computing: return "computing";
    case OperationState::Valid: return "valid";
    case OperationState::Failed: return "failed";
    case OperationState::Cancelled: return "cancelled";
    }
    return "new";
}

struct Operation {
    OperationId id;
    std::string name;
    OperationType type = OperationType::FaceMillingZigzag;

    bool enabled = true;

    ToolDefinition tool;
    ToolAssemblyInfo assembly;
    CuttingParameters cutting;
    OperationParameters params;

    // 加工区域（当前实现支持一个主区域；保留 vector 以兼容多区域工序）。
    std::vector<MachiningRegion> regions;

    ToolpathGroup result;

    std::uint64_t inputRevision = 1;
    std::uint64_t outputRevision = 0;
    OperationState state = OperationState::New;
    std::string statusMessage;
};

// 生成唯一工序 ID（进程内单调，避免依赖 UI）。
std::string makeOperationId();

// 工序类型默认参数（UI 新建工序与 JSON 缺字段时使用）。
OperationParameters defaultOperationParameters(OperationType type);

} // namespace camx::cam
