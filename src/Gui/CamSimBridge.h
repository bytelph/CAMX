#pragma once

// CAM 刀路 → SIM 材料去除仿真输入（Layer 2 直接位姿桥，Qt-free）。
//
// 把 CAM 内核的 Toolpath（工件坐标 CL 刀路，ToolPose 带 TCP + 刀轴）采样为 SIM 的
// 工件坐标位姿流（camx::sim::ToolPose），并把切削运动打包成 camx::sim::MachineCutSegment，
// 交给现有的 SimulationController::startMachineCutting / MachineCuttingJob 做材料去除。
// 本文件只依赖 camx_cam_core 与 camx_sim，可被 GUI / MCP / headless 复用。

#include "Cam/Toolpath/toolpath.h"
#include "Sim/Machine/machine_cutting.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Render/stock_display_mesh.h"

#include <memory>
#include <string>
#include <vector>

namespace camx::gui {

// 一次 CAM→SIM 切削转换的完整输入（对齐 SimulationController::startMachineCutting 形参）。
struct CamSimCuttingInput {
    std::shared_ptr<const camx::sim::TriMesh> stockMesh;                 // 工件坐标系闭合毛坯
    std::vector<camx::sim::MachineCutSegment> segments;                  // 切削运动段（相邻采样对）
    std::vector<int> segmentSamples;                                     // 与 segments 对齐的采样下标
    int totalSamples = 0;                                                // 轨迹采样总数
    std::vector<camx::sim::ToolPose> samplePoses;                        // 每采样工件坐标刀具位姿
    std::vector<std::shared_ptr<const camx::sim::TriMesh>> sampleToolMeshes; // 每采样显示刀具网格
    std::string error;                                                   // 非空即失败原因

    bool ok() const {
        return error.empty() && stockMesh && totalSamples > 1 && !samplePoses.empty();
    }
};

// 把同一工序的若干条 CAM 刀路（operation.result.toolpaths，或导入的 APT 刀路）合并转换为
// SIM 机床切削输入。toolpaths 需非空且至少含一段几何。
//
//   toolDiameter / toolCornerRadius / toolCuttingLength —— 来自 Operation.tool 或 APT TLDATA；
//   hasStockBox / stockMin / stockMax —— 来自 CamProject.workpiece；无毛坯盒时按刀路 AABB + 余量生成；
//   startToolAxis —— 首段起点刀轴（APT 导入刀路用起始刀位点 ijk，其余用 +Z）。
CamSimCuttingInput buildCamSimCuttingInput(
    const std::vector<camx::cam::Toolpath>& toolpaths, double toolDiameter,
    double toolCornerRadius, double toolCuttingLength, bool hasStockBox,
    const camx::cam::Vec3& stockMin, const camx::cam::Vec3& stockMax,
    const camx::cam::Vec3& startToolAxis = camx::cam::Vec3{0.0, 0.0, 1.0});

} // namespace camx::gui
