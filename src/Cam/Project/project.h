#pragma once

// 项目文档模型与持久化（方案 §3.1、§13 Project）。
//
// .ccpj 的 CAM 部分以 JSON 保存（几何仍由 CAD 模块以 BRep 存放）：
//   * 模型记录（路径/版本）而不是运行期 TopoDS_Shape；
//   * 几何引用使用 GeometryId 签名 + runtimeIndex=-1；
//   * 工序输入参数与已生成 CL 刀路都可恢复（方案 M0 验收）。

#include "Cam/Core/cam_types.h"
#include "Cam/Kinematics/machine.h"
#include "Cam/Operation/operation.h"

#include <cstdint>
#include <string>
#include <vector>

namespace camx::cam {

struct CamProject {
    std::string format = "CAMX-CAM";
    std::uint32_t dataVersion = 0;
    std::string id = "PROJECT1";
    std::string name = "未命名项目";
    std::string description;

    std::vector<CadModelRecord> models;
    WorkpieceDefinition workpiece;
    std::vector<SetupRecord> setups;

    MachineDefinition machine = MachineDefinition::threeAxisMill();
    std::string postName = "generic_fanuc";

    std::vector<Operation> operations;
    std::uint64_t revision = 1;
};

// —— 项目 ——
std::string toJson(const CamProject& project);
bool fromJson(const std::string& text, CamProject& project, std::string* error = nullptr);

bool saveProjectFile(const std::string& path, const CamProject& project,
                     std::string* error = nullptr);
bool loadProjectFile(const std::string& path, CamProject& project,
                     std::string* error = nullptr);

// —— 单项（供 GUI/测试/部分保存使用）——
std::string toJson(const Toolpath& path);
bool fromJson(const std::string& text, Toolpath& path, std::string* error = nullptr);

std::string toJson(const Operation& operation);
bool fromJson(const std::string& text, Operation& operation, std::string* error = nullptr);

} // namespace camx::cam
