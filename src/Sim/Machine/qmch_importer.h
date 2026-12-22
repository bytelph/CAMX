#pragma once

// .qmch 机床定义导入器(Qt-free / 无第三方依赖)。
// 解析 qmch XML 与引用的 STL,产出 MachineDefinition、每部件合并显示网格与警告。

#include "Sim/Common/sim_types.h"
#include "Sim/Machine/machine_definition.h"

#include <filesystem>
#include <string>
#include <vector>

namespace camx::sim {

struct QmchImportResult {
    bool ok = false;
    std::string error;
    MachineDefinition definition;
    // 与 components 同序;无网格为空 TriMesh。各 STL 已按 ModelMatrix 预变换后合并。
    std::vector<TriMesh> componentMeshes;
    std::vector<std::string> warnings;
};

QmchImportResult importQmch(const std::filesystem::path& qmchPath);

} // namespace camx::sim
