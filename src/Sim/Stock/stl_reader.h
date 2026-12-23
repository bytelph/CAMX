#pragma once

// STL 三角网格读取(binary / ASCII)。Qt-free / OCCT-free。
// binary 以文件大小 84 + 50×三角形数识别(不依赖 80 字节头是否以 "solid" 开头);
// ASCII 读取所有 "vertex x y z" 三元组。

#include "Sim/Common/sim_types.h"

#include <filesystem>
#include <string>

namespace camx::sim {

struct StlReadResult {
    bool ok = false;
    std::string error;
    TriMesh mesh;
};

StlReadResult readStlFile(const std::string& path);
StlReadResult readStlFile(const std::filesystem::path& path);

} // namespace camx::sim
