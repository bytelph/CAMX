#pragma once

// CAD 文件导入/导出（STEP / IGES / BREP）。Qt-free，供 GUI、MCP、批处理共用。

#include "Cam/CadAdapter/cad_model.h"

#include <string>

namespace camx::cam {

struct CadImportOptions {
    std::string modelId;       // 为空时由文件名派生
    std::string displayName;   // 为空时取文件名
};

// 按扩展名自动选择读取器；成功后重建子形状索引并填写 sourceFile。
bool importCadFile(const std::string& path, CadModel& model,
                   const CadImportOptions& options = {},
                   std::string* error = nullptr);

bool exportCadBrep(const std::string& path, const TopoDS_Shape& shape,
                   std::string* error = nullptr);
bool exportCadStep(const std::string& path, const TopoDS_Shape& shape,
                   std::string* error = nullptr);

bool isSupportedCadFile(const std::string& path);

// 由路径派生模型 ID / 显示名（不含目录，去扩展名）。
std::string modelIdFromPath(const std::string& path);
std::string modelNameFromPath(const std::string& path);

} // namespace camx::cam
