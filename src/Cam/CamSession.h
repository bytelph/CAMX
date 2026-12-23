#pragma once

// CAM 会话：项目 + 运行期模型 + 工序生成 + NC 导出（方案 §13）。
//
// GUI / MCP / headless 都可以直接持有 CamSession；它不依赖 Qt。
// 模型按路径懒加载：项目文件只保存路径，generate 前再导入 BRep。

#include "Cam/CadAdapter/cad_model.h"
#include "Cam/Operation/operation_manager.h"
#include "Cam/Postprocessor/postprocessor.h"
#include "Cam/Project/project.h"

#include <map>
#include <string>
#include <vector>

namespace camx::cam {

class CamSession {
public:
    CamSession() = default;

    CamProject& project() { return m_project; }
    const CamProject& project() const { return m_project; }

    // —— 模型 ——
    bool importModelFile(const std::string& path, std::string* error = nullptr,
                         ModelId* importedId = nullptr);
    bool removeModel(const ModelId& modelId);
    const CadModel* model(const ModelId& modelId) const;
    CadModel* model(const ModelId& modelId);
    std::vector<ModelId> modelIds() const;

    // —— 工序 ——
    Operation& addOperation(OperationType type, const ModelId& modelId,
                            const ToolDefinition& tool, const std::string& name = {});
    bool removeOperation(const OperationId& operationId);
    Operation* findOperation(const OperationId& operationId);

    StrategyResult generateOperation(Operation& operation, std::string* error = nullptr);
    StrategyResult generateOperation(const OperationId& operationId,
                                     std::string* error = nullptr);
    bool generateAll(std::string* error = nullptr);

    // —— 项目持久化 ——
    bool saveProject(const std::string& path, std::string* error = nullptr) const;
    bool loadProject(const std::string& path, std::string* error = nullptr);

    // —— NC 导出 ——
    std::string exportNc(const std::vector<OperationId>& order = {},
                         const PostOptions& options = {}, std::string* error = nullptr) const;
    bool exportNcFile(const std::string& path, const std::vector<OperationId>& order = {},
                      const PostOptions& options = {}, std::string* error = nullptr) const;

    // —— 机床/毛坯 ——
    void setMachine(const MachineDefinition& machine) { m_project.machine = machine; }
    const MachineDefinition& machine() const { return m_project.machine; }
    void setWorkpieceStock(const Vec3& minimum, const Vec3& maximum);

private:
    bool ensureModel(const ModelId& modelId, std::string* error);
    ModelId modelIdForOperation(const Operation& operation) const;
    CadModel* modelForOperation(const Operation& operation, std::string* error);
    void syncModelRecord(const CadModel& model);
    bool uniqueModelId(std::string& id) const;

    std::map<ModelId, CadModel> m_models;
    CamProject m_project;
    OperationManager m_manager;
};

} // namespace camx::cam
