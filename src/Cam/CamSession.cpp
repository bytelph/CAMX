#include "Cam/CamSession.h"

#include "Cam/CadAdapter/cad_io.h"
#include "Cam/CadAdapter/topology.h"
#include "Cam/Kinematics/three_axis.h"

#include <filesystem>
#include <fstream>
#include <sstream>

namespace camx::cam {

namespace {

bool sameId(const std::vector<CadModelRecord>& records, const ModelId& id) {
    for (const auto& record : records)
        if (record.id == id)
            return true;
    return false;
}

std::string sanitizedProgramName(const std::string& name) {
    // 只保留 ASCII 字母/数字/下划线。中文名（如「面铣-往复 1」）会被剥成 "-1"，
    // 所以连字符也不保留，避免程序头注释看起来像负数。
    std::string out;
    for (unsigned char c : name) {
        if (std::isalnum(c) || c == '_')
            out.push_back(static_cast<char>(c));
    }
    return out.empty() ? std::string("CAMX") : out;
}

} // namespace

bool CamSession::uniqueModelId(std::string& id) const {
    if (id.empty())
        id = "MODEL1";
    if (m_models.find(id) == m_models.end() && !sameId(m_project.models, id))
        return true;
    const std::string base = id;
    for (int n = 2; n < 10000; ++n) {
        const std::string candidate = base + "_" + std::to_string(n);
        if (m_models.find(candidate) == m_models.end() &&
            !sameId(m_project.models, candidate)) {
            id = candidate;
            return true;
        }
    }
    return false;
}

bool CamSession::importModelFile(const std::string& path, std::string* error,
                                 ModelId* importedId) {
    CadModel imported;
    if (!importCadFile(path, imported, {}, error))
        return false;
    if (!uniqueModelId(imported.id)) {
        if (error) *error = "无法生成唯一模型 ID：" + imported.id;
        return false;
    }

    const ModelId id = imported.id;
    syncModelRecord(imported);
    m_models[id] = std::move(imported);

    if (m_project.workpiece.partModelId.empty()) {
        m_project.workpiece.partModelId = id;
        Vec3 lo, hi;
        if (topology::shapeBounds(m_models[id].shape, lo, hi)) {
            m_project.workpiece.hasStockBox = true;
            m_project.workpiece.stockMin = lo;
            m_project.workpiece.stockMax = hi;
        }
        if (m_project.setups.empty()) {
            SetupRecord setup;
            setup.id = "SETUP1";
            setup.name = "Setup 1";
            setup.modelId = id;
            setup.orientation = "Z+";
            setup.wcs.setupId = "SETUP1";
            setup.wcs.name = "G54";
            m_project.setups.push_back(setup);
        }
    }
    ++m_project.revision;
    if (importedId) *importedId = id;
    return true;
}

void CamSession::syncModelRecord(const CadModel& model) {
    for (auto& record : m_project.models) {
        if (record.id != model.id)
            continue;
        record.name = model.name;
        record.sourceFile = model.sourceFile;
        record.geometryVersion = model.geometryVersion;
        return;
    }
    CadModelRecord record;
    record.id = model.id;
    record.name = model.name;
    record.sourceFile = model.sourceFile;
    record.geometryVersion = model.geometryVersion;
    m_project.models.push_back(std::move(record));
}

bool CamSession::removeModel(const ModelId& modelId) {
    m_models.erase(modelId);
    m_project.models.erase(
        std::remove_if(m_project.models.begin(), m_project.models.end(),
                       [&](const CadModelRecord& record) { return record.id == modelId; }),
        m_project.models.end());
    if (m_project.workpiece.partModelId == modelId) {
        m_project.workpiece.partModelId =
            m_project.models.empty() ? std::string() : m_project.models.front().id;
    }
    ++m_project.revision;
    return true;
}

const CadModel* CamSession::model(const ModelId& modelId) const {
    const auto it = m_models.find(modelId);
    return it == m_models.end() ? nullptr : &it->second;
}

CadModel* CamSession::model(const ModelId& modelId) {
    const auto it = m_models.find(modelId);
    return it == m_models.end() ? nullptr : &it->second;
}

std::vector<ModelId> CamSession::modelIds() const {
    std::vector<ModelId> ids;
    for (const auto& record : m_project.models)
        ids.push_back(record.id);
    return ids;
}

bool CamSession::ensureModel(const ModelId& modelId, std::string* error) {
    if (m_models.find(modelId) != m_models.end())
        return true;
    const CadModelRecord* record = nullptr;
    for (const auto& candidate : m_project.models)
        if (candidate.id == modelId) {
            record = &candidate;
            break;
        }
    if (!record || record->sourceFile.empty()) {
        if (error) *error = "模型未加载且没有源文件：" + modelId;
        return false;
    }
    CadImportOptions options;
    options.modelId = record->id;
    options.displayName = record->name;
    CadModel loaded;
    std::string importError;
    if (!importCadFile(record->sourceFile, loaded, options, &importError)) {
        if (error) *error = "无法重新导入模型 " + modelId + "：" + importError;
        return false;
    }
    m_models[modelId] = std::move(loaded);
    return true;
}

ModelId CamSession::modelIdForOperation(const Operation& operation) const {
    if (!operation.regions.empty()) {
        const MachiningRegion& region = operation.regions.front();
        const GeometrySelection* selections[4] = {&region.floors, &region.walls,
                                                  &region.boundaries, &region.driveGeometry};
        for (const GeometrySelection* selection : selections) {
            for (const auto& ref : selection->selected) {
                if (!ref.modelId.empty())
                    return ref.modelId;
            }
        }
    }
    if (!m_project.workpiece.partModelId.empty())
        return m_project.workpiece.partModelId;
    if (!m_project.models.empty())
        return m_project.models.front().id;
    if (!m_models.empty())
        return m_models.begin()->first;
    return {};
}

CadModel* CamSession::modelForOperation(const Operation& operation, std::string* error) {
    const ModelId id = modelIdForOperation(operation);
    if (id.empty()) {
        if (error) *error = "工序没有关联模型";
        return nullptr;
    }
    if (!ensureModel(id, error))
        return nullptr;
    return model(id);
}

Operation& CamSession::addOperation(OperationType type, const ModelId& modelId,
                                    const ToolDefinition& tool, const std::string& name) {
    Operation operation;
    operation.id = makeOperationId();
    operation.type = type;
    operation.name = name.empty() ? operationDisplayName(type) : name;
    operation.tool = tool;
    operation.assembly.toolId = tool.id;
    operation.params = defaultOperationParameters(type);
    operation.state = OperationState::New;
    operation.inputRevision = m_project.revision;
    completeFeeds(operation.tool, operation.cutting);

    if (!modelId.empty()) {
        MachiningRegion region;
        region.id = "R1";
        region.type = type == OperationType::Pocket ? RegionType::Pocket
                                                    : type == OperationType::PlanarProfile
                                                          ? RegionType::Profile
                                                          : RegionType::Planar;
        operation.regions.push_back(std::move(region));
        // 记录一个模型引用，便于 generate 时定位；具体面选择由 UI 补充。
        GeometryReference marker;
        marker.modelId = modelId;
        marker.type = SubShapeType::Solid;
        operation.regions.front().floors.selected.push_back(marker);
    }

    m_project.operations.push_back(std::move(operation));
    return m_project.operations.back();
}

bool CamSession::removeOperation(const OperationId& operationId) {
    const auto it = std::find_if(m_project.operations.begin(), m_project.operations.end(),
                                 [&](const Operation& op) { return op.id == operationId; });
    if (it == m_project.operations.end())
        return false;
    m_project.operations.erase(it);
    return true;
}

Operation* CamSession::findOperation(const OperationId& operationId) {
    for (auto& operation : m_project.operations)
        if (operation.id == operationId)
            return &operation;
    return nullptr;
}

StrategyResult CamSession::generateOperation(Operation& operation, std::string* error) {
    std::string modelError;
    CadModel* cad = modelForOperation(operation, &modelError);
    if (!cad) {
        StrategyResult result;
        result.validation.error(ErrorCode::GeometryNotFound, modelError);
        operation.state = OperationState::Failed;
        operation.statusMessage = modelError;
        if (error) *error = modelError;
        return result;
    }

    StrategyOptions options;
    options.rapidFeed = m_project.machine.rapidFeed;
    options.maxStep = 0.1;

    StrategyResult result = m_manager.generate(operation, *cad, options);
    operation.outputRevision = operation.inputRevision;
    operation.result = result.group;
    operation.state = result.validation.ok() && result.group.generated
                          ? OperationState::Valid
                          : OperationState::Failed;
    operation.statusMessage = result.validation.joined();
    if (error && !result.validation.ok())
        *error = operation.statusMessage;
    return result;
}

StrategyResult CamSession::generateOperation(const OperationId& operationId,
                                             std::string* error) {
    Operation* operation = findOperation(operationId);
    if (!operation) {
        StrategyResult result;
        result.validation.error(ErrorCode::InvalidArgument, "找不到工序：" + operationId);
        if (error) *error = "找不到工序：" + operationId;
        return result;
    }
    return generateOperation(*operation, error);
}

bool CamSession::generateAll(std::string* error) {
    bool allOk = true;
    std::string messages;
    for (auto& operation : m_project.operations) {
        if (!operation.enabled)
            continue;
        std::string operationError;
        const StrategyResult result = generateOperation(operation, &operationError);
        if (!result.validation.ok()) {
            allOk = false;
            if (!messages.empty())
                messages += "\n";
            messages += operation.name + "：" + operationError;
        }
    }
    if (error && !allOk)
        *error = messages;
    return allOk;
}

bool CamSession::saveProject(const std::string& path, std::string* error) const {
    return saveProjectFile(path, m_project, error);
}

bool CamSession::loadProject(const std::string& path, std::string* error) {
    CamProject loaded;
    if (!loadProjectFile(path, loaded, error))
        return false;
    m_models.clear();
    m_project = std::move(loaded);
    return true;
}

std::string CamSession::exportNc(const std::vector<OperationId>& order,
                                 const PostOptions& options, std::string* error) const {
    std::vector<const Operation*> selected;
    if (order.empty()) {
        for (const auto& operation : m_project.operations) {
            if (operation.enabled && operation.result.generated &&
                operation.state == OperationState::Valid)
                selected.push_back(&operation);
        }
    } else {
        for (const auto& id : order) {
            for (const auto& operation : m_project.operations) {
                if (operation.id == id && operation.result.generated)
                    selected.push_back(&operation);
            }
        }
    }
    if (selected.empty()) {
        if (error) *error = "没有可导出的工序（请先生成刀路）";
        return {};
    }

    GenericFanucPost post(options);
    PostContext context;
    context.machine = m_project.machine;
    context.controllerName = post.name();
    context.programNumber = 1;
    const ValidationResult postValidation = post.validate(context);
    if (!postValidation.ok()) {
        if (error) *error = postValidation.joined();
        return {};
    }

    ThreeAxisKinematics kinematics(m_project.machine);
    SamplingOptions sampling;
    std::ostringstream out;
    int programNumber = 1;
    for (const Operation* operation : selected) {
        for (const auto& toolpath : operation->result.toolpaths) {
            MachineMotionProgram program = buildMachineMotionProgram(
                toolpath, kinematics, Mat4::identity(), sampling, operation->cutting.spindleSpeed);
            PostContext programContext = context;
            programContext.programNumber = programNumber++;
            programContext.programName = sanitizedProgramName(operation->name);
            out << post.generate(program, programContext);
            if (!out.str().empty() && out.str().back() != '\n')
                out << '\n';
        }
    }

    const std::string text = out.str();
    if (text.empty()) {
        if (error) *error = "后处理没有产生 NC 文本";
        return {};
    }
    return text;
}

bool CamSession::exportNcFile(const std::string& path,
                              const std::vector<OperationId>& order,
                              const PostOptions& options, std::string* error) const {
    const std::string text = exportNc(order, options, error);
    if (text.empty())
        return false;
    std::ofstream file(std::filesystem::u8path(path),
                       std::ios::binary | std::ios::trunc);
    if (!file) {
        if (error) *error = "无法写入 NC 文件：" + path;
        return false;
    }
    file << text;
    if (!file) {
        if (error) *error = "写入 NC 文件失败：" + path;
        return false;
    }
    return true;
}

void CamSession::setWorkpieceStock(const Vec3& minimum, const Vec3& maximum) {
    m_project.workpiece.hasStockBox = true;
    m_project.workpiece.stockMin = minimum;
    m_project.workpiece.stockMax = maximum;
}

} // namespace camx::cam
