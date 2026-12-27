#include "Gui/CamController.h"

#include "Cam/CadAdapter/cad_io.h"
#include "Cam/CadAdapter/topology.h"
#include "Cam/Toolpath/apt_parser.h"
#include "Cam/Toolpath/cls_motion.h"
#include "Cam/Toolpath/toolpath.h"
#include "Gui/CamSimBridge.h"
#include "Gui/SimulationController.h"

#include <QFile>
#include <QFileInfo>
#include <QStringList>

#include <algorithm>
#include <cmath>
#include <utility>

namespace {

using namespace camx;
using namespace camx::cam;

// QML 侧工序类型序号（与 CamController::addOperation 的参数一致）。
OperationType operationTypeFromIndex(int index) {
    switch (index) {
    case 0: return OperationType::FaceMillingZigzag;
    case 1: return OperationType::FaceMillingOneWay;
    case 2: return OperationType::FaceMillingCenter;
    case 3: return OperationType::PlanarProfile;
    case 4: return OperationType::Pocket;
    case 5: return OperationType::ZLevelRoughing;
    case 6: return OperationType::ZLevelFinishing;
    case 7: return OperationType::Drilling;
    case 8: return OperationType::DeepDrilling;
    default: return OperationType::FaceMillingZigzag;
    }
}

int operationTypeToIndex(OperationType type) {
    switch (type) {
    case OperationType::FaceMillingZigzag: return 0;
    case OperationType::FaceMillingOneWay: return 1;
    case OperationType::FaceMillingCenter: return 2;
    case OperationType::PlanarProfile: return 3;
    case OperationType::Pocket: return 4;
    case OperationType::ZLevelRoughing: return 5;
    case OperationType::ZLevelFinishing: return 6;
    case OperationType::Drilling: return 7;
    case OperationType::DeepDrilling: return 8;
    case OperationType::Custom: return 0;
    }
    return 0;
}

QString operationStateText(OperationState state) {
    switch (state) {
    case OperationState::New: return QStringLiteral("未生成");
    case OperationState::OutOfDate: return QStringLiteral("待更新");
    case OperationState::Computing: return QStringLiteral("计算中");
    case OperationState::Valid: return QStringLiteral("有效");
    case OperationState::Failed: return QStringLiteral("失败");
    case OperationState::Cancelled: return QStringLiteral("已取消");
    }
    return QStringLiteral("未生成");
}

double readNumber(const QVariantMap& values, const QString& key, double fallback) {
    const auto it = values.constFind(key);
    if (it == values.constEnd())
        return fallback;
    bool ok = false;
    const double v = it->toDouble(&ok);
    return ok ? v : fallback;
}

bool readBool(const QVariantMap& values, const QString& key, bool fallback) {
    const auto it = values.constFind(key);
    return it == values.constEnd() ? fallback : it->toBool();
}

QVariantList pointToVariant(const Vec3& p) {
    QVariantList list;
    list << p.x << p.y << p.z;
    return list;
}

// CLS TLDATA 刀具类型 → CAM 刀具类型：MILL 按圆角半径区分平底/牛鼻/球头，钻孔类归 Drill。
ToolType toolTypeFromClsType(const std::string& cls, double diameter, double cornerRadius) {
    if (cls == "DRILL" || cls == "BORE" || cls == "REAM" || cls == "TAP" || cls == "BORING")
        return ToolType::Drill;
    if (cls == "BALL")
        return ToolType::BallEndMill;
    if (cornerRadius >= 0.5 * diameter - 1e-9)
        return ToolType::BallEndMill;
    if (cornerRadius > 0.0)
        return ToolType::BullNoseEndMill;
    return ToolType::FlatEndMill;
}

// CLS TLDATA 刀具类型 → 视口刀具显示 kind（与 makeToolParts 的 kind 对应）。
QString toolKindFromClsType(const std::string& cls, double diameter, double cornerRadius) {
    if (cls == "DRILL" || cls == "BORE" || cls == "REAM" || cls == "TAP" || cls == "BORING")
        return QStringLiteral("drill");
    if (cls == "BALL")
        return QStringLiteral("ball");
    if (cornerRadius >= 0.5 * diameter - 1e-9)
        return QStringLiteral("ball");
    if (cornerRadius > 0.0)
        return QStringLiteral("bull");
    return QStringLiteral("flat");
}

// 把解析几何离散为折线点列（显示用；圆弧/螺旋按弦长 ~0.75mm 采样）。
void sampleGeometry(const SegmentGeometry& geometry, std::vector<Vec3>& points) {
    if (const auto* line = std::get_if<LineGeometry>(&geometry)) {
        points.push_back(line->start);
        points.push_back(line->end);
        return;
    }
    if (const auto* arc = std::get_if<ArcGeometry>(&geometry)) {
        const double radius = std::abs(arc->radius);
        const int n = std::clamp(
            static_cast<int>(std::ceil(std::abs(arc->sweepAngle) * radius / 0.75)), 8, 720);
        points.reserve(points.size() + static_cast<std::size_t>(n) + 1);
        for (int i = 0; i <= n; ++i) {
            const double angle = arc->startAngle + arc->sweepAngle * i / n;
            points.push_back(arcPoint(*arc, angle));
        }
        return;
    }
    if (const auto* helix = std::get_if<HelixGeometry>(&geometry)) {
        const double radius = std::abs(helix->radius);
        const int n = std::clamp(
            static_cast<int>(std::ceil(std::abs(helix->sweepAngle) * radius / 0.75)), 8, 720);
        points.reserve(points.size() + static_cast<std::size_t>(n) + 1);
        for (int i = 0; i <= n; ++i) {
            const double angle = helix->startAngle + helix->sweepAngle * i / n;
            points.push_back(helixPoint(*helix, angle));
        }
        return;
    }
    if (const auto* discrete = std::get_if<DiscreteGeometry>(&geometry)) {
        for (const ToolPose& pose : discrete->samples)
            points.push_back(pose.tcpPosition);
        return;
    }
    if (const auto* spline = std::get_if<BSplineGeometry>(&geometry)) {
        if (spline->controlPoints.empty())
            return;
        const int count = static_cast<int>(spline->controlPoints.size());
        double u0 = 0.0;
        double u1 = 1.0;
        if (static_cast<int>(spline->knots.size()) == count + spline->degree + 1 &&
            spline->degree >= 0) {
            u0 = spline->knots[static_cast<std::size_t>(spline->degree)];
            u1 = spline->knots[static_cast<std::size_t>(count)];
        }
        const int n = std::clamp(count * 8, 16, 512);
        points.reserve(points.size() + static_cast<std::size_t>(n) + 1);
        for (int i = 0; i <= n; ++i) {
            const double u = u0 + (u1 - u0) * i / n;
            points.push_back(evaluateBSpline(*spline, u));
        }
    }
}

bool isRapidMotion(MotionType motion) {
    return motion == MotionType::Rapid || motion == MotionType::Retract ||
           motion == MotionType::Indexing;
}

bool samePoint(const Vec3& a, const Vec3& b) {
    return distance(a, b) <= 1e-6;
}

ToolDefinition defaultTool(OperationType type, int sequence) {
    ToolDefinition tool;
    const bool drilling = type == OperationType::Drilling || type == OperationType::DeepDrilling;
    tool.id = "TOOL" + std::to_string(sequence);
    tool.diameter = 10.0;
    tool.fluteCount = 2;
    tool.maxSpindleSpeed = 12000.0;
    if (drilling) {
        tool.type = ToolType::Drill;
        tool.name = "D10 钻头";
        tool.cuttingLength = 40.0;
        tool.overallLength = 80.0;
    } else {
        tool.type = ToolType::FlatEndMill;
        tool.name = "D10 平底立铣刀";
        tool.cuttingLength = 30.0;
        tool.overallLength = 75.0;
    }
    return tool;
}

// 新建工序时按模型包围盒补齐 Z 平面与步距，让用户第一次点「生成刀路」即可得到结果。
void applyModelDefaults(Operation& operation, const CadModel* model) {
    Vec3 lo{0.0, 0.0, 0.0};
    Vec3 hi{100.0, 100.0, 20.0};
    bool hasBounds = false;
    if (model && topology::shapeBounds(model->shape, lo, hi))
        hasBounds = true;
    if (!hasBounds) {
        lo = {0.0, 0.0, 0.0};
        hi = {100.0, 100.0, 20.0};
    }

    OperationParameters& p = operation.params;
    p.useRegionLevels = false;
    p.topZ = hi.z;
    p.bottomZ = lo.z;
    p.safeZ = hi.z + 10.0;
    p.clearanceZ = hi.z + 20.0;
    p.stepover = std::max(0.5 * operation.tool.diameter, 0.1);

    switch (operation.type) {
    case OperationType::FaceMillingZigzag:
    case OperationType::FaceMillingOneWay:
    case OperationType::FaceMillingCenter:
        p.stepdown = 1.0;
        break;
    case OperationType::PlanarProfile:
        p.stepdown = 2.0;
        break;
    case OperationType::Pocket:
    case OperationType::ZLevelRoughing:
        p.stepdown = 2.0;
        break;
    case OperationType::ZLevelFinishing:
        p.stepdown = 1.0;
        break;
    case OperationType::Drilling:
    case OperationType::DeepDrilling:
        p.peckDepth = operation.type == OperationType::DeepDrilling ? 3.0 : 0.0;
        break;
    default:
        break;
    }

    operation.cutting.feedRate = operation.cutting.feedRate > 0.0 ? operation.cutting.feedRate
                                                                  : 300.0;
    operation.cutting.spindleSpeed =
        operation.cutting.spindleSpeed > 0.0 ? operation.cutting.spindleSpeed : 3000.0;
    completeFeeds(operation.tool, operation.cutting);
}

} // namespace

CamController::CamController(QObject* parent)
    : QObject(parent) {
    m_aptSimTimer = new QTimer(this);
    m_aptSimTimer->setInterval(33);   // ~30 fps
    connect(m_aptSimTimer, &QTimer::timeout, this, &CamController::advanceAptSimulation);

    QVariantMap sim;
    sim[QStringLiteral("running")] = false;
    sim[QStringLiteral("paused")] = false;
    sim[QStringLiteral("x")] = 0.0;
    sim[QStringLiteral("y")] = 0.0;
    sim[QStringLiteral("z")] = 0.0;
    sim[QStringLiteral("segmentIndex")] = -1;
    sim[QStringLiteral("lineIndex")] = -1;
    sim[QStringLiteral("toolVisible")] = false;
    sim[QStringLiteral("progress")] = 0.0;
    sim[QStringLiteral("elapsed")] = 0.0;       // 已仿真加工时长（秒）
    sim[QStringLiteral("totalTime")] = 0.0;     // 全程加工时长（秒，按每段 FEDRAT）
    sim[QStringLiteral("speed")] = 1.0;         // 播放倍速
    sim[QStringLiteral("currentFeed")] = 0.0;   // 当前段进给（mm/min，0 = 快速）
    m_aptSimulation = sim;
}

QVariantMap CamController::currentOperation() const {
    const Operation* operation = currentOperationPtr();
    return operation ? operationDetails(*operation) : QVariantMap();
}

const camx::cam::Operation* CamController::currentOperationPtr() const {
    if (m_currentId.isEmpty())
        return nullptr;
    const auto& operations = m_session.project().operations;
    for (const auto& operation : operations) {
        if (operation.id == m_currentId.toStdString())
            return &operation;
    }
    return nullptr;
}

camx::cam::Operation* CamController::currentOperationPtr() {
    if (m_currentId.isEmpty())
        return nullptr;
    for (auto& operation : m_session.project().operations) {
        if (operation.id == m_currentId.toStdString())
            return &operation;
    }
    return nullptr;
}

bool CamController::importModel(const QUrl& url) {
    const QString path = url.toLocalFile();
    if (path.isEmpty()) {
        setStatus(QStringLiteral("CAM 导入失败：无法获取本地文件路径"));
        return false;
    }
    if (!isSupportedCadFile(path.toStdString())) {
        setStatus(QStringLiteral("CAM 加工只支持 STEP / IGES / BRep：%1")
                      .arg(QFileInfo(path).fileName()));
        return false;
    }

    std::string error;
    ModelId modelId;
    if (!m_session.importModelFile(path.toStdString(), &error, &modelId)) {
        setStatus(QStringLiteral("CAM 导入失败：%1").arg(QString::fromStdString(error)));
        refreshLists();
        return false;
    }

    refreshLists();
    setStatus(QStringLiteral("CAM 已载入加工模型：%1").arg(QFileInfo(path).fileName()));
    return true;
}

QString CamController::addOperation(int typeIndex) {
    if (m_session.project().models.empty()) {
        setStatus(QStringLiteral("请先导入模型，再新建工序"));
        return {};
    }

    const OperationType type = operationTypeFromIndex(typeIndex);
    const ModelId modelId = m_session.project().workpiece.partModelId.empty()
                                ? m_session.project().models.front().id
                                : m_session.project().workpiece.partModelId;
    const ToolDefinition tool = defaultTool(type, ++m_toolSequence);

    int sameType = 0;
    for (const auto& op : m_session.project().operations)
        if (op.type == type)
            ++sameType;
    const QString name = QString::fromUtf8(operationDisplayName(type)) + " " +
                         QString::number(sameType + 1);

    Operation& operation =
        m_session.addOperation(type, modelId, tool, name.toStdString());
    applyModelDefaults(operation, m_session.model(modelId));

    m_currentId = QString::fromStdString(operation.id);
    refreshLists();
    rebuildToolpath(*currentOperationPtr());
    emit currentOperationChanged();
    setStatus(QStringLiteral("已新建工序：%1").arg(name));
    return m_currentId;
}

bool CamController::removeCurrentOperation() {
    Operation* operation = currentOperationPtr();
    if (!operation)
        return false;

    const std::string removedId = operation->id;
    const QString removedName = QString::fromStdString(operation->name);

    // 删除的若是导入的 APT 刀路：同步移除其解析记录（避免树节点残留「apt」标记与显示状态）。
    const int removedAptIdx = aptRecordIndex(removedId);

    if (!m_session.removeOperation(removedId))
        return false;

    if (removedAptIdx >= 0) {
        m_aptRecords.removeAt(removedAptIdx);
        if (m_aptActiveIndex == removedAptIdx)
            m_aptActiveIndex = -1;
        else if (m_aptActiveIndex > removedAptIdx)
            m_aptActiveIndex -= 1;
    }

    m_currentId.clear();
    for (const auto& candidate : m_session.project().operations) {
        if (candidate.id != removedId) {
            m_currentId = QString::fromStdString(candidate.id);
            break;
        }
    }
    refreshLists();

    // 选中下一个工序时走与 selectOperation 相同的显示路由（APT 分色 / 普通单色互斥）。
    const Operation* next = currentOperationPtr();
    int nextAptIdx = -1;
    if (next)
        nextAptIdx = aptRecordIndex(next->id);
    if (nextAptIdx >= 0) {
        activateAptRecord(nextAptIdx);
    } else {
        deactivateAptDisplay();
        if (next && next->result.generated)
            rebuildToolpath(*next);
        else
            clearToolpath();
    }
    emit currentOperationChanged();
    setStatus(QStringLiteral("已删除工序：%1").arg(removedName));
    return true;
}

void CamController::selectOperation(const QString& id) {
    if (id == m_currentId)
        return;
    for (const auto& operation : m_session.project().operations) {
        if (operation.id == id.toStdString()) {
            m_currentId = id;
            const int aptIdx = aptRecordIndex(operation.id);
            if (aptIdx >= 0) {
                // 导入的 APT 刀路：切换到对应记录并重绘分色刀路（自动取消上一刀路显示）。
                activateAptRecord(aptIdx);
            } else {
                // 普通工序：隐藏 APT 分色刀路，显示生成的单色刀路。
                deactivateAptDisplay();
                if (operation.result.generated)
                    rebuildToolpath(operation);
                else
                    clearToolpath();
            }
            emit currentOperationChanged();
            setStatus(QStringLiteral("当前工序：%1（%2）")
                          .arg(QString::fromStdString(operation.name),
                               operationStateText(operation.state)));
            return;
        }
    }
}

namespace {

void applyValues(camx::cam::Operation& operation, const QVariantMap& values) {
    using namespace camx::cam;

    const double diameter = readNumber(values, QStringLiteral("toolDiameter"),
                                       operation.tool.diameter);
    if (diameter > 0.0 && std::abs(diameter - operation.tool.diameter) > 1e-9) {
        operation.tool.diameter = diameter;
        const bool drilling = operation.tool.isDrillingTool();
        operation.tool.name = ("D" + std::to_string(static_cast<int>(std::lround(diameter))) +
                               (drilling ? " 钻头" : " 平底立铣刀"));
    }

    operation.cutting.feedRate =
        readNumber(values, QStringLiteral("feed"), operation.cutting.feedRate);
    operation.cutting.spindleSpeed =
        readNumber(values, QStringLiteral("spindle"), operation.cutting.spindleSpeed);

    if (values.contains(QStringLiteral("stepover")))
        operation.params.stepover = readNumber(values, QStringLiteral("stepover"),
                                               operation.params.stepover);
    if (values.contains(QStringLiteral("stepdown")))
        operation.params.stepdown = readNumber(values, QStringLiteral("stepdown"),
                                               operation.params.stepdown);
    if (values.contains(QStringLiteral("stockAllowanceXY")))
        operation.params.stockAllowanceXY =
            readNumber(values, QStringLiteral("stockAllowanceXY"),
                       operation.params.stockAllowanceXY);
    if (values.contains(QStringLiteral("stockAllowanceZ")))
        operation.params.stockAllowanceZ =
            readNumber(values, QStringLiteral("stockAllowanceZ"),
                       operation.params.stockAllowanceZ);

    if (values.contains(QStringLiteral("topZ")))
        operation.params.topZ = readNumber(values, QStringLiteral("topZ"),
                                           operation.params.topZ);
    if (values.contains(QStringLiteral("bottomZ")))
        operation.params.bottomZ = readNumber(values, QStringLiteral("bottomZ"),
                                              operation.params.bottomZ);
    if (values.contains(QStringLiteral("safeZ")))
        operation.params.safeZ = readNumber(values, QStringLiteral("safeZ"),
                                            operation.params.safeZ);
    if (values.contains(QStringLiteral("clearanceZ")))
        operation.params.clearanceZ =
            readNumber(values, QStringLiteral("clearanceZ"), operation.params.clearanceZ);

    if (values.contains(QStringLiteral("leadInLength")))
        operation.params.leadInLength =
            readNumber(values, QStringLiteral("leadInLength"), operation.params.leadInLength);
    if (values.contains(QStringLiteral("leadOutLength")))
        operation.params.leadOutLength =
            readNumber(values, QStringLiteral("leadOutLength"),
                       operation.params.leadOutLength);
    if (values.contains(QStringLiteral("peckDepth")))
        operation.params.peckDepth =
            readNumber(values, QStringLiteral("peckDepth"), operation.params.peckDepth);
    if (values.contains(QStringLiteral("dwell")))
        operation.params.dwell = readNumber(values, QStringLiteral("dwell"),
                                            operation.params.dwell);
    if (values.contains(QStringLiteral("useCannedCycle")))
        operation.params.useCannedCycle = readBool(values, QStringLiteral("useCannedCycle"),
                                                   operation.params.useCannedCycle);
    if (values.contains(QStringLiteral("includeHoles")))
        operation.params.includeHoles = readBool(values, QStringLiteral("includeHoles"),
                                                 operation.params.includeHoles);
    if (values.contains(QStringLiteral("cutAngleDeg")))
        operation.params.cutAngle =
            readNumber(values, QStringLiteral("cutAngleDeg"), 0.0) * kPi / 180.0;

    completeFeeds(operation.tool, operation.cutting);
}

} // namespace

void CamController::applyParametersTo(camx::cam::Operation& operation,
                                      const QVariantMap& values) {
    applyValues(operation, values);
    operation.inputRevision += 1;
    if (operation.state == camx::cam::OperationState::Valid)
        operation.state = camx::cam::OperationState::OutOfDate;
}

void CamController::applyParameters(const QVariantMap& values) {
    camx::cam::Operation* operation = currentOperationPtr();
    if (!operation)
        return;
    applyParametersTo(*operation, values);
    refreshLists();
    emit currentOperationChanged();
}

bool CamController::generateWithParameters(const QVariantMap& values) {
    camx::cam::Operation* operation = currentOperationPtr();
    if (!operation) {
        setStatus(QStringLiteral("请先选择或新建工序"));
        return false;
    }
    applyParametersTo(*operation, values);
    refreshLists();
    return generateCurrent();
}

bool CamController::generateCurrent() {
    camx::cam::Operation* operation = currentOperationPtr();
    if (!operation) {
        setStatus(QStringLiteral("请先选择或新建工序"));
        return false;
    }

    m_currentId = QString::fromStdString(operation->id);
    std::string error;
    const camx::cam::StrategyResult result =
        m_session.generateOperation(*operation, &error);

    // 重新按 id 定位，避免向量重分配后的悬垂引用。
    camx::cam::Operation* refreshed = currentOperationPtr();
    if (!refreshed) {
        setStatus(QStringLiteral("工序生成失败：工序已不存在"));
        return false;
    }

    refreshLists();
    emit currentOperationChanged();

    if (!result.validation.ok() || !result.group.generated) {
        clearToolpath();
        setStatus(QStringLiteral("工序「%1」生成失败：%2")
                      .arg(QString::fromStdString(refreshed->name),
                           QString::fromStdString(refreshed->statusMessage)));
        return false;
    }

    rebuildToolpath(*refreshed);
    setStatus(QStringLiteral("工序「%1」已生成：%2 段，长度 %3 mm")
                  .arg(QString::fromStdString(refreshed->name))
                  .arg(result.group.segmentCount())
                  .arg(refreshed->result.toolpaths.empty()
                           ? 0.0
                           : refreshed->result.toolpaths.front().totalLength,
                       0, 'f', 1));
    return true;
}

bool CamController::generateAll() {
    std::string error;
    const bool ok = m_session.generateAll(&error);
    refreshLists();
    if (const camx::cam::Operation* operation = currentOperationPtr())
        rebuildToolpath(*operation);
    else
        clearToolpath();
    emit currentOperationChanged();

    if (!ok) {
        setStatus(QStringLiteral("部分工序生成失败：%1")
                      .arg(QString::fromStdString(error)));
        return false;
    }
    setStatus(QStringLiteral("全部工序已生成"));
    return true;
}

bool CamController::saveProject(const QUrl& url) {
    const QString path = url.toLocalFile();
    if (path.isEmpty()) {
        setStatus(QStringLiteral("保存失败：无法获取本地文件路径"));
        return false;
    }
    std::string error;
    if (!m_session.saveProject(path.toStdString(), &error)) {
        setStatus(QStringLiteral("保存项目失败：%1").arg(QString::fromStdString(error)));
        return false;
    }
    setStatus(QStringLiteral("项目已保存：%1").arg(QFileInfo(path).fileName()));
    return true;
}

bool CamController::openProject(const QUrl& url) {
    const QString path = url.toLocalFile();
    if (path.isEmpty()) {
        setStatus(QStringLiteral("打开失败：无法获取本地文件路径"));
        return false;
    }
    std::string error;
    if (!m_session.loadProject(path.toStdString(), &error)) {
        setStatus(QStringLiteral("打开项目失败：%1").arg(QString::fromStdString(error)));
        return false;
    }

    m_toolSequence = static_cast<int>(m_session.project().operations.size()) + 1;
    m_aptRecords.clear();
    m_aptActiveIndex = -1;
    m_currentId.clear();
    if (!m_session.project().operations.empty())
        m_currentId = QString::fromStdString(m_session.project().operations.front().id);

    refreshLists();
    resetAptSimulation();
    emit aptToolpathChanged();   // 项目重载无 APT 解析记录：清空旧的分色刀路 + 刀具
    if (const camx::cam::Operation* operation = currentOperationPtr())
        rebuildToolpath(*operation);
    else
        clearToolpath();
    emit currentOperationChanged();
    setStatus(QStringLiteral("已打开项目：%1").arg(QFileInfo(path).fileName()));
    return true;
}

bool CamController::exportNc(const QUrl& url) {
    const QString path = url.toLocalFile();
    if (path.isEmpty()) {
        setStatus(QStringLiteral("导出 NC 失败：无法获取本地文件路径"));
        return false;
    }
    std::string error;
    if (!m_session.exportNcFile(path.toStdString(), {}, {}, &error)) {
        setStatus(QStringLiteral("导出 NC 失败：%1").arg(QString::fromStdString(error)));
        return false;
    }
    setStatus(QStringLiteral("NC 已导出：%1").arg(QFileInfo(path).fileName()));
    return true;
}

void CamController::clearToolpath() {
    if (m_toolpath.isEmpty())
        return;
    m_toolpath.clear();
    emit toolpathChanged();
}

const CamController::AptToolpathRecord* CamController::activeAptRecord() const {
    if (m_aptActiveIndex < 0 || m_aptActiveIndex >= m_aptRecords.size())
        return nullptr;
    return &m_aptRecords.at(m_aptActiveIndex);
}

CamController::AptToolpathRecord* CamController::activeAptRecord() {
    if (m_aptActiveIndex < 0 || m_aptActiveIndex >= m_aptRecords.size())
        return nullptr;
    return &m_aptRecords[m_aptActiveIndex];
}

int CamController::aptRecordIndex(const std::string& operationId) const {
    for (int i = 0; i < m_aptRecords.size(); ++i) {
        if (m_aptRecords.at(i).operationId.toStdString() == operationId)
            return i;
    }
    return -1;
}

void CamController::activateAptRecord(int index) {
    if (index < 0 || index >= m_aptRecords.size())
        return;
    m_aptActiveIndex = index;
    clearToolpath();            // 清普通 CAM 刀路，避免与 APT 分色刀路并存
    resetAptSimulation();
    emit aptToolpathChanged();  // QML 侧据此重绘 APT 分色刀路 + 刀具（替换旧刀路）
}

void CamController::deactivateAptDisplay() {
    if (m_aptActiveIndex < 0)
        return;
    m_aptActiveIndex = -1;
    resetAptSimulation();
    emit aptToolpathChanged();  // 空记录 → QML 侧清空 APT 刀路 + 刀具
}

void CamController::resetAptSimulation() {
    m_aptSimTimer->stop();
    m_aptSimRunning = false;
    m_aptSimPaused = false;
    m_aptSimTime = 0.0;
    updateAptSimulationState();  // 重算并发出 aptSimulationChanged（含 reveal 复位）
}

bool CamController::importAptToolpath(const QUrl& url) {
    const QString path = url.toLocalFile();
    if (path.isEmpty()) {
        setStatus(QStringLiteral("导入刀路失败：无法获取本地文件路径"));
        return false;
    }

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        setStatus(QStringLiteral("导入刀路失败：无法打开文件 %1").arg(path));
        return false;
    }
    const QByteArray bytes = file.readAll();
    file.close();

    // 原文逐行保存（供右侧 APT 面板显示与行号高亮；行号与 parser 的 1-based 行号一致）。
    QString content = QString::fromUtf8(bytes);
    if (content.startsWith(QChar(0xFEFF)))
        content = content.mid(1);   // 去 UTF-8 BOM，与 parseApt 内部处理一致
    QStringList rawLines = content.split(QLatin1Char('\n'));
    for (QString& line : rawLines) {
        if (line.endsWith(QLatin1Char('\r')))
            line.chop(1);
    }

    const std::string text(bytes.constData(), static_cast<std::size_t>(bytes.size()));
    const AptParseResult result = parseApt(text);
    if (!result.ok) {
        const QString reason = result.errors.empty()
                                   ? QStringLiteral("未知错误")
                                   : QString::fromStdString(result.errors.front());
        setStatus(QStringLiteral("导入刀路失败：%1").arg(reason));
        return false;
    }

    const Toolpath& tp = result.apt.toolpath;
    AptToolpathRecord rec;
    QVariantList segments;
    std::size_t lines = 0, arcs = 0;
    std::size_t rapid = 0, approach = 0, engage = 0, cutting = 0, stepover = 0, retract = 0;

    const auto colorVariant = [](MotionType motion) {
        const DisplayColor c = motionDisplayColor(motion);
        QVariantList list;
        list << c.r << c.g << c.b;
        return list;
    };

    for (const auto& seg : tp.segments) {
        QVariantMap m;
        m[QStringLiteral("color")] = colorVariant(seg.motionType);
        // 过渡刀路（快速/接近）用虚线显示，其余实线（GraphicsViewport 侧据此设线型）。
        m[QStringLiteral("dashed")] =
            (seg.motionType == MotionType::Rapid || seg.motionType == MotionType::Approach);

        switch (seg.motionType) {
        case MotionType::Rapid: ++rapid; break;
        case MotionType::Approach: ++approach; break;
        case MotionType::Engage: ++engage; break;
        case MotionType::Cutting: ++cutting; break;
        case MotionType::StepOver: ++stepover; break;
        case MotionType::Retract: ++retract; break;
        default: break;
        }

        if (const auto* line = std::get_if<LineGeometry>(&seg.geometry)) {
            m[QStringLiteral("kind")] = QStringLiteral("line");
            m[QStringLiteral("start")] = pointToVariant(line->start);
            m[QStringLiteral("end")] = pointToVariant(line->end);
            ++lines;
        } else if (const auto* arc = std::get_if<ArcGeometry>(&seg.geometry)) {
            m[QStringLiteral("kind")] = QStringLiteral("arc");
            m[QStringLiteral("start")] = pointToVariant(segmentStart(seg.geometry));
            m[QStringLiteral("end")] = pointToVariant(segmentEnd(seg.geometry));
            // 三点定弧：中点取在扫掠角一半处，视口侧用 GC_MakeArcOfCircle 还原真圆弧，
            // 且与内核 arcBasis 的基向量约定无关。
            const Vec3 mid = arcPoint(*arc, arc->startAngle + arc->sweepAngle * 0.5);
            m[QStringLiteral("mid")] = pointToVariant(mid);
            ++arcs;
        } else {
            continue;   // 螺旋/离散/B 样条：APT 解析不会产生，稳妥起见跳过。
        }
        segments.append(m);
    }

    rec.segments = segments;

    // —— 仿真数据：原文逐行 + 每段行号 + 每段弧长/累计弧长 + 原始刀路 ——
    rec.sourceLines.clear();
    for (const QString& line : rawLines)
        rec.sourceLines.append(line);

    rec.segmentLine.clear();
    for (const std::size_t n : result.apt.segmentLines)
        rec.segmentLine.append(static_cast<int>(n));
    rec.startLine = result.apt.startLine;

    rec.segmentLength.clear();
    rec.segmentStart.clear();
    double acc = 0.0;
    for (const auto& seg : tp.segments) {
        const double len = segmentLength(seg.geometry);
        rec.segmentStart.append(acc);
        rec.segmentLength.append(len);
        acc += len;
    }
    rec.totalLength = acc;

    // —— 仿真走时：按每段 FEDRAT（mm/min）计算，实现「快慢按 APT 速度」。
    // 段无进给（feedRate<=0）时：Rapid 用快速默认值，其余用常规默认值；夹到安全区间防除零。
    rec.segmentTime.clear();
    rec.segmentStartTime.clear();
    double accTime = 0.0;
    for (std::size_t i = 0; i < tp.segments.size(); ++i) {
        const auto& seg = tp.segments[i];
        double mmPerMin = seg.feedRate > 0.0
            ? seg.feedRate
            : (seg.motionType == MotionType::Rapid ? 6000.0 : 1000.0);
        mmPerMin = std::clamp(mmPerMin, 1.0, 60000.0);
        const double seconds = rec.segmentLength.at(i) / (mmPerMin / 60.0);
        rec.segmentStartTime.append(accTime);
        rec.segmentTime.append(seconds);
        accTime += seconds;
    }
    rec.toolpath = tp;
    rec.startToolAxis = result.apt.startToolAxis;

    // —— 构建行驱动时间轴：调刀(LOAD/TOOL)→显示刀具、PAINT/TOOL,NOMORE→隐藏刀具，
    //    与运动段按源行号合并。指令行给固定驻留时长，让行高亮真正停在调刀/退刀行上；
    //    颜色(PAINT/COLOR)与进给(FEDRAT)的效果已烘焙进各段（分段分色/分段走时），不再额外驻留。 ——
    rec.phases.clear();
    const double kToolShowDwell = 0.6;   // 调刀行驻留（秒）：刀具在此行出现
    const double kToolHideDwell = 0.4;   // 退刀行驻留（秒）：刀具在此行消失

    struct RawPhase {
        int lineIndex = -1;
        int segIndex = -1;
        bool showTool = false;
        bool hideTool = false;
        double duration = 0.0;
    };
    QVector<RawPhase> raw;
    for (const auto& ev : result.apt.toolDisplayEvents) {
        RawPhase p;
        p.lineIndex = static_cast<int>(ev.line) - 1;
        p.showTool = ev.show;
        p.hideTool = !ev.show;
        p.duration = ev.show ? kToolShowDwell : kToolHideDwell;
        raw.append(p);
    }
    for (int i = 0; i < rec.segmentLine.size(); ++i) {
        RawPhase p;
        p.lineIndex = rec.segmentLine.at(i) - 1;
        p.segIndex = i;
        p.duration = rec.segmentTime.at(i);
        raw.append(p);
    }
    std::stable_sort(raw.begin(), raw.end(), [](const RawPhase& a, const RawPhase& b) {
        return a.lineIndex < b.lineIndex;
    });

    // 无调刀事件的文件（很多 CLS 不含 LOAD/TOOL）：刀具从仿真开始就显示。
    bool hasToolShow = false;
    for (const auto& ev : result.apt.toolDisplayEvents)
        if (ev.show)
            hasToolShow = true;

    Vec3 startPos{0.0, 0.0, 0.0};
    if (!tp.segments.empty())
        startPos = segmentStart(tp.segments.front().geometry);
    Vec3 lastStatic = startPos;   // 指令行的静态刀位：上一运动段终点（起点处为首个刀位点）

    bool toolVisible = !hasToolShow;
    double accPhaseTime = 0.0;
    double accDist = 0.0;
    int completedSegs = 0;
    for (const RawPhase& rp : raw) {
        AptPhase p;
        p.lineIndex = rp.lineIndex;
        p.segIndex = rp.segIndex;
        p.showTool = rp.showTool;
        p.hideTool = rp.hideTool;
        p.duration = rp.duration;
        p.startTime = accPhaseTime;
        p.motionDistance = accDist;
        p.segIndexAfter = completedSegs;
        if (rp.showTool)
            toolVisible = true;
        else if (rp.hideTool)
            toolVisible = false;
        p.toolVisible = toolVisible;
        p.pos = lastStatic;
        if (rp.segIndex >= 0) {
            accDist += rec.segmentLength.at(rp.segIndex);
            ++completedSegs;
            lastStatic = segmentEnd(
                tp.segments.at(static_cast<std::size_t>(rp.segIndex)).geometry);
        }
        accPhaseTime += p.duration;
        rec.phases.append(p);
    }
    rec.totalTime = accPhaseTime;

    QVariantMap summary;
    summary[QStringLiteral("name")] = QString::fromStdString(tp.name);
    summary[QStringLiteral("toolId")] = QString::fromStdString(tp.toolId);
    summary[QStringLiteral("toolType")] = QString::fromStdString(result.apt.toolType);
    summary[QStringLiteral("segments")] = static_cast<qulonglong>(tp.segments.size());
    summary[QStringLiteral("lines")] = static_cast<qulonglong>(lines);
    summary[QStringLiteral("arcs")] = static_cast<qulonglong>(arcs);
    summary[QStringLiteral("length")] = tp.totalLength;
    summary[QStringLiteral("rapid")] = static_cast<qulonglong>(rapid);
    summary[QStringLiteral("approach")] = static_cast<qulonglong>(approach);
    summary[QStringLiteral("engage")] = static_cast<qulonglong>(engage);
    summary[QStringLiteral("cutting")] = static_cast<qulonglong>(cutting);
    summary[QStringLiteral("stepover")] = static_cast<qulonglong>(stepover);
    summary[QStringLiteral("retract")] = static_cast<qulonglong>(retract);
    rec.summary = summary;

    // —— 刀具信息：从 TLDATA 还原刀具（直径/圆角/总长），供刀路显示时叠加刀具模型 ——
    const std::vector<double>& toolParams = result.apt.toolParameters;
    const double D = toolParams.size() > 0 ? toolParams[0] : 10.0;
    const double R = toolParams.size() > 1 ? toolParams[1] : 0.0;
    const double L = toolParams.size() > 2 ? toolParams[2] : 75.0;
    const double LC = std::min(30.0, std::max(0.5, L));

    QVariantMap displayParams;
    displayParams[QStringLiteral("D")] = D;
    displayParams[QStringLiteral("R")] = R;
    displayParams[QStringLiteral("LC")] = LC;
    displayParams[QStringLiteral("LT")] = L;
    displayParams[QStringLiteral("DB")] = D;

    // 刀具显示位置：第一个刀位点（首段起点 = 起始 GOTO；无段则原点）。
    double tx = 0.0, ty = 0.0, tz = 0.0;
    if (!tp.segments.empty()) {
        const Vec3 s = segmentStart(tp.segments.front().geometry);
        tx = s.x; ty = s.y; tz = s.z;
    }

    QVariantMap aptTool;
    aptTool[QStringLiteral("kind")] = toolKindFromClsType(result.apt.toolType, D, R);
    aptTool[QStringLiteral("params")] = displayParams;
    aptTool[QStringLiteral("x")] = tx;
    aptTool[QStringLiteral("y")] = ty;
    aptTool[QStringLiteral("z")] = tz;
    aptTool[QStringLiteral("i")] = result.apt.startToolAxis.x;
    aptTool[QStringLiteral("j")] = result.apt.startToolAxis.y;
    aptTool[QStringLiteral("k")] = result.apt.startToolAxis.z;
    rec.tool = aptTool;

    // —— 在「操作-工序」树登记一个节点：导入的刀路作为只读工序（不参与生成全部/NC 导出）——
    ToolDefinition aptToolDef;
    aptToolDef.id = tp.toolId.empty() ? std::string("APT_TOOL") : tp.toolId;
    aptToolDef.name = aptToolDef.id;
    aptToolDef.type = toolTypeFromClsType(result.apt.toolType, D, R);
    aptToolDef.diameter = D;
    aptToolDef.cornerRadius = R;
    aptToolDef.cuttingLength = LC;
    aptToolDef.fluteLength = LC;
    aptToolDef.overallLength = L;
    aptToolDef.shankDiameter = D;

    const std::string opName = tp.name.empty() ? std::string("APT 刀路") : tp.name;
    Operation& aptOp =
        m_session.addOperation(OperationType::Custom, std::string{}, aptToolDef, opName);
    aptOp.enabled = false;   // 导入刀路不参与「生成全部」/ NC 导出
    aptOp.result.operationId = aptOp.id;
    aptOp.result.toolpaths.push_back(tp);
    aptOp.result.generated = true;
    aptOp.result.inputRevision = aptOp.inputRevision;
    aptOp.result.outputRevision = aptOp.inputRevision;
    aptOp.state = OperationState::Valid;
    aptOp.statusMessage =
        "APT 导入刀路（" + std::to_string(lines) + " 直线 + " + std::to_string(arcs) + " 圆弧）";
    rec.operationId = QString::fromStdString(aptOp.id);
    rec.name = QString::fromStdString(aptOp.name);
    m_aptRecords.push_back(std::move(rec));
    m_aptActiveIndex = static_cast<int>(m_aptRecords.size()) - 1;
    m_currentId = QString::fromStdString(aptOp.id);
    refreshLists();

    // 导入新刀路：复位仿真状态（右击「仿真」从起点重新开始），并切到新刀路显示（互斥）。
    resetAptSimulation();
    emit aptToolpathChanged();
    emit currentOperationChanged();
    setStatus(QStringLiteral("已导入刀路：%1（%2 直线 + %3 圆弧，总长 %4 mm）")
                  .arg(QString::fromStdString(tp.name))
                  .arg(lines)
                  .arg(arcs)
                  .arg(tp.totalLength, 0, 'f', 1));
    return true;
}

void CamController::startAptSimulation()
{
    // 右键菜单「仿真」：从头播放（等价于 playAptSimulation 在未运行时的行为）。
    this->playAptSimulation();
}

void CamController::playAptSimulation()
{
    const AptToolpathRecord* rec = activeAptRecord();
    if (!rec || rec->segments.isEmpty() || rec->totalLength <= 0.0 || rec->totalTime <= 0.0) {
        setStatus(QStringLiteral("无可仿真的 APT 刀路"));
        return;
    }
    if (m_aptSimRunning && !m_aptSimPaused)
        return;   // 已在播放
    if (!m_aptSimRunning) {
        // 停止 / 自然结束 → 从头开始
        m_aptSimTime = 0.0;
    }
    m_aptSimRunning = true;
    m_aptSimPaused = false;
    m_aptSimClock.restart();
    m_aptSimTimer->start();
    updateAptSimulationState();
}

void CamController::pauseAptSimulation()
{
    if (!m_aptSimRunning || m_aptSimPaused)
        return;
    m_aptSimPaused = true;
    m_aptSimTimer->stop();
    updateAptSimulationState();
}

void CamController::setAptSimulationSpeed(double multiplier)
{
    // 播放倍速：钳到 [0.1, 20]，变速不影响已累计的加工时长（只影响后续墙钟推进速率）。
    const double m = std::clamp(multiplier, 0.1, 20.0);
    if (std::abs(m - m_aptSpeedMultiplier) < 1e-9)
        return;
    m_aptSpeedMultiplier = m;
    updateAptSimulationState();
}

void CamController::stopAptSimulation()
{
    // 停止并回到起点（刀尖回第一个刀位点、恢复完整刀路）。
    m_aptSimRunning = false;
    m_aptSimPaused = false;
    m_aptSimTimer->stop();
    m_aptSimTime = 0.0;
    updateAptSimulationState();
}

void CamController::simulateInSim(QObject* simController)
{
    auto* sim = qobject_cast<SimulationController*>(simController);
    if (!sim) {
        setStatus(QStringLiteral("SIM 仿真失败：仿真控制器未就绪"));
        return;
    }

    const Operation* operation = currentOperationPtr();
    if (!operation) {
        setStatus(QStringLiteral("SIM 仿真失败：请先选择工序"));
        return;
    }
    if (!operation->result.generated || operation->result.toolpaths.empty()) {
        setStatus(QStringLiteral("SIM 仿真失败：请先生成刀路（或导入 APT 刀路）"));
        return;
    }

    // 导入的 APT 刀路与生成的工序刀路走同一条桥：result.toolpaths 已含刀路，tool 已含刀具参数。
    // 仅首段起点刀轴需要 APT 起始刀位点 ijk（生成的工序刀路恒为 +Z）。
    camx::cam::Vec3 startAxis{0.0, 0.0, 1.0};
    const int aptIdx = aptRecordIndex(operation->id);
    if (aptIdx >= 0)
        startAxis = m_aptRecords.at(aptIdx).startToolAxis;

    const camx::cam::WorkpieceDefinition& workpiece = m_session.project().workpiece;
    const double cuttingLength =
        operation->tool.cuttingLength > 0.0 ? operation->tool.cuttingLength : 30.0;

    camx::gui::CamSimCuttingInput input = camx::gui::buildCamSimCuttingInput(
        operation->result.toolpaths, operation->tool.diameter, operation->tool.cornerRadius,
        cuttingLength, workpiece.hasStockBox, workpiece.stockMin, workpiece.stockMax,
        startAxis);

    if (!input.ok()) {
        setStatus(QStringLiteral("SIM 仿真失败：%1").arg(QString::fromStdString(input.error)));
        return;
    }

    sim->startMachineCutting(input.stockMesh, std::move(input.segments), input.totalSamples,
                             std::move(input.segmentSamples), std::move(input.samplePoses),
                             std::move(input.sampleToolMeshes), /*fitInitial=*/true);
    setStatus(QStringLiteral("已启动 SIM 材料去除仿真：%1（%2 步）")
                  .arg(QString::fromStdString(operation->name))
                  .arg(std::max(1, input.totalSamples - 1)));
}

void CamController::advanceAptSimulation()
{
    if (!m_aptSimRunning || m_aptSimPaused)
        return;
    // 按墙钟增量 × 倍速推进「加工时长」（含指令行驻留）；restart() 返回距上次 tick 的毫秒数并
    // 重置，暂停时计时器停掉、自然没有 tick，因此不会把暂停期间的时间算进去。
    const double dt = m_aptSimClock.restart() / 1000.0;
    m_aptSimTime += dt * m_aptSpeedMultiplier;
    const AptToolpathRecord* rec = activeAptRecord();
    if (rec && m_aptSimTime >= rec->totalTime) {
        m_aptSimTime = rec->totalTime;
        m_aptSimRunning = false;
        m_aptSimPaused = false;
        m_aptSimTimer->stop();
    }
    updateAptSimulationState();
}

// 返回当前段「画到刀具当前位置」的部分段（end 用当前位置，圆弧的 mid 取部分扫掠角一半处）。
QVariantMap CamController::partialAptSegment(int index, const camx::cam::Vec3& pos,
                                             double offsetFrac) const
{
    const AptToolpathRecord* rec = activeAptRecord();
    if (!rec)
        return QVariantMap();
    QVariantMap m = rec->segments.at(index).toMap();
    m[QStringLiteral("end")] = pointToVariant(pos);
    const auto& seg = rec->toolpath.segments.at(static_cast<std::size_t>(index));
    if (const auto* arc = std::get_if<ArcGeometry>(&seg.geometry)) {
        const double partialSweep = arc->sweepAngle * offsetFrac;
        const Vec3 mid = arcPoint(*arc, arc->startAngle + partialSweep * 0.5);
        m[QStringLiteral("mid")] = pointToVariant(mid);
    }
    return m;
}

void CamController::updateAptSimulationState()
{
    const AptToolpathRecord* rec = activeAptRecord();
    const double t = m_aptSimTime;

    int segIdx = -1;
    double offsetFrac = 0.0;
    Vec3 pos{0.0, 0.0, 0.0};
    int lineIndex = -1;
    bool toolVisible = false;
    double motionDistance = 0.0;
    double currentFeed = 0.0;
    int revealFull = 0;
    QVariantMap revealPartial;
    Vec3 toolAxis{0.0, 0.0, 1.0};   // 当前刀具朝向 ijk（运动段按段起/终点轴插值；三轴恒为 +Z）

    if (rec && !rec->phases.isEmpty()) {
        // 定位当前相位：startTime <= t < startTime+duration（末相位含闭区间）。
        int phaseIdx = -1;
        for (int k = 0; k < rec->phases.size(); ++k) {
            const AptPhase& ph = rec->phases.at(k);
            const bool last = (k + 1 == rec->phases.size());
            if (t <= ph.startTime + ph.duration + 1e-9 || last) {
                phaseIdx = k;
                break;
            }
        }
        if (phaseIdx < 0)
            phaseIdx = rec->phases.size() - 1;

        const AptPhase& ph = rec->phases.at(phaseIdx);
        lineIndex = ph.lineIndex;
        toolVisible = ph.toolVisible;
        motionDistance = ph.motionDistance;

        if (ph.segIndex >= 0) {
            // 运动相位：刀具沿段插值；渐进显示已完整走过的段 + 当前段画到刀位处。
            segIdx = ph.segIndex;
            const double segLen = rec->segmentLength.at(segIdx);
            const double frac = ph.duration > 1e-12
                ? std::clamp((t - ph.startTime) / ph.duration, 0.0, 1.0)
                : 0.0;
            offsetFrac = frac;
            motionDistance = rec->segmentStart.at(segIdx) + frac * segLen;
            const auto& seg = rec->toolpath.segments.at(static_cast<std::size_t>(segIdx));
            if (const auto* line = std::get_if<LineGeometry>(&seg.geometry)) {
                pos = line->start + (line->end - line->start) * frac;
            } else if (const auto* arc = std::get_if<ArcGeometry>(&seg.geometry)) {
                pos = arcPoint(*arc, arc->startAngle + arc->sweepAngle * frac);
            }
            currentFeed = seg.feedRate;
            revealFull = segIdx;
            if (offsetFrac > 1e-9)
                revealPartial = partialAptSegment(segIdx, pos, offsetFrac);

            // 刀轴：段起点轴 = 上一段终点轴（首段起点轴 = 起始刀位点轴），终点轴 = 本段 toolAxis，
            // 沿段线性插值并归一化，使五轴刀路的刀轴随刀位连续变化（三轴刀路两轴恒同、结果仍为 +Z）。
            const Vec3 axisStart = (segIdx == 0)
                ? rec->startToolAxis
                : rec->toolpath.segments.at(static_cast<std::size_t>(segIdx - 1)).toolAxis;
            const Vec3 axisEnd = seg.toolAxis;
            const Vec3 axisInterp = axisStart + (axisEnd - axisStart) * frac;
            toolAxis = axisInterp.lengthSquared() > 1e-18 ? axisInterp.normalized() : axisEnd;
        } else {
            // 指令行（调刀/隐藏刀具）：刀具静止于上一运动段终点（起点处为首个刀位点）。
            pos = ph.pos;
            revealFull = ph.segIndexAfter;
            const int done = ph.segIndexAfter;
            toolAxis = (done == 0)
                ? rec->startToolAxis
                : rec->toolpath.segments.at(static_cast<std::size_t>(done - 1)).toolAxis;
        }
    }

    m_aptRevealFullCount = revealFull;
    m_aptRevealPartial = revealPartial;

    m_aptSimulation[QStringLiteral("running")] = m_aptSimRunning;
    m_aptSimulation[QStringLiteral("paused")] = m_aptSimPaused;
    m_aptSimulation[QStringLiteral("x")] = pos.x;
    m_aptSimulation[QStringLiteral("y")] = pos.y;
    m_aptSimulation[QStringLiteral("z")] = pos.z;
    m_aptSimulation[QStringLiteral("i")] = toolAxis.x;
    m_aptSimulation[QStringLiteral("j")] = toolAxis.y;
    m_aptSimulation[QStringLiteral("k")] = toolAxis.z;
    m_aptSimulation[QStringLiteral("segmentIndex")] = segIdx;
    m_aptSimulation[QStringLiteral("lineIndex")] = lineIndex;
    m_aptSimulation[QStringLiteral("toolVisible")] = m_aptSimRunning && toolVisible;
    m_aptSimulation[QStringLiteral("progress")] =
        (rec && rec->totalLength > 0.0) ? (motionDistance / rec->totalLength) : 0.0;
    m_aptSimulation[QStringLiteral("elapsed")] = m_aptSimTime;
    m_aptSimulation[QStringLiteral("totalTime")] = rec ? rec->totalTime : 0.0;
    m_aptSimulation[QStringLiteral("speed")] = m_aptSpeedMultiplier;
    m_aptSimulation[QStringLiteral("currentFeed")] = currentFeed;

    emit aptSimulationChanged();
}

void CamController::rebuildToolpath(const camx::cam::Operation& operation) {
    QVariantList polylines;

    struct Accum {
        bool rapid = false;
        QVariantList points;
        Vec3 last;
        bool valid = false;
    } current;

    const auto flush = [&]() {
        if (current.valid && current.points.size() >= 2) {
            QVariantMap line;
            line[QStringLiteral("rapid")] = current.rapid;
            line[QStringLiteral("points")] = current.points;
            polylines.append(line);
        }
        current = Accum{};
    };

    for (const auto& toolpath : operation.result.toolpaths) {
        for (const auto& segment : toolpath.segments) {
            std::vector<Vec3> points;
            sampleGeometry(segment.geometry, points);
            if (points.size() < 2)
                continue;

            const bool rapid = isRapidMotion(segment.motionType);
            if (!current.valid || current.rapid != rapid ||
                !samePoint(current.last, points.front())) {
                flush();
                current.rapid = rapid;
                current.valid = true;
                // 注意：不能直接 append(QVariantList)——Qt6 的 QList::append(const QList<T>&)
                // 是「追加全部元素」的重载,会把 [x,y,z] 摊平成 3 个连续 double。
                current.points.append(QVariant(pointToVariant(points.front())));
            }
            for (std::size_t i = 1; i < points.size(); ++i)
                current.points.append(QVariant(pointToVariant(points[i])));
            current.last = points.back();
        }
    }
    flush();

    m_toolpath = polylines;
    emit toolpathChanged();
}

void CamController::refreshLists() {
    QVariantList models;
    for (const auto& record : m_session.project().models) {
        QVariantMap entry;
        entry[QStringLiteral("id")] = QString::fromStdString(record.id);
        entry[QStringLiteral("name")] = QString::fromStdString(record.name);
        entry[QStringLiteral("path")] = QString::fromStdString(record.sourceFile);
        models.append(entry);
    }
    m_models = models;

    QVariantList operations;
    for (const auto& operation : m_session.project().operations) {
        QVariantMap entry;
        entry[QStringLiteral("id")] = QString::fromStdString(operation.id);
        entry[QStringLiteral("name")] = QString::fromStdString(operation.name);
        entry[QStringLiteral("type")] = operationTypeToIndex(operation.type);
        entry[QStringLiteral("typeName")] = QString::fromUtf8(operationDisplayName(operation.type));
        entry[QStringLiteral("state")] = QString::fromUtf8(operationStateName(operation.state));
        entry[QStringLiteral("stateText")] = operationStateText(operation.state);
        entry[QStringLiteral("status")] = QString::fromStdString(operation.statusMessage);
        entry[QStringLiteral("generated")] = operation.result.generated;
        entry[QStringLiteral("segments")] =
            static_cast<qulonglong>(operation.result.segmentCount());
        double length = 0.0;
        for (const auto& toolpath : operation.result.toolpaths)
            length += toolpath.totalLength;
        entry[QStringLiteral("length")] = length;
        entry[QStringLiteral("apt")] = aptRecordIndex(operation.id) >= 0;
        operations.append(entry);
    }
    m_operations = operations;

    emit modelsChanged();
    emit operationsChanged();
}

QVariantMap CamController::operationSummary(const camx::cam::Operation& operation) const {
    QVariantMap m;
    m[QStringLiteral("id")] = QString::fromStdString(operation.id);
    m[QStringLiteral("name")] = QString::fromStdString(operation.name);
    m[QStringLiteral("type")] = operationTypeToIndex(operation.type);
    m[QStringLiteral("typeName")] = QString::fromUtf8(operationDisplayName(operation.type));
    m[QStringLiteral("state")] = QString::fromUtf8(operationStateName(operation.state));
    m[QStringLiteral("stateText")] = operationStateText(operation.state);
    m[QStringLiteral("generated")] = operation.result.generated;
    return m;
}

QVariantMap CamController::operationDetails(const camx::cam::Operation& operation) const {
    QVariantMap m = operationSummary(operation);

    m[QStringLiteral("status")] = QString::fromStdString(operation.statusMessage);
    m[QStringLiteral("segments")] =
        static_cast<qulonglong>(operation.result.segmentCount());
    double length = 0.0;
    for (const auto& toolpath : operation.result.toolpaths)
        length += toolpath.totalLength;
    m[QStringLiteral("length")] = length;

    m[QStringLiteral("toolId")] = QString::fromStdString(operation.tool.id);
    m[QStringLiteral("toolName")] = QString::fromStdString(operation.tool.name);
    m[QStringLiteral("toolType")] = QString::fromUtf8(toolTypeName(operation.tool.type));
    m[QStringLiteral("toolDiameter")] = operation.tool.diameter;
    m[QStringLiteral("cornerRadius")] = operation.tool.cornerRadius;

    m[QStringLiteral("feed")] = operation.cutting.feedRate;
    m[QStringLiteral("spindle")] = operation.cutting.spindleSpeed;

    const camx::cam::OperationParameters& p = operation.params;
    m[QStringLiteral("stepover")] = p.stepover;
    m[QStringLiteral("stepdown")] = p.stepdown;
    m[QStringLiteral("stockAllowanceXY")] = p.stockAllowanceXY;
    m[QStringLiteral("stockAllowanceZ")] = p.stockAllowanceZ;
    m[QStringLiteral("topZ")] = p.topZ;
    m[QStringLiteral("bottomZ")] = p.bottomZ;
    m[QStringLiteral("safeZ")] = p.safeZ;
    m[QStringLiteral("clearanceZ")] = p.clearanceZ;
    m[QStringLiteral("leadInLength")] = p.leadInLength;
    m[QStringLiteral("leadOutLength")] = p.leadOutLength;
    m[QStringLiteral("peckDepth")] = p.peckDepth;
    m[QStringLiteral("dwell")] = p.dwell;
    m[QStringLiteral("useCannedCycle")] = p.useCannedCycle;
    m[QStringLiteral("includeHoles")] = p.includeHoles;
    m[QStringLiteral("cutAngleDeg")] = p.cutAngle * 180.0 / camx::cam::kPi;
    m[QStringLiteral("zTolerance")] = p.zTolerance;

    const bool drilling = operation.type == camx::cam::OperationType::Drilling ||
                          operation.type == camx::cam::OperationType::DeepDrilling;
    m[QStringLiteral("isDrilling")] = drilling;
    return m;
}

void CamController::setStatus(const QString& status) {
    if (status == m_status)
        return;
    m_status = status;
    emit statusChanged();
}
