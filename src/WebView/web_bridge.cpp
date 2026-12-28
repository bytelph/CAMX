#include "WebView/web_bridge.h"

#include "Gui/GraphicsViewport.h"
#include "Gui/MachineSimulationController.h"
#include "Gui/SimulationController.h"
#include "Sim/Stock/stock_cut_split.h"
#include "WebView/web_encoder.h"
#include "WebView/web_protocol.h"
#include "WebView/web_server.h"

#include <QDesktopServices>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMetaObject>
#include <QTimer>
#include <QUrl>

#include <algorithm>
#include <utility>

namespace {

using camx::sim::Mat4;
using camx::sim::TriMesh;

void appendFloats(QJsonArray& arr, const float* v, int n)
{
    for (int i = 0; i < n; ++i) arr.append(double(v[i]));
}

// 把一个网格追加到 meshes 数组，顶点/索引字节追加到 blobs。返回 meshes 下标。
int appendMeshJson(QList<QByteArray>& blobs, QJsonArray& meshes, const TriMesh& mesh,
                   const QList<QByteArray>& groupNames,
                   const QList<const std::vector<std::array<std::uint32_t, 3>>*>& groups)
{
    QJsonObject desc;
    const int vIdx = blobs.size();
    blobs.append(camx::web::packVec3(mesh.vertices));
    desc.insert(QStringLiteral("v"), vIdx);
    QJsonArray grpArr;
    for (int i = 0; i < groups.size() && i < groupNames.size(); ++i) {
        const int iIdx = blobs.size();
        blobs.append(camx::web::packTriangles(*groups[i]));
        QJsonObject g;
        g.insert(QStringLiteral("name"), QString::fromLatin1(groupNames[i]));
        g.insert(QStringLiteral("i"), iIdx);
        grpArr.append(g);
    }
    desc.insert(QStringLiteral("groups"), grpArr);
    desc.insert(QStringLiteral("vertexCount"), int(mesh.vertices.size()));
    const camx::sim::Aabb bb = mesh.boundingBox();
    QJsonArray b;
    b.append(bb.min.x);
    b.append(bb.min.y);
    b.append(bb.min.z);
    b.append(bb.max.x);
    b.append(bb.max.y);
    b.append(bb.max.z);
    desc.insert(QStringLiteral("bounds"), b);
    const int idx = meshes.size();
    meshes.append(desc);
    return idx;
}

int appendSingleMesh(QList<QByteArray>& blobs, QJsonArray& meshes, const TriMesh& mesh)
{
    const QList<QByteArray> names{QByteArrayLiteral("default")};
    const QList<const std::vector<std::array<std::uint32_t, 3>>*> groups{&mesh.triangles};
    return appendMeshJson(blobs, meshes, mesh, names, groups);
}

QJsonObject meshMessageHeader(const char* type, const TriMesh& mesh, QList<QByteArray>& blobs)
{
    QJsonObject header;
    header.insert(QStringLiteral("t"), QString::fromLatin1(type));
    QJsonArray meshes;
    appendSingleMesh(blobs, meshes, mesh);
    header.insert(QStringLiteral("meshes"), meshes);
    return header;
}

QJsonObject poseMessageHeader(const char* type, const Mat4& m, QList<QByteArray>& blobs)
{
    QJsonObject header;
    header.insert(QStringLiteral("t"), QString::fromLatin1(type));
    header.insert(QStringLiteral("m"), 0);
    blobs.append(camx::web::packMat4(m));
    return header;
}

QJsonObject boolMessage(const char* type, bool on)
{
    QJsonObject o;
    o.insert(QStringLiteral("t"), QString::fromLatin1(type));
    o.insert(QStringLiteral("on"), on);
    return o;
}

bool readBool(const QJsonValue& v, bool* out)
{
    if (!v.isBool()) return false;
    *out = v.toBool();
    return true;
}

struct SimWirePage {
    camx::sim::ChunkCoord key;
    std::shared_ptr<const TriMesh> mesh;
    std::shared_ptr<const std::vector<std::array<std::uint32_t, 3>>> stock;
    std::shared_ptr<const std::vector<std::array<std::uint32_t, 3>>> cut;
};

// 组装 sim.pages.set / sim.pages.upsert。页面共享一份顶点，stock/cut 两个索引组。
QByteArray encodeSimPages(const char* type, const camx::sim::Aabb& bounds, bool includeBounds,
                          bool fit, const std::vector<SimWirePage>& pages)
{
    QJsonObject header;
    header.insert(QStringLiteral("t"), QString::fromLatin1(type));
    if (includeBounds) {
        QJsonArray b;
        b.append(bounds.min.x);
        b.append(bounds.min.y);
        b.append(bounds.min.z);
        b.append(bounds.max.x);
        b.append(bounds.max.y);
        b.append(bounds.max.z);
        header.insert(QStringLiteral("stockBounds"), b);
        header.insert(QStringLiteral("fit"), fit);
    }
    QJsonArray pagesArr;
    QJsonArray meshes;
    QList<QByteArray> blobs;
    const QList<QByteArray> names{QByteArrayLiteral("stock"), QByteArrayLiteral("cut")};
    for (const SimWirePage& p : pages) {
        if (!p.mesh || p.mesh->triangles.empty()) continue;
        QJsonObject po;
        QJsonArray key;
        key.append(p.key.x);
        key.append(p.key.y);
        key.append(p.key.z);
        po.insert(QStringLiteral("key"), key);
        const QList<const std::vector<std::array<std::uint32_t, 3>>*> groups{
            p.stock.get(), p.cut.get()};
        po.insert(QStringLiteral("mesh"), appendMeshJson(blobs, meshes, *p.mesh, names, groups));
        pagesArr.append(po);
    }
    header.insert(QStringLiteral("pages"), pagesArr);
    header.insert(QStringLiteral("meshes"), meshes);
    return camx::web::makeBinaryFrame(header, blobs);
}

} // namespace

WebBridge::WebBridge(QObject* parent) : QObject(parent)
{
    m_server = new WebServer(this);
    m_encoder = new WebEncoder(this);
    connect(m_encoder, &WebEncoder::frameReady, this,
            [this](const QByteArray& frame, int clientId, bool asText) {
                if (!m_listening) return;
                if (asText) {
                    if (clientId == 0) m_server->broadcastText(frame);
                    else m_server->sendText(clientId, frame);
                } else {
                    if (clientId == 0) m_server->broadcastBinary(frame);
                    else m_server->sendBinary(clientId, frame);
                }
            });
    connect(m_server, &WebServer::clientConnected, this, &WebBridge::onClientConnected);
    connect(m_server, &WebServer::clientDisconnected, this,
            [this](int) { emit clientCountChanged(); });
    connect(m_server, &WebServer::textMessage, this, &WebBridge::onClientText);
}

WebBridge::~WebBridge()
{
    if (m_viewport) m_viewport->setFeed(nullptr);
    for (auto& c : m_viewConnections) disconnect(c);
    for (auto& c : m_simConnections) disconnect(c);
    for (auto& c : m_machineConnections) disconnect(c);
    if (m_server) m_server->stop();
}

QString WebBridge::url() const
{
    if (!m_listening) return {};
    return QStringLiteral("http://127.0.0.1:%1/").arg(m_server->port());
}

int WebBridge::port() const
{
    return m_listening ? int(m_server->port()) : 0;
}

int WebBridge::clientCount() const
{
    return m_server ? m_server->clientCount() : 0;
}

void WebBridge::setViewport(GraphicsViewport* viewport)
{
    if (m_viewport == viewport) return;
    for (auto& c : m_viewConnections) disconnect(c);
    m_viewConnections.clear();
    if (m_viewport) m_viewport->setFeed(nullptr);
    m_viewport = viewport;
    if (m_viewport) {
        GraphicsViewport* vp = m_viewport;
        m_viewport->setFeed(this);
        const auto onView = [this](const char*) { scheduleViewConfig(); };
        m_viewConnections.push_back(connect(vp, &GraphicsViewport::displayModeChanged, this,
                                            [this] { scheduleViewConfig(); }));
        m_viewConnections.push_back(connect(vp, &GraphicsViewport::isMeshModelChanged, this,
                                            [this] { scheduleViewConfig(); }));
        m_viewConnections.push_back(connect(vp, &GraphicsViewport::gridVisibleChanged, this,
                                            [this] { scheduleViewConfig(); }));
        m_viewConnections.push_back(connect(vp, &GraphicsViewport::originVisibleChanged, this,
                                            [this] { scheduleViewConfig(); }));
        m_viewConnections.push_back(connect(
            vp, &GraphicsViewport::simulationSmoothShadingChanged, this, [this] {
                scheduleViewConfig();
                if (!m_listening) return;
                const bool on = m_viewport ? m_viewport->simulationSmoothShading() : false;
                m_server->broadcastText(camx::web::makeTextFrame(boolMessage("sim.smooth", on)));
            }));
        (void)onView;
        scheduleViewConfig();
    }
    emit viewportChanged();
}

void WebBridge::setSimulation(SimulationController* simulation)
{
    if (m_simulation == simulation) return;
    for (auto& c : m_simConnections) disconnect(c);
    m_simConnections.clear();
    m_simulation = simulation;
    if (m_simulation) {
        SimulationController* s = m_simulation;
        const auto sched = [this] { scheduleSimState(); };
        m_simConnections.push_back(connect(s, &SimulationController::runningChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::statusChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::progressChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::currentStepChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::totalStepsChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::displayStepChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::scrubEnabledChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::elapsedSecondsChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::remainingSecondsChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::timelinePlayingChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::playbackSpeedChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::showToolChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::showSweptVolumeChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::dexelStepChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::finalOnlyChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::threeAxisModelChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::exportBusyChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::exportReadyChanged, this, sched));
        m_simConnections.push_back(connect(s, &SimulationController::exportStatusChanged, this, sched));
        scheduleSimState();
    }
    emit simulationChanged();
}

void WebBridge::setMachineSimulation(MachineSimulationController* machine)
{
    if (m_machine == machine) return;
    for (auto& c : m_machineConnections) disconnect(c);
    m_machineConnections.clear();
    m_machine = machine;
    if (m_machine) {
        MachineSimulationController* m = m_machine;
        const auto sched = [this] { scheduleMachineState(); };
        m_machineConnections.push_back(connect(m, &MachineSimulationController::statusChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::machineNameChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::machineInfoChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::busyChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::displayStepChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::totalStepsChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::scrubEnabledChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::timelinePlayingChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::playbackSpeedChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::showEnclosureChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::showToolChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::showStockChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::showWorkpieceChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::doorOpenChanged,
                                              this, sched));
        m_machineConnections.push_back(connect(m, &MachineSimulationController::machineVisibleChanged,
                                              this, sched));
        scheduleMachineState();
    }
    emit machineSimulationChanged();
}

void WebBridge::start()
{
    if (m_listening) return;
    QString err;
    if (!m_server->start(camx::web::kDefaultPort, &err)) {
        m_lastError = err.isEmpty() ? QStringLiteral("无法监听本地端口") : err;
        emit lastErrorChanged();
        return;
    }
    m_lastError.clear();
    m_listening = true;
    emit listeningChanged();
    emit urlChanged();
    emit clientCountChanged();
    broadcastViewConfig();
    broadcastMachineState();
    broadcastSimState();
}

void WebBridge::stop()
{
    if (m_server) m_server->stop();
    if (m_listening) {
        m_listening = false;
        emit listeningChanged();
        emit urlChanged();
        emit clientCountChanged();
    }
}

void WebBridge::toggle()
{
    if (!m_listening) start();
    if (m_listening) openInBrowser();
}

void WebBridge::openInBrowser()
{
    if (m_listening) QDesktopServices::openUrl(QUrl(url()));
}

void WebBridge::onClientConnected(int clientId)
{
    emit clientCountChanged();
    sendSnapshot(clientId);
}

// ---------------------------------------------------------------------------
// 状态/配置消息
// ---------------------------------------------------------------------------

QJsonObject WebBridge::buildViewConfig() const
{
    QJsonObject o;
    o.insert(QStringLiteral("t"), QStringLiteral("view.config"));
    QJsonArray bg;
    bg.append(0.95294);
    bg.append(0.95294);
    bg.append(0.95294);
    o.insert(QStringLiteral("background"), bg);
    const bool preview = m_viewport && m_viewport->previewMode();
    if (preview) {
        QJsonArray white;
        white.append(1.0);
        white.append(1.0);
        white.append(1.0);
        o.insert(QStringLiteral("background"), white);
    }
    o.insert(QStringLiteral("displayMode"), m_viewport ? m_viewport->displayMode() : 0);
    o.insert(QStringLiteral("isMeshModel"), m_viewport ? m_viewport->isMeshModel() : false);
    o.insert(QStringLiteral("gridVisible"), m_viewport ? m_viewport->gridVisible() : false);
    o.insert(QStringLiteral("originVisible"), m_viewport ? m_viewport->originVisible() : true);
    o.insert(QStringLiteral("simSmoothShading"),
             m_viewport ? m_viewport->simulationSmoothShading() : false);
    o.insert(QStringLiteral("previewMode"), preview);
    return o;
}

void WebBridge::scheduleViewConfig()
{
    if (m_viewConfigScheduled) return;
    m_viewConfigScheduled = true;
    QTimer::singleShot(0, this, [this] {
        m_viewConfigScheduled = false;
        broadcastViewConfig();
    });
}

void WebBridge::broadcastViewConfig()
{
    if (!m_listening) return;
    m_server->broadcastText(camx::web::makeTextFrame(buildViewConfig()));
}

QJsonObject WebBridge::buildMachineState() const
{
    QJsonObject o;
    o.insert(QStringLiteral("t"), QStringLiteral("machine.state"));
    const MachineSimulationController* m = m_machine;
    if (m) {
        o.insert(QStringLiteral("status"), m->status());
        o.insert(QStringLiteral("machineName"), m->machineName());
        o.insert(QStringLiteral("machineInfo"), m->machineInfo());
        o.insert(QStringLiteral("busy"), m->busy());
        o.insert(QStringLiteral("displayStep"), m->displayStep());
        o.insert(QStringLiteral("totalSteps"), m->totalSteps());
        o.insert(QStringLiteral("scrubEnabled"), m->scrubEnabled());
        o.insert(QStringLiteral("timelinePlaying"), m->timelinePlaying());
        o.insert(QStringLiteral("playbackSpeed"), m->playbackSpeed());
        o.insert(QStringLiteral("showEnclosure"), m->showEnclosure());
        o.insert(QStringLiteral("showTool"), m->showTool());
        o.insert(QStringLiteral("showStock"), m->showStock());
        o.insert(QStringLiteral("showWorkpiece"), m->showWorkpiece());
        o.insert(QStringLiteral("doorOpen"), m->doorOpen());
        o.insert(QStringLiteral("machineVisible"), m->machineVisible());
    }
    return o;
}

void WebBridge::scheduleMachineState()
{
    if (m_machineStateScheduled) return;
    m_machineStateScheduled = true;
    QTimer::singleShot(0, this, [this] {
        m_machineStateScheduled = false;
        broadcastMachineState();
    });
}

void WebBridge::broadcastMachineState()
{
    if (!m_listening) return;
    m_server->broadcastText(camx::web::makeTextFrame(buildMachineState()));
}

QJsonObject WebBridge::buildSimState() const
{
    QJsonObject o;
    o.insert(QStringLiteral("t"), QStringLiteral("sim.state"));
    const SimulationController* s = m_simulation;
    if (s) {
        o.insert(QStringLiteral("running"), s->running());
        o.insert(QStringLiteral("status"), s->status());
        o.insert(QStringLiteral("progress"), s->progress());
        o.insert(QStringLiteral("currentStep"), s->currentStep());
        o.insert(QStringLiteral("totalSteps"), s->totalSteps());
        o.insert(QStringLiteral("displayStep"), s->displayStep());
        o.insert(QStringLiteral("scrubEnabled"), s->scrubEnabled());
        o.insert(QStringLiteral("elapsedSeconds"), s->elapsedSeconds());
        o.insert(QStringLiteral("remainingSeconds"), s->remainingSeconds());
        o.insert(QStringLiteral("timelinePlaying"), s->timelinePlaying());
        o.insert(QStringLiteral("playbackSpeed"), s->playbackSpeed());
        o.insert(QStringLiteral("showSweptVolume"), s->showSweptVolume());
        o.insert(QStringLiteral("showTool"), s->showTool());
        o.insert(QStringLiteral("stockVisible"), s->stockVisible());
        o.insert(QStringLiteral("dexelStep"), s->dexelStep());
        o.insert(QStringLiteral("finalOnly"), s->finalOnly());
        o.insert(QStringLiteral("threeAxisModel"), s->threeAxisModel());
        o.insert(QStringLiteral("exportBusy"), s->exportBusy());
        o.insert(QStringLiteral("exportReady"), s->exportReady());
        o.insert(QStringLiteral("exportStatus"), s->exportStatus());
    }
    return o;
}

void WebBridge::scheduleSimState()
{
    if (m_simStateScheduled) return;
    m_simStateScheduled = true;
    QTimer::singleShot(0, this, [this] {
        m_simStateScheduled = false;
        broadcastSimState();
    });
}

void WebBridge::broadcastSimState()
{
    if (!m_listening) return;
    m_server->broadcastText(camx::web::makeTextFrame(buildSimState()));
}

void WebBridge::sendSnapshot(int clientId)
{
    m_server->sendText(clientId, camx::web::makeTextFrame(
                                     QJsonObject{{QStringLiteral("t"), QStringLiteral("hello")},
                                                 {QStringLiteral("protocol"),
                                                  camx::web::kProtocolVersion}}));
    m_server->sendText(clientId, camx::web::makeTextFrame(buildViewConfig()));
    postModelMesh(clientId);
    // 普通仿真快照
    postSimStockRef(clientId);
    postSimPagesSet(clientId);
    postSimToolMesh(clientId);
    postSimToolPose(clientId);
    if (m_simToolVisible >= 0)
        m_server->sendText(clientId, camx::web::makeTextFrame(
                                         boolMessage("sim.tool.visible", m_simToolVisible != 0)));
    postSimSweptMesh(clientId);
    postSimStockPose(clientId);
    if (m_simStockVisible >= 0)
        m_server->sendText(clientId, camx::web::makeTextFrame(
                                         boolMessage("sim.stock.visible", m_simStockVisible != 0)));
    m_server->sendText(clientId, camx::web::makeTextFrame(
                                     boolMessage("sim.smooth",
                                                 m_viewport ? m_viewport->simulationSmoothShading()
                                                            : false)));
    m_server->sendText(clientId, camx::web::makeTextFrame(buildSimState()));
    // 机床快照：parts -> transforms -> visibility -> 由属体
    postMachineParts(clientId);
    postMachineTransforms(clientId);
    postMachineVisibility(clientId);
    postMachineToolMesh(clientId);
    postMachineToolPose(clientId);
    if (m_machineToolVisible >= 0)
        m_server->sendText(clientId, camx::web::makeTextFrame(
                                         boolMessage("machine.tool.visible", m_machineToolVisible != 0)));
    postMachineStockMesh(clientId);
    postMachineStockPose(clientId);
    if (m_machineStockVisible >= 0)
        m_server->sendText(clientId, camx::web::makeTextFrame(
                                         boolMessage("machine.stock.visible", m_machineStockVisible != 0)));
    postMachineWorkpieceMesh(clientId);
    postMachineWorkpiecePose(clientId);
    if (m_machineWorkpieceVisible >= 0)
        m_server->sendText(clientId, camx::web::makeTextFrame(
                                         boolMessage("machine.workpiece.visible",
                                                     m_machineWorkpieceVisible != 0)));
    m_server->sendText(clientId, camx::web::makeTextFrame(buildMachineState()));
}

// ---------------------------------------------------------------------------
// 编码投递
// ---------------------------------------------------------------------------

void WebBridge::postBinary(int clientId, std::function<QByteArray()> job)
{
    if (m_encoder) m_encoder->post(std::move(job), clientId, false);
}

void WebBridge::postText(int clientId, std::function<QByteArray()> job)
{
    if (m_encoder) m_encoder->post(std::move(job), clientId, true);
}

// ---------------------------------------------------------------------------
// 机床显示馈送
// ---------------------------------------------------------------------------

void WebBridge::onMachineSetParts(const std::vector<MachinePartMesh>& parts)
{
    m_machineParts = std::make_shared<const std::vector<MachinePartMesh>>(parts);
    postMachineParts(0);
}

void WebBridge::postMachineParts(int clientId)
{
    if (!m_machineParts) return;
    auto parts = m_machineParts;
    postBinary(clientId, [parts]() {
        QJsonObject header;
        header.insert(QStringLiteral("t"), QStringLiteral("machine.parts.set"));
        QJsonArray partsArr;
        QJsonArray meshes;
        QList<QByteArray> blobs;
        for (const MachinePartMesh& part : *parts) {
            QJsonObject p;
            p.insert(QStringLiteral("id"), part.id);
            QJsonArray color;
            color.append(double(part.r));
            color.append(double(part.g));
            color.append(double(part.b));
            p.insert(QStringLiteral("color"), color);
            p.insert(QStringLiteral("transparency"), part.transparency);
            p.insert(QStringLiteral("ambient"), double(part.ambient));
            p.insert(QStringLiteral("diffuse"), double(part.diffuse));
            p.insert(QStringLiteral("specular"), double(part.specular));
            p.insert(QStringLiteral("shininess"), double(part.shininess));
            p.insert(QStringLiteral("visible"), part.visible);
            if (!part.mesh.triangles.empty() && !part.mesh.vertices.empty()) {
                p.insert(QStringLiteral("mesh"), appendSingleMesh(blobs, meshes, part.mesh));
            } else {
                p.insert(QStringLiteral("mesh"), QJsonValue::Null);
            }
            partsArr.append(p);
        }
        header.insert(QStringLiteral("parts"), partsArr);
        header.insert(QStringLiteral("meshes"), meshes);
        return camx::web::makeBinaryFrame(header, blobs);
    });
}

void WebBridge::onMachineSetPartTransforms(const std::vector<camx::sim::Mat4>& worlds)
{
    m_machineTransforms = std::make_shared<const std::vector<Mat4>>(worlds);
    postMachineTransforms(0);
}

void WebBridge::postMachineTransforms(int clientId)
{
    if (!m_machineTransforms) return;
    auto worlds = m_machineTransforms;
    postBinary(clientId, [worlds]() {
        QJsonObject header;
        header.insert(QStringLiteral("t"), QStringLiteral("machine.parts.transforms"));
        header.insert(QStringLiteral("count"), int(worlds->size()));
        header.insert(QStringLiteral("m"), 0);
        QList<QByteArray> blobs{camx::web::packMat4s(*worlds)};
        return camx::web::makeBinaryFrame(header, blobs);
    });
}

void WebBridge::onMachineSetVisibility(const std::vector<bool>& visible)
{
    m_machineVisibility = std::make_shared<const std::vector<bool>>(visible);
    postMachineVisibility(0);
}

void WebBridge::postMachineVisibility(int clientId)
{
    if (!m_machineVisibility) return;
    auto vis = m_machineVisibility;
    postText(clientId, [vis]() {
        QJsonObject header;
        header.insert(QStringLiteral("t"), QStringLiteral("machine.parts.visible"));
        QJsonArray arr;
        for (bool v : *vis) arr.append(v);
        header.insert(QStringLiteral("visible"), arr);
        return camx::web::makeTextFrame(header);
    });
}

void WebBridge::onMachineSetToolMesh(const camx::sim::TriMesh& mesh)
{
    m_machineToolMesh = std::make_shared<const TriMesh>(mesh);
    postMachineToolMesh(0);
}

void WebBridge::postMachineToolMesh(int clientId)
{
    if (!m_machineToolMesh) return;
    auto mesh = m_machineToolMesh;
    postBinary(clientId, [mesh]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(meshMessageHeader("machine.tool.mesh", *mesh, blobs),
                                          blobs);
    });
}

void WebBridge::onMachineSetToolPose(const camx::sim::Mat4& pose)
{
    m_machineToolPose = std::make_shared<const Mat4>(pose);
    postMachineToolPose(0);
}

void WebBridge::postMachineToolPose(int clientId)
{
    if (!m_machineToolPose) return;
    auto pose = m_machineToolPose;
    postBinary(clientId, [pose]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(poseMessageHeader("machine.tool.pose", *pose, blobs),
                                          blobs);
    });
}

void WebBridge::onMachineSetToolVisible(bool on)
{
    m_machineToolVisible = on ? 1 : 0;
    postText(0, [this, on] {
        return camx::web::makeTextFrame(boolMessage("machine.tool.visible", on));
    });
}

void WebBridge::onMachineSetStockMesh(const camx::sim::TriMesh& mesh)
{
    m_machineStockMesh = std::make_shared<const TriMesh>(mesh);
    postMachineStockMesh(0);
}

void WebBridge::postMachineStockMesh(int clientId)
{
    if (!m_machineStockMesh) return;
    auto mesh = m_machineStockMesh;
    postBinary(clientId, [mesh]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(meshMessageHeader("machine.stock.mesh", *mesh, blobs),
                                          blobs);
    });
}

void WebBridge::onMachineSetStockPose(const camx::sim::Mat4& pose)
{
    m_machineStockPose = std::make_shared<const Mat4>(pose);
    postMachineStockPose(0);
}

void WebBridge::postMachineStockPose(int clientId)
{
    if (!m_machineStockPose) return;
    auto pose = m_machineStockPose;
    postBinary(clientId, [pose]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(poseMessageHeader("machine.stock.pose", *pose, blobs),
                                          blobs);
    });
}

void WebBridge::onMachineSetStockVisible(bool on)
{
    m_machineStockVisible = on ? 1 : 0;
    postText(0, [on] {
        return camx::web::makeTextFrame(boolMessage("machine.stock.visible", on));
    });
}

void WebBridge::onMachineSetWorkpieceMesh(const camx::sim::TriMesh& mesh)
{
    m_machineWorkpieceMesh = std::make_shared<const TriMesh>(mesh);
    postMachineWorkpieceMesh(0);
}

void WebBridge::postMachineWorkpieceMesh(int clientId)
{
    if (!m_machineWorkpieceMesh) return;
    auto mesh = m_machineWorkpieceMesh;
    postBinary(clientId, [mesh]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(
            meshMessageHeader("machine.workpiece.mesh", *mesh, blobs), blobs);
    });
}

void WebBridge::onMachineSetWorkpiecePose(const camx::sim::Mat4& pose)
{
    m_machineWorkpiecePose = std::make_shared<const Mat4>(pose);
    postMachineWorkpiecePose(0);
}

void WebBridge::postMachineWorkpiecePose(int clientId)
{
    if (!m_machineWorkpiecePose) return;
    auto pose = m_machineWorkpiecePose;
    postBinary(clientId, [pose]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(
            poseMessageHeader("machine.workpiece.pose", *pose, blobs), blobs);
    });
}

void WebBridge::onMachineSetWorkpieceVisible(bool on)
{
    m_machineWorkpieceVisible = on ? 1 : 0;
    postText(0, [on] {
        return camx::web::makeTextFrame(boolMessage("machine.workpiece.visible", on));
    });
}

void WebBridge::onMachineClear()
{
    m_machineParts.reset();
    m_machineTransforms.reset();
    m_machineVisibility.reset();
    m_machineToolMesh.reset();
    m_machineToolPose.reset();
    m_machineToolVisible = -1;
    m_machineStockMesh.reset();
    m_machineStockPose.reset();
    m_machineStockVisible = -1;
    m_machineWorkpieceMesh.reset();
    m_machineWorkpiecePose.reset();
    m_machineWorkpieceVisible = -1;
    postText(0, [] {
        QJsonObject o;
        o.insert(QStringLiteral("t"), QStringLiteral("machine.clear"));
        return camx::web::makeTextFrame(o);
    });
}

// ---------------------------------------------------------------------------
// 普通仿真显示馈送
// ---------------------------------------------------------------------------

void WebBridge::splitPage(SimPage& page) const
{
    if (!page.mesh) {
        page.stockTris.clear();
        page.cutTris.clear();
        return;
    }
    if (!m_simStockBoundsValid) {
        page.stockTris = page.mesh->triangles;
        page.cutTris.clear();
        return;
    }
    camx::sim::StockCutSplit s = camx::sim::splitStockAndCutTris(
        *page.mesh, m_simStockBounds, m_simEps, m_simStockIndex.get());
    page.stockTris = std::move(s.stock);
    page.cutTris = std::move(s.cut);
}

void WebBridge::ensureSimStockIndexFromPages()
{
    if (m_simStockIndex) return;
    camx::sim::TriMesh merged;
    for (const auto& kv : m_simPages) {
        const camx::sim::TriMesh* m = kv.second.mesh.get();
        if (!m || m->triangles.empty() || m->vertices.empty()) continue;
        const std::uint32_t base = static_cast<std::uint32_t>(merged.vertices.size());
        merged.vertices.insert(merged.vertices.end(), m->vertices.begin(), m->vertices.end());
        for (const auto& t : m->triangles) merged.triangles.push_back({t[0] + base, t[1] + base, t[2] + base});
    }
    if (merged.triangles.empty()) return;
    auto index = std::make_shared<camx::sim::StockSurfaceIndex>();
    // 与 Qt applySimulationPageSet 一致：容差按仿真真值 stockBounds 的对角线计算。
    const camx::sim::Vec3 e = m_simStockBounds.extent();
    const double diag = std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z);
    const double tol = std::clamp(std::max(diag * 1.5e-4, 0.02), 0.02, 0.2);
    index->build(merged, tol);
    m_simStockIndex = std::move(index);
}

void WebBridge::recomputeAllSimSplits()
{
    for (auto& kv : m_simPages) splitPage(kv.second);
}

void WebBridge::applySimPageSet(const camx::sim::Aabb& stockBounds,
                                std::vector<camx::sim::ChunkPageMesh> pages, bool fit)
{
    m_simPages.clear();
    m_simStockBounds = stockBounds;
    m_simStockBoundsValid = true;
    const camx::sim::Vec3 e = stockBounds.extent();
    const double diag = std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z);
    m_simEps = std::max(1e-6, 1e-5 * diag);

    if (!m_simStockIndex && m_simStockRefMesh && !m_simStockRefMesh->triangles.empty()) {
        auto index = std::make_shared<camx::sim::StockSurfaceIndex>();
        index->build(*m_simStockRefMesh,
                     camx::sim::StockSurfaceIndex::defaultTolerance(*m_simStockRefMesh));
        m_simStockIndex = std::move(index);
    }
    for (camx::sim::ChunkPageMesh& p : pages) {
        if (!p.mesh || p.mesh->triangles.empty()) continue;
        SimPage entry;
        entry.mesh = p.mesh;
        m_simPages[p.key] = std::move(entry);
    }
    ensureSimStockIndexFromPages();
    recomputeAllSimSplits();

    std::vector<SimWirePage> wire;
    wire.reserve(m_simPages.size());
    for (const auto& kv : m_simPages) {
        SimWirePage w;
        w.key = kv.first;
        w.mesh = kv.second.mesh;
        w.stock = std::make_shared<const std::vector<std::array<std::uint32_t, 3>>>(kv.second.stockTris);
        w.cut = std::make_shared<const std::vector<std::array<std::uint32_t, 3>>>(kv.second.cutTris);
        wire.push_back(std::move(w));
    }
    const camx::sim::Aabb bounds = m_simStockBounds;
    postBinary(0, [bounds, fit, wire]() {
        return encodeSimPages("sim.pages.set", bounds, true, fit, wire);
    });
}

void WebBridge::onSimulationBegin(const camx::sim::TriMesh& mesh)
{
    std::vector<camx::sim::ChunkPageMesh> pages;
    pages.push_back({camx::sim::ChunkCoord{0, 0, 0},
                     std::make_shared<const camx::sim::TriMesh>(mesh)});
    applySimPageSet(mesh.boundingBox(), std::move(pages), true);
}

void WebBridge::onSimulationShowWorkpiece(const camx::sim::TriMesh& mesh)
{
    auto meshPtr = std::make_shared<const camx::sim::TriMesh>(mesh);
    if (!m_simStockBoundsValid) {
        m_simStockBounds = mesh.boundingBox();
        m_simStockBoundsValid = true;
        const camx::sim::Vec3 e = m_simStockBounds.extent();
        m_simEps = std::max(1e-6, 1e-5 * std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z));
        m_simPages.clear();
    }
    // 与 Qt setSimulationWorkpiece 一致：只要索引缺失且 bounds 有效，就用当前帧网格重建。
    if (!m_simStockIndex && m_simStockBoundsValid && !mesh.triangles.empty()) {
        const camx::sim::Vec3 e = m_simStockBounds.extent();
        const double diag = std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z);
        const double tol = std::clamp(std::max(diag * 1.5e-4, 0.02), 0.02, 0.2);
        auto index = std::make_shared<camx::sim::StockSurfaceIndex>();
        index->build(mesh, tol);
        m_simStockIndex = std::move(index);
    }
    const camx::sim::ChunkCoord key{0, 0, 0};
    SimPage entry;
    entry.mesh = meshPtr;
    splitPage(entry);
    m_simPages[key] = std::move(entry);
    postSimPagesUpsert(0, {key});
}

void WebBridge::onSimulationSetStockReferenceMesh(const camx::sim::TriMesh& mesh)
{
    if (mesh.triangles.empty() || mesh.vertices.empty()) {
        m_simStockRefMesh.reset();
        m_simStockIndex.reset();
        postText(0, [] {
            QJsonObject o;
            o.insert(QStringLiteral("t"), QStringLiteral("sim.stockRef"));
            o.insert(QStringLiteral("mesh"), QJsonValue::Null);
            return camx::web::makeTextFrame(o);
        });
        return;
    }
    m_simStockRefMesh = std::make_shared<const camx::sim::TriMesh>(mesh);
    auto index = std::make_shared<camx::sim::StockSurfaceIndex>();
    index->build(mesh, camx::sim::StockSurfaceIndex::defaultTolerance(mesh));
    m_simStockIndex = std::move(index);
    postSimStockRef(0);
    if (!m_simPages.empty()) {
        recomputeAllSimSplits();
        std::vector<camx::sim::ChunkCoord> keys;
        for (const auto& kv : m_simPages) keys.push_back(kv.first);
        postSimPagesUpsert(0, keys);
    }
}

void WebBridge::onSimulationSetPages(const camx::sim::Aabb& stockBounds,
                                     const std::vector<camx::sim::ChunkPageMesh>& pages, bool fit)
{
    applySimPageSet(stockBounds, pages, fit);
}

void WebBridge::onSimulationShowPages(const std::vector<camx::sim::ChunkPageMesh>& pages)
{
    std::vector<camx::sim::ChunkCoord> keys;
    for (const camx::sim::ChunkPageMesh& p : pages) {
        if (!p.mesh) continue;
        SimPage entry;
        entry.mesh = p.mesh;
        splitPage(entry);
        m_simPages[p.key] = std::move(entry);
        keys.push_back(p.key);
    }
    if (!keys.empty()) postSimPagesUpsert(0, keys);
}

void WebBridge::onSimulationRemovePages(const std::vector<camx::sim::ChunkCoord>& keys)
{
    std::vector<camx::sim::ChunkCoord> removed;
    for (const auto& key : keys) {
        if (m_simPages.erase(key) > 0) removed.push_back(key);
    }
    if (removed.empty()) return;
    postText(0, [removed] {
        QJsonObject o;
        o.insert(QStringLiteral("t"), QStringLiteral("sim.pages.remove"));
        QJsonArray arr;
        for (const auto& k : removed) {
            QJsonArray key;
            key.append(k.x);
            key.append(k.y);
            key.append(k.z);
            arr.append(key);
        }
        o.insert(QStringLiteral("keys"), arr);
        return camx::web::makeTextFrame(o);
    });
}

void WebBridge::onSimulationSetToolMesh(const camx::sim::TriMesh& mesh)
{
    m_simToolMesh = std::make_shared<const camx::sim::TriMesh>(mesh);
    postSimToolMesh(0);
}

void WebBridge::onSimulationShowTool(const camx::sim::ToolPose& pose)
{
    camx::sim::Mat4 local = camx::sim::Mat4::translation(pose.tipPosition) *
                            camx::sim::Mat4::rotation(camx::sim::Quat::fromTwoVectors(
                                {0.0, 0.0, 1.0}, pose.toolAxis.normalized()));
    m_simToolPose = std::make_shared<const camx::sim::Mat4>(local);
    postSimToolPose(0);
}

void WebBridge::onSimulationSetToolVisible(bool on)
{
    m_simToolVisible = on ? 1 : 0;
    postText(0, [on] {
        return camx::web::makeTextFrame(boolMessage("sim.tool.visible", on));
    });
}

void WebBridge::onSimulationSetSweptVolume(const camx::sim::TriMesh& mesh)
{
    if (mesh.triangles.empty() || mesh.vertices.empty()) {
        onSimulationClearSweptVolume();
        return;
    }
    m_simSweptMesh = std::make_shared<const camx::sim::TriMesh>(mesh);
    postSimSweptMesh(0);
}

void WebBridge::onSimulationClearSweptVolume()
{
    m_simSweptMesh.reset();
    postText(0, [] {
        QJsonObject o;
        o.insert(QStringLiteral("t"), QStringLiteral("sim.swept.clear"));
        return camx::web::makeTextFrame(o);
    });
}

void WebBridge::onSimulationClear()
{
    m_simPages.clear();
    m_simStockRefMesh.reset();
    m_simStockIndex.reset();
    m_simStockBounds = camx::sim::Aabb{};
    m_simStockBoundsValid = false;
    m_simEps = 1e-6;
    m_simToolMesh.reset();
    m_simToolPose.reset();
    // Qt clearSimulation 保留刀具可见性偏好（m_simToolVisible 不清零），毛坯恢复可见。
    m_simSweptMesh.reset();
    m_simStockPose.reset();
    m_simStockVisible = 1;
    postText(0, [] {
        QJsonObject o;
        o.insert(QStringLiteral("t"), QStringLiteral("sim.clear"));
        return camx::web::makeTextFrame(o);
    });
}

void WebBridge::onSimulationSetStockPose(const camx::sim::Mat4& pose)
{
    m_simStockPose = std::make_shared<const camx::sim::Mat4>(pose);
    postSimStockPose(0);
}

void WebBridge::onSimulationSetStockVisible(bool on)
{
    m_simStockVisible = on ? 1 : 0;
    postText(0, [on] {
        return camx::web::makeTextFrame(boolMessage("sim.stock.visible", on));
    });
    // Qt 侧/QML 切换毛坯可见性时同步刷新 sim.state.stockVisible（无对应控制器信号）。
    scheduleSimState();
}

void WebBridge::postSimStockRef(int clientId)
{
    if (!m_simStockRefMesh) {
        if (clientId != 0) return; // 快照里未设置就不发
        return;
    }
    auto mesh = m_simStockRefMesh;
    postBinary(clientId, [mesh]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(meshMessageHeader("sim.stockRef", *mesh, blobs), blobs);
    });
}

void WebBridge::postSimPagesSet(int clientId)
{
    if (m_simPages.empty() && !m_simStockBoundsValid) return;
    std::vector<SimWirePage> wire;
    wire.reserve(m_simPages.size());
    for (const auto& kv : m_simPages) {
        SimWirePage w;
        w.key = kv.first;
        w.mesh = kv.second.mesh;
        w.stock = std::make_shared<const std::vector<std::array<std::uint32_t, 3>>>(kv.second.stockTris);
        w.cut = std::make_shared<const std::vector<std::array<std::uint32_t, 3>>>(kv.second.cutTris);
        wire.push_back(std::move(w));
    }
    const camx::sim::Aabb bounds = m_simStockBounds;
    postBinary(clientId, [bounds, wire]() {
        return encodeSimPages("sim.pages.set", bounds, true, false, wire);
    });
}

void WebBridge::postSimPagesUpsert(int clientId, const std::vector<camx::sim::ChunkCoord>& keys)
{
    std::vector<SimWirePage> wire;
    for (const auto& key : keys) {
        auto it = m_simPages.find(key);
        if (it == m_simPages.end()) continue;
        SimWirePage w;
        w.key = key;
        w.mesh = it->second.mesh;
        w.stock = std::make_shared<const std::vector<std::array<std::uint32_t, 3>>>(it->second.stockTris);
        w.cut = std::make_shared<const std::vector<std::array<std::uint32_t, 3>>>(it->second.cutTris);
        wire.push_back(std::move(w));
    }
    if (wire.empty()) return;
    const camx::sim::Aabb bounds = m_simStockBounds;
    postBinary(clientId, [bounds, wire]() {
        return encodeSimPages("sim.pages.upsert", bounds, false, false, wire);
    });
}

void WebBridge::postSimToolMesh(int clientId)
{
    if (!m_simToolMesh) return;
    auto mesh = m_simToolMesh;
    postBinary(clientId, [mesh]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(meshMessageHeader("sim.tool.mesh", *mesh, blobs), blobs);
    });
}

void WebBridge::postSimToolPose(int clientId)
{
    if (!m_simToolPose) return;
    auto pose = m_simToolPose;
    postBinary(clientId, [pose]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(poseMessageHeader("sim.tool.pose", *pose, blobs), blobs);
    });
}

void WebBridge::postSimSweptMesh(int clientId)
{
    if (!m_simSweptMesh) return;
    auto mesh = m_simSweptMesh;
    postBinary(clientId, [mesh]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(meshMessageHeader("sim.swept.set", *mesh, blobs), blobs);
    });
}

void WebBridge::postSimStockPose(int clientId)
{
    if (!m_simStockPose) return;
    auto pose = m_simStockPose;
    postBinary(clientId, [pose]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(poseMessageHeader("sim.stock.pose", *pose, blobs), blobs);
    });
}

// 导入模型
void WebBridge::onModelMeshChanged(const std::shared_ptr<const camx::sim::TriMesh>& mesh)
{
    if (!mesh || mesh->triangles.empty() || mesh->vertices.empty()) {
        onModelCleared();
        return;
    }
    m_modelMesh = mesh;
    postModelMesh(0);
}

void WebBridge::onModelCleared()
{
    if (!m_modelMesh) return;
    m_modelMesh.reset();
    postText(0, [] {
        QJsonObject o;
        o.insert(QStringLiteral("t"), QStringLiteral("model.clear"));
        return camx::web::makeTextFrame(o);
    });
}

void WebBridge::postModelMesh(int clientId)
{
    if (!m_modelMesh) return;
    auto mesh = m_modelMesh;
    postBinary(clientId, [mesh]() {
        QList<QByteArray> blobs;
        return camx::web::makeBinaryFrame(meshMessageHeader("model.set", *mesh, blobs), blobs);
    });
}

// ---------------------------------------------------------------------------
// 浏览器命令
// ---------------------------------------------------------------------------

void WebBridge::replyAck(int clientId, const QString& cmd)
{
    if (!m_listening) return;
    m_server->sendText(clientId, camx::web::makeTextFrame(
                                     QJsonObject{{QStringLiteral("t"), QStringLiteral("ack")},
                                                 {QStringLiteral("cmd"), cmd}}));
}

void WebBridge::replyError(int clientId, const QString& message)
{
    if (!m_listening) return;
    m_server->sendText(clientId, camx::web::makeTextFrame(
                                     QJsonObject{{QStringLiteral("t"), QStringLiteral("error")},
                                                 {QStringLiteral("message"), message}}));
}

void WebBridge::onClientText(int clientId, const QByteArray& jsonUtf8)
{
    QJsonParseError perr{};
    const QJsonDocument doc = QJsonDocument::fromJson(jsonUtf8, &perr);
    if (perr.error != QJsonParseError::NoError || !doc.isObject()) {
        replyError(clientId, QStringLiteral("invalid json"));
        return;
    }
    handleCommand(clientId, doc.object());
}

void WebBridge::handleCommand(int clientId, const QJsonObject& msg)
{
    const QString cmd = msg.value(QStringLiteral("cmd")).toString();
    if (cmd.isEmpty()) {
        replyError(clientId, QStringLiteral("missing cmd"));
        return;
    }

    // 机床开关
    if (cmd.startsWith(QStringLiteral("machine.set"))) {
        if (!m_machine) {
            replyError(clientId, QStringLiteral("no machine simulation"));
            return;
        }
        bool on = false;
        if (!readBool(msg.value(QStringLiteral("on")), &on)) {
            replyError(clientId, QStringLiteral("expected bool 'on'"));
            return;
        }
        if (cmd == QStringLiteral("machine.setShowEnclosure")) m_machine->setShowEnclosure(on);
        else if (cmd == QStringLiteral("machine.setShowTool")) m_machine->setShowTool(on);
        else if (cmd == QStringLiteral("machine.setShowStock")) m_machine->setShowStock(on);
        else if (cmd == QStringLiteral("machine.setShowWorkpiece")) m_machine->setShowWorkpiece(on);
        else if (cmd == QStringLiteral("machine.setDoorOpen")) m_machine->setDoorOpen(on);
        else if (cmd == QStringLiteral("machine.setMachineVisible")) m_machine->setMachineVisible(on);
        else {
            replyError(clientId, QStringLiteral("unknown command: ") + cmd);
            return;
        }
        replyAck(clientId, cmd);
        return;
    }

    // 视图共享状态
    if (cmd.startsWith(QStringLiteral("view.set"))) {
        if (!m_viewport) {
            replyError(clientId, QStringLiteral("no viewport"));
            return;
        }
        if (cmd == QStringLiteral("view.setDisplayMode")) {
            const QJsonValue v = msg.value(QStringLiteral("mode"));
            if (!v.isDouble()) {
                replyError(clientId, QStringLiteral("expected int 'mode'"));
                return;
            }
            const int mode = v.toInt(-1);
            if (mode < 0 || mode > 7) {
                replyError(clientId, QStringLiteral("mode out of range"));
                return;
            }
            m_viewport->setDisplayMode(mode);
            replyAck(clientId, cmd);
            return;
        }
        bool on = false;
        if (!readBool(msg.value(QStringLiteral("on")), &on)) {
            replyError(clientId, QStringLiteral("expected bool 'on'"));
            return;
        }
        if (cmd == QStringLiteral("view.setGridVisible")) m_viewport->setGridVisible(on);
        else if (cmd == QStringLiteral("view.setOriginVisible")) m_viewport->setOriginVisible(on);
        else {
            replyError(clientId, QStringLiteral("unknown command: ") + cmd);
            return;
        }
        replyAck(clientId, cmd);
        return;
    }

    // 光滑着色（共享）
    if (cmd == QStringLiteral("sim.setSmoothShading")) {
        if (!m_viewport) {
            replyError(clientId, QStringLiteral("no viewport"));
            return;
        }
        bool on = false;
        if (!readBool(msg.value(QStringLiteral("on")), &on)) {
            replyError(clientId, QStringLiteral("expected bool 'on'"));
            return;
        }
        m_viewport->setSimulationSmoothShading(on);
        replyAck(clientId, cmd);
        return;
    }

    if (cmd.startsWith(QStringLiteral("sim."))) {
        if (!m_simulation) {
            replyError(clientId, QStringLiteral("no simulation"));
            return;
        }
        SimulationController* sim = m_simulation;
        if (cmd == QStringLiteral("sim.toggleTimeline")) {
            sim->toggleTimelinePlayback();
        } else if (cmd == QStringLiteral("sim.playTimeline")) {
            sim->playTimeline();
        } else if (cmd == QStringLiteral("sim.pauseTimeline")) {
            sim->pauseTimeline();
        } else if (cmd == QStringLiteral("sim.seek")) {
            const QJsonValue v = msg.value(QStringLiteral("step"));
            if (!v.isDouble()) {
                replyError(clientId, QStringLiteral("expected number 'step'"));
                return;
            }
            sim->seek(v.toInt());
        } else if (cmd == QStringLiteral("sim.setSpeed")) {
            const QJsonValue v = msg.value(QStringLiteral("speed"));
            if (!v.isDouble()) {
                replyError(clientId, QStringLiteral("expected number 'speed'"));
                return;
            }
            sim->setPlaybackSpeed(v.toDouble());
        } else if (cmd == QStringLiteral("sim.setShowTool") ||
                   cmd == QStringLiteral("sim.setStockVisible") ||
                   cmd == QStringLiteral("sim.setSweptVolume")) {
            bool on = false;
            if (!readBool(msg.value(QStringLiteral("on")), &on)) {
                replyError(clientId, QStringLiteral("expected bool 'on'"));
                return;
            }
            if (cmd == QStringLiteral("sim.setShowTool")) sim->setShowTool(on);
            else if (cmd == QStringLiteral("sim.setStockVisible")) {
                sim->setStockVisible(on);
                scheduleSimState();
            } else {
                sim->setShowSweptVolume(on);
            }
        } else if (cmd == QStringLiteral("sim.setSmoothShading")) {
            if (!m_viewport) {
                replyError(clientId, QStringLiteral("no viewport"));
                return;
            }
            bool on = false;
            if (!readBool(msg.value(QStringLiteral("on")), &on)) {
                replyError(clientId, QStringLiteral("expected bool 'on'"));
                return;
            }
            m_viewport->setSimulationSmoothShading(on);
        } else {
            replyError(clientId, QStringLiteral("unknown command: ") + cmd);
            return;
        }
        replyAck(clientId, cmd);
        return;
    }
    replyError(clientId, QStringLiteral("unknown command: ") + cmd);
}
