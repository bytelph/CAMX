#pragma once

// WebBridge：QML 可见对象。把 GraphicsViewport 的显示数据（经 ViewportFeed 旁路）与
// 仿真/机床控制器状态缓存并编码成协议帧，经 WebServer 广播给浏览器；接收浏览器 JSON
// 命令并调用现有公开方法（单一真相在 C++）。

#include "Gui/GraphicsViewport.h"
#include "Gui/MachineSimulationController.h"
#include "Gui/SimulationController.h"
#include "Gui/ViewportFeed.h"
#include "Sim/Stock/stock_surface_index.h"

#include <QJsonObject>
#include <QList>
#include <QObject>
#include <QPointer>
#include <QString>

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <vector>

class GraphicsViewport;
class MachineSimulationController;
class SimulationController;
class WebEncoder;
class WebServer;

class WebBridge : public QObject, public ViewportFeed {
    Q_OBJECT
    Q_PROPERTY(GraphicsViewport* viewport READ viewport WRITE setViewport NOTIFY viewportChanged)
    Q_PROPERTY(SimulationController* simulation READ simulation WRITE setSimulation
                   NOTIFY simulationChanged)
    Q_PROPERTY(MachineSimulationController* machineSimulation READ machineSimulation
                   WRITE setMachineSimulation NOTIFY machineSimulationChanged)
    Q_PROPERTY(bool listening READ listening NOTIFY listeningChanged)
    Q_PROPERTY(QString url READ url NOTIFY urlChanged)
    Q_PROPERTY(int port READ port NOTIFY urlChanged)
    Q_PROPERTY(int clientCount READ clientCount NOTIFY clientCountChanged)
    Q_PROPERTY(QString lastError READ lastError NOTIFY lastErrorChanged)

public:
    explicit WebBridge(QObject* parent = nullptr);
    ~WebBridge() override;

    GraphicsViewport* viewport() const { return m_viewport; }
    void setViewport(GraphicsViewport* viewport);
    SimulationController* simulation() const { return m_simulation; }
    void setSimulation(SimulationController* simulation);
    MachineSimulationController* machineSimulation() const { return m_machine; }
    void setMachineSimulation(MachineSimulationController* machine);

    bool listening() const { return m_listening; }
    QString url() const;
    int port() const;
    int clientCount() const;
    QString lastError() const { return m_lastError; }

    Q_INVOKABLE void start();
    Q_INVOKABLE void stop();
    Q_INVOKABLE void toggle();
    Q_INVOKABLE void openInBrowser();

    // —— ViewportFeed（普通仿真 / 机床 / 模型）——
    void onSimulationBegin(const camx::sim::TriMesh& mesh) override;
    void onSimulationShowWorkpiece(const camx::sim::TriMesh& mesh) override;
    void onSimulationSetStockReferenceMesh(const camx::sim::TriMesh& mesh) override;
    void onSimulationSetPages(const camx::sim::Aabb& stockBounds,
                              const std::vector<camx::sim::ChunkPageMesh>& pages,
                              bool fit) override;
    void onSimulationShowPages(const std::vector<camx::sim::ChunkPageMesh>& pages) override;
    void onSimulationRemovePages(const std::vector<camx::sim::ChunkCoord>& keys) override;
    void onSimulationSetToolMesh(const camx::sim::TriMesh& mesh) override;
    void onSimulationShowTool(const camx::sim::ToolPose& pose) override;
    void onSimulationSetToolVisible(bool on) override;
    void onSimulationSetSweptVolume(const camx::sim::TriMesh& mesh) override;
    void onSimulationClearSweptVolume() override;
    void onSimulationClear() override;
    void onSimulationSetStockPose(const camx::sim::Mat4& pose) override;
    void onSimulationSetStockVisible(bool on) override;

    void onMachineSetParts(const std::vector<MachinePartMesh>& parts) override;
    void onMachineSetPartTransforms(const std::vector<camx::sim::Mat4>& worlds) override;
    void onMachineSetVisibility(const std::vector<bool>& visible) override;
    void onMachineSetToolMesh(const camx::sim::TriMesh& mesh) override;
    void onMachineSetToolPose(const camx::sim::Mat4& pose) override;
    void onMachineSetToolVisible(bool on) override;
    void onMachineSetStockMesh(const camx::sim::TriMesh& mesh) override;
    void onMachineSetStockPose(const camx::sim::Mat4& pose) override;
    void onMachineSetStockVisible(bool on) override;
    void onMachineSetWorkpieceMesh(const camx::sim::TriMesh& mesh) override;
    void onMachineSetWorkpiecePose(const camx::sim::Mat4& pose) override;
    void onMachineSetWorkpieceVisible(bool on) override;
    void onMachineClear() override;

    void onModelMeshChanged(const std::shared_ptr<const camx::sim::TriMesh>& mesh) override;
    void onModelCleared() override;

signals:
    void viewportChanged();
    void simulationChanged();
    void machineSimulationChanged();
    void listeningChanged();
    void urlChanged();
    void clientCountChanged();
    void lastErrorChanged();

private:
    void onClientConnected(int clientId);
    void onClientText(int clientId, const QByteArray& jsonUtf8);
    void handleCommand(int clientId, const QJsonObject& msg);
    void replyAck(int clientId, const QString& cmd);
    void replyError(int clientId, const QString& message);

    void postBinary(int clientId, std::function<QByteArray()> job);
    void postText(int clientId, std::function<QByteArray()> job);

    void scheduleViewConfig();
    void broadcastViewConfig();
    QJsonObject buildViewConfig() const;
    void scheduleMachineState();
    void broadcastMachineState();
    QJsonObject buildMachineState() const;

    void scheduleSimState();
    void broadcastSimState();
    QJsonObject buildSimState() const;

    struct SimPage {
        std::shared_ptr<const camx::sim::TriMesh> mesh;
        std::vector<std::array<std::uint32_t, 3>> stockTris;
        std::vector<std::array<std::uint32_t, 3>> cutTris;
    };
    void applySimPageSet(const camx::sim::Aabb& stockBounds,
                         std::vector<camx::sim::ChunkPageMesh> pages, bool fit);
    void ensureSimStockIndexFromPages();
    void splitPage(SimPage& page) const;
    void recomputeAllSimSplits();
    void postSimStockRef(int clientId);
    void postSimPagesSet(int clientId);
    void postSimPagesUpsert(int clientId, const std::vector<camx::sim::ChunkCoord>& keys);
    void postSimToolMesh(int clientId);
    void postSimToolPose(int clientId);
    void postSimSweptMesh(int clientId);
    void postSimStockPose(int clientId);
    void postModelMesh(int clientId);

    void sendSnapshot(int clientId);
    void postMachineParts(int clientId);
    void postMachineTransforms(int clientId);
    void postMachineVisibility(int clientId);
    void postMachineToolMesh(int clientId);
    void postMachineToolPose(int clientId);
    void postMachineStockMesh(int clientId);
    void postMachineStockPose(int clientId);
    void postMachineWorkpieceMesh(int clientId);
    void postMachineWorkpiecePose(int clientId);

    QPointer<GraphicsViewport> m_viewport;
    QPointer<SimulationController> m_simulation;
    QPointer<MachineSimulationController> m_machine;
    WebServer* m_server = nullptr;
    WebEncoder* m_encoder = nullptr;
    bool m_listening = false;
    QString m_lastError;

    std::vector<QMetaObject::Connection> m_viewConnections;
    std::vector<QMetaObject::Connection> m_simConnections;
    std::vector<QMetaObject::Connection> m_machineConnections;
    bool m_viewConfigScheduled = false;
    bool m_machineStateScheduled = false;
    bool m_simStateScheduled = false;

    // —— 机床显示缓存 ——
    std::shared_ptr<const std::vector<MachinePartMesh>> m_machineParts;
    std::shared_ptr<const std::vector<camx::sim::Mat4>> m_machineTransforms;
    std::shared_ptr<const std::vector<bool>> m_machineVisibility;

    // —— 导入模型缓存 ——
    std::shared_ptr<const camx::sim::TriMesh> m_modelMesh;

    // —— 普通仿真显示缓存 ——
    std::map<camx::sim::ChunkCoord, SimPage> m_simPages;
    std::shared_ptr<const camx::sim::TriMesh> m_simStockRefMesh;
    std::shared_ptr<const camx::sim::StockSurfaceIndex> m_simStockIndex;
    camx::sim::Aabb m_simStockBounds{};
    double m_simEps = 1e-6;
    bool m_simStockBoundsValid = false;
    std::shared_ptr<const camx::sim::TriMesh> m_simToolMesh;
    std::shared_ptr<const camx::sim::Mat4> m_simToolPose;
    int m_simToolVisible = -1;
    std::shared_ptr<const camx::sim::TriMesh> m_simSweptMesh;
    std::shared_ptr<const camx::sim::Mat4> m_simStockPose;
    int m_simStockVisible = -1;

    std::shared_ptr<const camx::sim::TriMesh> m_machineToolMesh;
    std::shared_ptr<const camx::sim::Mat4> m_machineToolPose;
    int m_machineToolVisible = -1;
    std::shared_ptr<const camx::sim::TriMesh> m_machineStockMesh;
    std::shared_ptr<const camx::sim::Mat4> m_machineStockPose;
    int m_machineStockVisible = -1;
    std::shared_ptr<const camx::sim::TriMesh> m_machineWorkpieceMesh;
    std::shared_ptr<const camx::sim::Mat4> m_machineWorkpiecePose;
    int m_machineWorkpieceVisible = -1;
};
