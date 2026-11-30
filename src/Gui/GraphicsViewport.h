#pragma once

#include <QQuickFramebufferObject>
#include <QPointF>
#include <QString>
#include <QUrl>
#include <QVariantAnimation>

#include <memory>

#include "Sim/sim_types.h"      // 仿真三角网格(header-only,无 Qt/OCCT),供「仿真演示 → 视口显示」
#include "Sim/instruction.h"    // Posture(header-only,无 Qt/OCCT),供切削动画刀具位姿
#include "Sim/tool_profile.h"   // Tool(header-only,无 Qt/OCCT),供切削动画刀具形状

class QMouseEvent;
class QWheelEvent;
class QHoverEvent;
class GraphicsViewportRenderer;

// 中央 3D 视口：以 QQuickFramebufferObject 承载 OpenCASCADE AIS 渲染
// OCCT 的驱动 / 场景 / 视图等对象全部封装在 GraphicsViewportRenderer（.cpp）中，
// 本头文件保持 Qt 友好、不引入 OCCT 头。
class GraphicsViewport : public QQuickFramebufferObject {
    Q_OBJECT
    // 鼠标当前指向的 3D 世界坐标（悬停在模型上时更新，空白处清空），供状态栏显示。
    // 由渲染线程拾取后经 QueuedConnection 写回 GUI 线程（见 setCursorCoordinates）。
    Q_PROPERTY(QString cursorCoordinates READ cursorCoordinates WRITE setCursorCoordinates NOTIFY cursorCoordinatesChanged)
    // 导入结果消息（渲染线程解析文件后经 QueuedConnection 写回，供状态栏显示）
    Q_PROPERTY(QString importStatus READ importStatus WRITE setImportStatus NOTIFY importStatusChanged)
    // 导出结果消息（渲染线程写文件后经 QueuedConnection 写回，供状态栏显示）
    Q_PROPERTY(QString exportStatus READ exportStatus WRITE setExportStatus NOTIFY exportStatusChanged)
    // 导入进度（-1 = 空闲/隐藏；0..1 = 进行中），由渲染线程读取期间经 QueuedConnection 写回，
    // 供状态栏右侧进度条显示。
    Q_PROPERTY(qreal importProgress READ importProgress WRITE setImportProgress NOTIFY importProgressChanged)
    // 当前模型显示模式（0..7，对应 Mayo::DisplayMode 枚举），由渲染线程在导入/切换后写回，
    // 供 QML 显示模式下拉框回显。
    Q_PROPERTY(int displayMode READ displayMode NOTIFY displayModeChanged)
    // 当前模型是否为网格型（STL/OBJ/PLY 读入后为 MeshVS_Mesh，否则为 AIS_Shape）。
    Q_PROPERTY(bool isMeshModel READ isMeshModel NOTIFY isMeshModelChanged)
    // 当前拾取模式（0..4，对应 PickMode 枚举）：无 / 体 / 面 / 边 / 点。
    Q_PROPERTY(int pickMode READ pickMode NOTIFY pickModeChanged)
    // 视图网格是否显示（「显示」工具栏「网格」开关），由渲染线程应用后写回。
    Q_PROPERTY(bool gridVisible READ gridVisible NOTIFY gridVisibleChanged)
    // 原点坐标系（AIS_Trihedron）是否显示（「显示」工具栏「坐标系」开关）。
    Q_PROPERTY(bool originVisible READ originVisible NOTIFY originVisibleChanged)
public:
    // 显示模式枚举（与 Mayo::DisplayMode 数值一一对应）
    enum DisplayMode {
        ShapeWireframe = 0,
        ShapeHiddenLineRemoval,
        ShapeShaded,
        ShapeShadedWithEdges,
        MeshWireframe,
        MeshShaded,
        MeshSolid,
        MeshShrink
    };
    Q_ENUM(DisplayMode)

    // 拾取模式（视图工具栏「拾取」下拉框）：无 / 体 / 面 / 边 / 点。
    enum PickMode {
        PickNone = 0,   // 无（左键旋转，不拾取）
        PickBody,       // 体
        PickFace,       // 面
        PickEdge,       // 边
        PickPoint       // 点
    };
    Q_ENUM(PickMode)

    explicit GraphicsViewport(QQuickItem* parent = nullptr);
    ~GraphicsViewport() override;

    Renderer* createRenderer() const override;

    // 由渲染线程经 QMetaObject::invokeMethod(QueuedConnection) 调用：在 GUI 线程上启动/重启
    // 相机动画的 QVariantAnimation。帧节奏由 GUI 线程的动画定时器驱动（每个 valueChanged 触发
    // update()），渲染线程只负责按进度插值相机 —— 避免在渲染线程里直接调用 update() 造成卡死。
    void startCameraAnimation();

    QString cursorCoordinates() const { return m_cursorCoordinates; }
    void setCursorCoordinates(const QString& coords);

    QString importStatus() const { return m_importStatus; }
    void setImportStatus(const QString& status);

    QString exportStatus() const { return m_exportStatus; }
    void setExportStatus(const QString& status);

    qreal importProgress() const { return m_importProgress; }
    void setImportProgress(qreal progress);

    int displayMode() const { return m_displayMode; }
    bool isMeshModel() const { return m_isMeshModel; }
    int pickMode() const { return m_pickMode; }
    bool gridVisible() const { return m_gridVisible; }
    bool originVisible() const { return m_originVisible; }

    // 由渲染线程经 QueuedConnection 调用：写回当前生效的显示模式/模型类型，供 QML 回显。
    void updateDisplayMode(int mode);
    void updateIsMeshModel(bool mesh);
    void updatePickMode(int mode);
    void updateGridVisible(bool on);
    void updateOriginVisible(bool on);

    // 导入模型（QML「导入模型」调用）：把文件路径交给渲染线程解析并替换当前显示几何。
    // 支持 STEP/IGES/BRep/STL/OBJ/PLY/VRML（按扩展名识别）。
    Q_INVOKABLE void importFile(const QUrl& url);

    // 导出模型（QML「导出模型」调用）：把当前显示几何交给渲染线程写入指定格式文件。
    Q_INVOKABLE void exportFile(const QUrl& url);

    // 切换显示模式（QML 显示模式下拉框调用）：0..7 对应 DisplayMode 枚举。
    Q_INVOKABLE void setDisplayMode(int mode);

    // 切换拾取模式（QML 拾取下拉框调用）：0..4 对应 PickMode 枚举。
    Q_INVOKABLE void setPickMode(int mode);

    // 显示/隐藏视图网格（QML「显示」工具栏「网格」开关调用）。
    Q_INVOKABLE void setGridVisible(bool on);

    // 显示/隐藏原点坐标系（QML「显示」工具栏「坐标系」开关调用）。
    Q_INVOKABLE void setOriginVisible(bool on);

    // 运行一次几何仿真演示（毛坯 + 一段刀路 → 切除 → 重建网格 → 视口显示），
    // 验证「毛坯 → 切除 → 网格 → 渲染」端到端闭环。P5 演示入口，后续由 App/Command 驱动真实刀路。
    Q_INVOKABLE void runSimulationDemo();

    // —— D4 切削动画：由 SimulationController 调用（GUI 线程写入输入，渲染线程消费）——
    // 建立仿真显示：构建刀具 AIS 形状 + 显示初始工件 + FitAll。
    void simulationBegin(const camx::sim::Tool& tool, const camx::sim::TriMesh& initialMesh);
    // 替换工件显示网格（保留相机，不 FitAll，供逐段切除后刷新）。
    // lodCluster>0 时渲染线程先按该尺寸做顶点聚类抽稀（优化 #4：播放/拖动低模），否则显示全模。
    void simulationShowWorkpiece(const camx::sim::TriMesh& mesh, double lodCluster = 0.0);
    // 移动刀具到指定位姿（刀尖 + 刀轴方向）。
    void simulationMoveTool(const camx::sim::Posture& pose);
    // 清除仿真显示（刀具 + 工件）。
    void simulationClear();

signals:
    void cursorCoordinatesChanged();
    void importStatusChanged();
    void exportStatusChanged();
    void importProgressChanged();
    void displayModeChanged();
    void isMeshModelChanged();
    void pickModeChanged();
    void gridVisibleChanged();
    void originVisibleChanged();

protected:
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void hoverEnterEvent(QHoverEvent* event) override;
    void hoverMoveEvent(QHoverEvent* event) override;
    void hoverLeaveEvent(QHoverEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    friend class GraphicsViewportRenderer;

    // GUI 线程累积的输入状态，renderer 在 synchronize() 中读取
    struct Input {
        Qt::MouseButtons buttons;
        QPointF pos;
        int wheelDelta = 0;
        qreal devicePixelRatio = 1.0;   // 鼠标坐标（逻辑像素）→ 设备像素的换算系数
        bool hoverActive = false;        // 鼠标是否位于视口内（用于悬停高亮 / 离开时清除）
        double cameraAnimProgress = 0.0; // 相机动画进度 0..1（已含 OutExpo 缓动），由 GUI 线程动画写入
        QString importPath;              // 待导入文件的本地绝对路径（GUI 线程写入，渲染线程消费后清空）
        QString exportPath;              // 待导出文件的本地绝对路径（GUI 线程写入，渲染线程消费后清空）
        int pendingDisplayMode = -1;     // 待切换的显示模式（0..7，GUI 线程写入，渲染线程消费后置 -1）
        int pendingPickMode = -1;        // 待切换的拾取模式（0..4，GUI 线程写入，渲染线程消费后置 -1）
        int pendingGridVisible = -1;     // 待切换的网格显示状态（0/1，GUI 线程写入，渲染线程消费后置 -1）
        int pendingOriginVisible = -1;   // 待切换的原点坐标系显示状态（0/1）
        std::shared_ptr<camx::sim::TriMesh> pendingMesh;  // 待显示的仿真重建网格（渲染线程消费后清空）
        // D4 切削动画输入（GUI 线程写入，渲染线程消费后清空）
        std::shared_ptr<camx::sim::Tool> pendingSimTool;           // 待构建的刀具形状（仿真开始时一次）
        std::shared_ptr<camx::sim::TriMesh> pendingSimWorkpiece;   // 待显示的工件重建网格
        double pendingSimLodCluster = 0.0;                         // >0:渲染线程对工件网格抽稀的聚类尺寸
        std::shared_ptr<camx::sim::Posture> pendingSimToolPose;    // 待应用的刀具位姿
        bool pendingSimFit = false;                                 // 首次显示工件时 FitAll
        bool pendingSimClear = false;                               // 待清除仿真显示（刀具 + 工件）
    };

    std::unique_ptr<Input> m_input;
    QVariantAnimation m_cameraAnim;      // 相机过渡动画（GUI 线程驱动，缓动 OutExpo，时长 1s）
    QString m_cursorCoordinates;         // 鼠标指向的 3D 坐标文本（"X: .. Y: .. Z: .."），空串表示无命中
    QString m_importStatus;              // 最近一次模型导入的结果消息（"已导入：xxx" / "导入失败：…"）
    QString m_exportStatus;              // 最近一次模型导出的结果消息（"已导出：xxx" / "导出失败：…"）
    qreal m_importProgress = -1.0;       // 模型导入进度：-1 = 空闲/隐藏，0..1 = 进行中
    int m_displayMode = 0;               // 当前显示模式（0..7，对应 DisplayMode 枚举，默认线框）
    bool m_isMeshModel = false;          // 当前模型是否为网格型（MeshVS_Mesh）
    int m_pickMode = PickFace;           // 当前拾取模式（0..4，对应 PickMode 枚举，默认面）
    bool m_gridVisible = false;          // 视图网格是否显示（默认隐藏）
    bool m_originVisible = true;         // 原点坐标系是否显示（默认显示）
};
