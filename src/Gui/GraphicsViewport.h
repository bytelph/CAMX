#pragma once

#include "Sim/Common/mat4.h"
#include "Sim/Collision/collision.h"
#include "Sim/Common/sim_types.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Render/chunk_page.h"
#include "Sim/Render/view_camera.h"
#include "Gui/ViewportFeed.h"

#include <QQuickFramebufferObject>
#include <QPointF>
#include <QString>
#include <QStringList>
#include <QUrl>
#include <QVariant>
#include <QVariantAnimation>

#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <vector>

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
    // 已导入模型列表（每个元素 QVariantMap：{id, name, visible, selected}）。
    // 由渲染线程导入完成后经 QueuedConnection 写回，供左侧「模型」树显示。
    Q_PROPERTY(QVariantList models READ models NOTIFY modelsChanged)
    // 当前选中模型 id（0 = 无），供「模型」树高亮选中行。
    Q_PROPERTY(int selectedModelId READ selectedModelId NOTIFY selectedModelIdChanged)
    // 毛坯（包围块/包围圆柱体）拾取结果：拾取模型后由渲染线程经 QueuedConnection 写回，
    // 供「毛坯设置」对话框生成包围体。QVariantMap：{ minX, minY, minZ, maxX, maxY, maxZ }。
    Q_PROPERTY(QVariantMap stockBounds READ stockBounds NOTIFY stockBoundsChanged)
    // 已创建毛坯列表（每个元素 QVariantMap：{id, name}），由渲染线程 commitStock 后写回，
    // 供左侧「操作 → 几何体 → 毛坯」树列出，点击节点可高亮对应毛坯。
    Q_PROPERTY(QVariantList stocks READ stocks NOTIFY stocksChanged)
    // 仿真毛坯着色模式：false = MeshVS 哑光（默认）；true = AIS_Shape 光滑着色
    //（与扫掠体同款：平滑法线 + 默认材质高光）。
    Q_PROPERTY(bool simulationSmoothShading READ simulationSmoothShading
                   WRITE setSimulationSmoothShading NOTIFY simulationSmoothShadingChanged)
    // 仿真毛坯（IPW）是否允许鼠标悬停高亮：true 时毛坯对象参与拾取，悬停整块高亮
    //（普通仿真视口）；false 时毛坯不可拾取、不高亮（机床仿真视口）。
    Q_PROPERTY(bool simulationStockHighlightable READ simulationStockHighlightable
                   WRITE setSimulationStockHighlightable NOTIFY simulationStockHighlightableChanged)
    // 普通仿真毛坯分块悬停高亮：true 时鼠标移到某块毛坯该分块整块高亮；机床仿真关闭。
    Q_PROPERTY(bool simulationStockHighlight READ simulationStockHighlight
                   WRITE setSimulationStockHighlight NOTIFY simulationStockHighlightChanged)
    // 预览模式（刀具库「3D 窗口」）：白色背景、不显示视图立方体与原点坐标轴，只显示刀具模型。
    Q_PROPERTY(bool previewMode READ previewMode WRITE setPreviewMode NOTIFY previewModeChanged)
    // 中键（滚轮按键）框选放大时显示的橡皮筋矩形（视口逻辑像素坐标，左上角为原点），
    // 供 QML 覆盖层绘制。框选松开后由渲染线程执行 WindowFit 放大到该区域。
    Q_PROPERTY(bool rubberBandVisible READ rubberBandVisible NOTIFY rubberBandVisibleChanged)
    Q_PROPERTY(qreal rubberBandX READ rubberBandX NOTIFY rubberBandChanged)
    Q_PROPERTY(qreal rubberBandY READ rubberBandY NOTIFY rubberBandChanged)
    Q_PROPERTY(qreal rubberBandWidth READ rubberBandWidth NOTIFY rubberBandChanged)
    Q_PROPERTY(qreal rubberBandHeight READ rubberBandHeight NOTIFY rubberBandChanged)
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
    QVariantList models() const { return m_models; }
    int selectedModelId() const { return m_selectedModelId; }
    QVariantMap stockBounds() const { return m_stockBounds; }
    QVariantList stocks() const { return m_stocks; }
    bool simulationSmoothShading() const { return m_simSmoothShading; }
    void setSimulationSmoothShading(bool on);
    bool simulationStockHighlightable() const { return m_simStockHighlightable; }
    void setSimulationStockHighlightable(bool on);
    bool simulationStockHighlight() const { return m_simStockHighlight; }
    void setSimulationStockHighlight(bool on);
    bool previewMode() const { return m_input->previewMode; }
    void setPreviewMode(bool on);
    bool rubberBandVisible() const { return m_rubberBandVisible; }
    qreal rubberBandX() const { return m_rubberBandX; }
    qreal rubberBandY() const { return m_rubberBandY; }
    qreal rubberBandWidth() const { return m_rubberBandWidth; }
    qreal rubberBandHeight() const { return m_rubberBandHeight; }

    // 由渲染线程经 QueuedConnection 调用：写回当前生效的显示模式/模型类型，供 QML 回显。
    void updateDisplayMode(int mode);
    void updateIsMeshModel(bool mesh);
    void updatePickMode(int mode);
    void updateGridVisible(bool on);
    void updateOriginVisible(bool on);

    // 由渲染线程经 QueuedConnection 写回：向「模型」树登记一个导入完成的模型 / 更新其可见性 / 选中态。
    void addModelEntry(int id, const QString& name);
    void updateModelVisible(int id, bool visible);
    void updateModelSelected(int id);
    // 由渲染线程经 QueuedConnection 写回：清空「模型」树（打开项目时替换全部几何）。
    void resetModelEntries();
    // 由渲染线程经 QueuedConnection 写回：拾取模型后得到的包围盒（供「毛坯设置」对话框）。
    void updateStockBounds(const QVariantMap& bounds);
    // 由渲染线程经 QueuedConnection 写回：向「毛坯」树登记一个已创建的毛坯。
    void addStockEntry(int id, const QString& name);
    // 由渲染线程经 QueuedConnection 写回：清空「毛坯」树（打开项目时替换）。
    void resetStockEntries();
    // 由渲染线程经 QueuedConnection 写回：平面拾取结果（见 facePicked 信号）。
    void updateFacePicked(const QVariantMap& face);

    // 导入模型（QML「导入模型」调用）：把文件路径交给渲染线程解析并替换当前显示几何。
    // 支持 STEP/IGES/BRep/STL/OBJ/PLY/VRML（按扩展名识别）。
    Q_INVOKABLE void importFile(const QUrl& url);

    // 导出模型（QML「导出模型」调用）：把当前显示几何交给渲染线程写入指定格式文件。
    Q_INVOKABLE void exportFile(const QUrl& url);

    // 显示程序化生成的刀具模型（刀具库「3D 窗口」调用）：按刀具类型 kind（ball/flat/drill/
    // taper/holder_param/probe_ball/…）与参数 params（D/R/LC/LT/DB…，可为空）在渲染线程生成
    // 对应的 OCCT 回转体并替换当前显示几何。球头刀按参数生成，切削部金色、刀杆银色。
    Q_INVOKABLE void displayToolShape(const QString& kind, const QVariantMap& params);

    // 显示刀具 + 刀柄装配（刀具库点击根节点调用）：刀柄自动平移到刀具正上方、同轴（Z 轴），
    // 生成刀具与刀柄回转体后一并替换当前显示几何。holderKind 为空时退化为仅显示刀具。
    Q_INVOKABLE void displayToolAssembly(const QString& toolKind, const QVariantMap& toolParams,
                                         const QString& holderKind, const QVariantMap& holderParams);

    // 切换显示模式（QML 显示模式下拉框调用）：0..7 对应 DisplayMode 枚举。
    Q_INVOKABLE void setDisplayMode(int mode);

    // 切换拾取模式（QML 拾取下拉框调用）：0..4 对应 PickMode 枚举。
    Q_INVOKABLE void setPickMode(int mode);

    // 显示/隐藏视图网格（QML「显示」工具栏「网格」开关调用）。
    Q_INVOKABLE void setGridVisible(bool on);

    // 显示/隐藏原点坐标系（QML「显示」工具栏「坐标系」开关调用）。
    Q_INVOKABLE void setOriginVisible(bool on);

    // 显示/隐藏某个已导入模型（QML「模型」树的眼睛开关调用）。
    Q_INVOKABLE void setModelVisible(int id, bool on);

    // 选中某个已导入模型（QML「模型」树点击调用）：设为导出目标并适配视图。
    Q_INVOKABLE void selectModel(int id);

    // 显示 CAM 刀路（CamController 生成后经 QML 转发）：polylines 为
    // [{ rapid: bool, points: [[x,y,z], …] }, …]，替换上一次显示的刀路。
    Q_INVOKABLE void displayToolpath(const QVariantList& polylines);

    // 清除当前显示的刀路。
    Q_INVOKABLE void clearToolpath();

    // 显示 APT/CLS 刀路（CamController 解析 reference/path.txt 后经 QML 转发）：segments 为
    // [{ kind: "line"|"arc", color: [r,g,b], ... }]，按运动类型逐边着色、圆弧保留真圆弧。
    Q_INVOKABLE void displayAptToolpath(const QVariantList& segments);

    // 清除当前显示的 APT/CLS 刀路。
    Q_INVOKABLE void clearAptToolpath();

    // 在 APT/CLS 刀路上叠加显示刀具模型（刀尖置于 (x,y,z)，刀轴沿 (i,j,k)；三轴恒为 +Z）。
    // 空 kind 仅清除上一次叠加的刀具。刀具类型/参数与 makeToolParts 一致（flat/bull/ball/drill）。
    Q_INVOKABLE void displayAptTool(const QString& kind, const QVariantMap& params,
                                    double x, double y, double z,
                                    double i = 0.0, double j = 0.0, double k = 1.0);

    // 移动已显示的 APT 刀具（仿真用）：只更新刀具位置/朝向变换，不重建几何。
    Q_INVOKABLE void moveAptTool(double x, double y, double z,
                                 double i = 0.0, double j = 0.0, double k = 1.0);

    // 显示/隐藏已叠加的 APT 刀具（仿真按源行驱动：调刀行显示、PAINT/TOOL,NOMORE 隐藏）：
    // 只切换刀具对象可见性，不重建几何。
    Q_INVOKABLE void setAptToolVisible(bool on);

    // 仿真渐进显示 APT 刀路：只显示前 fullCount 段（逐段切换可见性），并把当前段画到刀具
    // 当前位置（partial 为部分段几何，空 map = 无部分段）。分段对象在导入时已建好，本方法
    // 每帧只做可见性切换 + 重建一段，避免整条刀路每帧重建导致卡顿/阻塞视图交互。
    Q_INVOKABLE void revealAptToolpath(int fullCount, const QVariantMap& partial);

    // 清除所有已导入模型（打开项目时先清空旧工程的几何）。
    Q_INVOKABLE void clearModels();

    // —— CAM 毛坯设置（Ribbon「毛坯」→ 毛坯设置对话框）——
    // 进入一次性「拾取模型」模式：下次在 3D 视图点击模型时计算其包围盒并经 stockBounds 写回。
    Q_INVOKABLE void startStockPick();
    // 取消毛坯拾取模式（对话框取消/关闭时调用，不拾取）。
    Q_INVOKABLE void cancelStockPick();
    // 按参数显示/更新毛坯包围体（mode 0=包围块 / 1=包围圆柱体）。参数：
    //   box：{ mode:0, cx, cy, cz, sx, sy, sz }；cylinder：{ mode:1, cx, cy, cz, d, h }。
    // showDims=true 叠加尺寸标注（虚线 + 数字）用于编辑预览；确定后 false 隐藏标注。
    Q_INVOKABLE void setStockShape(const QVariantMap& params, bool showDims);
    // 清除毛坯包围体显示。
    Q_INVOKABLE void clearStock();
    // 把当前预览的毛坯包围体固化为一个「已创建毛坯」（登记到「几何体 → 毛坯」树，支持点击高亮）。
    Q_INVOKABLE void commitStock();
    // 高亮某个已创建毛坯（树节点点击调用）；id 为 0 或无效时取消高亮。
    Q_INVOKABLE void selectStock(int id);

    // —— CAM 加工坐标系（Ribbon「加工坐标」→ 三面法对话框）——
    // 进入一次性「拾取平面」模式：下次在 3D 视图点击实体模型的平面时，把该面的法向与
    // 拾取点经 facePicked 写回，并恢复原拾取模式。
    Q_INVOKABLE void startFacePick();
    // 取消平面拾取模式（对话框取消/关闭时调用）。
    Q_INVOKABLE void cancelFacePick();
    // 创建并显示加工坐标系（AIS_Trihedron）：mcs = { origin:[x,y,z], xAxis:[x,y,z], zAxis:[x,y,z] }。
    Q_INVOKABLE void addMcs(const QVariantMap& mcs);

    // —— 仿真工件显示（由 SimulationController 在 GUI 线程调用）——
    // 独立的 AIS 对象，与导入模型 / 导出 / 显示模式解耦。
    //
    // 分页显示（阶段 4）：每页一个独立 AIS 对象，OCCT 每帧按页做视锥剔除；
    // 视口按 GPU 预算对不可见页做 LRU 换出（CPU 网格保留，重新可见时重建对象）。
    // stockBounds 是原始毛坯包围盒，用于区分毛坯表面与切削面（必须来自仿真真值，
    // 不能用某一帧显示网格的包围盒）。
    // 原始毛坯参考网格（未经显示简化/分块合并的 STL）：用于判定毛坯面/切削面颜色。
    // 必须在本次仿真的首批分页网格之前设置；空网格清除参考。
    void simulationSetStockReferenceMesh(const camx::sim::TriMesh& mesh);
    void simulationSetPages(const camx::sim::Aabb& stockBounds,
                            std::vector<camx::sim::ChunkPageMesh> pages, bool fit);
    void simulationShowPages(std::vector<camx::sim::ChunkPageMesh> pages);
    void simulationRemovePages(std::vector<camx::sim::ChunkCoord> keys);

    // 兼容路径（模具镶块 NC 预览提供的是已合并的整网格）：单对象显示。
    // 首帧：显示初始毛坯并 FitAll；后续：仅替换工件网格，保持相机。
    void simulationBegin(const camx::sim::TriMesh& initialMesh);
    void simulationShowWorkpiece(const camx::sim::TriMesh& mesh);

    // 最近一帧渲染线程发布的相机快照(view-projection + 视口像素尺寸),供
    // SimulationController 在合并 chunk 网格时做 LOD 选择 / 视锥裁剪。
    // 线程安全;尚未渲染过时 valid=false。
    camx::sim::ViewCameraSnapshot cameraSnapshot() const;
    // 刀具:模板网格只在开始时设置一次,之后每段更新位姿(刀尖 + 刀轴)。
    void simulationSetFixture(std::shared_ptr<const camx::sim::TriMesh> mesh);
    void simulationCollision(const camx::sim::CollisionEvent& event, double radius);
    void simulationSetToolMesh(const camx::sim::TriMesh& mesh, int number = 0,
                               const std::vector<camx::sim::ToolSection>& parts = {});
    void simulationShowTool(const camx::sim::ToolPose& pose);
    // 显示/隐藏仿真刀具（只影响显示，不改变仿真状态）。
    void simulationSetToolVisible(bool on);
    // 半透明「透视」扫掠体(独立 AIS 对象,Topmost 层,可透过毛坯看到)。
    void simulationSetSweptVolume(const camx::sim::TriMesh& mesh);
    void simulationClearSweptVolume();
    void simulationClear();
    // 仿真毛坯/页面（分页）的工件装夹世界矩阵（机床仿真中随转台运动；普通仿真为单位阵）。
    void simulationSetStockPose(const camx::sim::Mat4& workpieceWorld);
    // 仿真毛坯/页面显示开关（机床仿真「显示毛坯」）。
    void simulationSetStockVisible(bool on);

    // —— 机床部件/刀具显示（由 MachineSimulationController 在 GUI 线程调用）——
    // 独立的 AIS 对象，与导入模型 / 仿真工件 / 显示模式解耦，仅由 machineClear 清除。
    void machineSetParts(std::vector<MachinePartMesh> parts); // 清旧建新
    void machineSetPartTransforms(const std::vector<camx::sim::Mat4>& worlds); // 与 parts 同序
    void machineSetVisibility(const std::vector<bool>& visible);              // 与 parts 同序
    void machineSetToolMesh(const camx::sim::TriMesh& mesh);   // 主轴基准系内网格
    void machineSetToolPose(const camx::sim::Mat4& spindleWorld);
    void machineSetToolVisible(bool on);
    // 毛坯（工件坐标系内网格，随工件装夹/转台世界矩阵运动）。
    void machineSetStockMesh(const camx::sim::TriMesh& mesh);
    void machineSetStockPose(const camx::sim::Mat4& workpieceWorld);
    void machineSetStockVisible(bool on);
    // 理论工件模型（工件坐标系内网格，仅显示，与毛坯共用装夹世界矩阵；空网格清除）。
    void machineSetWorkpieceMesh(const camx::sim::TriMesh& mesh);
    void machineSetWorkpiecePose(const camx::sim::Mat4& workpieceWorld);
    void machineSetWorkpieceVisible(bool on);
    void machineClear();
    Q_INVOKABLE void machineFitAll();
    // 请求重绘一帧（布局/可见性变化后强制渲染线程刷新 FBO 内容）。
    Q_INVOKABLE void requestRender();

    // 显示数据旁路（WebBridge 用）：所有仿真/机床数据方法在 GUI 线程原样转发给 feed。
    void setFeed(ViewportFeed* feed);
    // 渲染线程提取导入模型三角化后经 QueuedConnection 调用（GUI 线程）。
    void publishModelMesh(const std::shared_ptr<const camx::sim::TriMesh>& mesh);
    void publishModelCleared();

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
    void modelsChanged();
    void selectedModelIdChanged();
    void stockBoundsChanged();
    void stocksChanged();
    // 加工坐标系平面拾取结果：{ ok, normal:[x,y,z], point:[x,y,z], error? }。
    void facePicked(const QVariantMap& face);
    void simulationSmoothShadingChanged();
    void simulationStockHighlightableChanged();
    void simulationStockHighlightChanged();
    void previewModeChanged();
    void rubberBandVisibleChanged();
    void rubberBandChanged();

protected:
    void geometryChange(const QRectF& newGeometry, const QRectF& oldGeometry) override;
    void itemChange(ItemChange change, const ItemChangeData& value) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void hoverEnterEvent(QHoverEvent* event) override;
    void hoverMoveEvent(QHoverEvent* event) override;
    void hoverLeaveEvent(QHoverEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    friend class GraphicsViewportRenderer;

    // 渲染线程每帧调用(内部加锁);只能由 friend renderer 调用。
    void publishCameraSnapshot(const camx::sim::ViewCameraSnapshot& snapshot);

    mutable std::mutex m_cameraMutex;
    camx::sim::ViewCameraSnapshot m_cameraSnapshot;
    // 更新框选橡皮筋矩形（按两点归一化为左上角原点 + 非负宽高），并置为可见。
    void setRubberBand(const QPointF& a, const QPointF& b);
    // 显示/隐藏框选橡皮筋矩形。
    void setRubberBandVisible(bool visible);

    // GUI 线程累积的输入状态，renderer 在 synchronize() 中读取
    struct Input {
        Qt::MouseButtons buttons;
        QPointF pos;
        int wheelDelta = 0;
        qreal devicePixelRatio = 1.0;   // 鼠标坐标（逻辑像素）→ 设备像素的换算系数
        bool hoverActive = false;        // 鼠标是否位于视口内（用于悬停高亮 / 离开时清除）
        double cameraAnimProgress = 0.0; // 相机动画进度 0..1（已含 OutExpo 缓动），由 GUI 线程动画写入
        QStringList importPaths;         // 待导入文件的本地绝对路径列表（GUI 线程写入，渲染线程消费后清空）
        QString exportPath;              // 待导出文件的本地绝对路径（GUI 线程写入，渲染线程消费后清空）
        QString toolShapeKind;           // 待显示的刀具类型（GUI 线程写入，渲染线程消费后清空）
        QVariantMap toolParams;          // 刀具参数（D/R/LC/LT/DB…），GUI 线程写入，渲染线程消费后清空
        QString holderShapeKind;         // 待显示的刀柄类型（装配模式；空=仅刀具），渲染线程消费后清空
        QVariantMap holderParams;        // 刀柄参数（装配模式），渲染线程消费后清空
        bool previewMode = false;        // 预览模式：白背景、不显示视图立方体/原点坐标轴（一次性配置）
        int pendingDisplayMode = -1;     // 待切换的显示模式（0..7，GUI 线程写入，渲染线程消费后置 -1）
        int pendingPickMode = -1;        // 待切换的拾取模式（0..4，GUI 线程写入，渲染线程消费后置 -1）
        int pendingGridVisible = -1;     // 待切换的网格显示状态（0/1，GUI 线程写入，渲染线程消费后置 -1）
        int pendingOriginVisible = -1;   // 待切换的原点坐标系显示状态（0/1）
        QList<int> pendingModelShowIds;  // 待显示的模型 id（GUI 线程写入，渲染线程消费后清空）
        QList<int> pendingModelHideIds;  // 待隐藏的模型 id（GUI 线程写入，渲染线程消费后清空）
        int pendingSelectModelId = 0;    // 待选中的模型 id（0 = 无，GUI 线程写入，渲染线程消费后置 0）
        QVariantList toolpathLines;      // 待显示的刀路折线（GUI 线程写入，渲染线程消费后清空）
        bool pendingClearToolpath = false; // 清除刀路请求（GUI 线程写入，渲染线程消费后复位）
        QVariantList aptSegments;         // 待显示的 APT 刀路段（GUI 线程写入，渲染线程消费后清空）
        bool applyAptToolpath = false;    // 有「替换 APT 刀路」请求（只换刀路，不动刀具；空列表=仅清刀路）
        bool pendingClearAptToolpath = false; // 清除 APT 刀路 + 刀具请求（公开 clearAptToolpath / 打开项目）
        QString aptToolKind;             // 待叠加显示的 APT 刀具类型（flat/bull/ball/drill；空=仅清除）
        QVariantMap aptToolParams;       // 刀具参数（D/R/LC/LT/DB），渲染线程消费后清空
        bool hasAptTool = false;         // 有待显示刀具请求（GUI 线程写入，渲染线程消费后复位）
        double aptToolX = 0.0;           // 刀尖位置（世界坐标）
        double aptToolY = 0.0;
        double aptToolZ = 0.0;
        double aptToolI = 0.0;           // 刀轴朝向 ijk（世界坐标；三轴恒为 +Z）
        double aptToolJ = 0.0;
        double aptToolK = 1.0;
        bool moveAptTool = false;        // 有「移动 APT 刀具」请求（仿真每帧；只改变换，不重建几何）
        double moveAptToolX = 0.0;
        double moveAptToolY = 0.0;
        double moveAptToolZ = 0.0;
        double moveAptToolI = 0.0;
        double moveAptToolJ = 0.0;
        double moveAptToolK = 1.0;
        int pendingAptToolVisible = -1;  // 待切换的 APT 刀具显隐（0/1，-1 = 无请求）
        bool revealAptToolpath = false;  // 有「仿真渐进显示 APT 刀路」请求（只切可见性 + 重建当前部分段）
        int aptRevealFullCount = 0;      // 渐进显示：已完整显示的段数
        QVariantMap aptRevealPartial;    // 渐进显示：当前段的部分几何（空 map = 无）
        bool pendingClearModels = false;   // 清除全部模型请求（GUI 线程写入，渲染线程消费后复位）
        bool pendingStockPick = false;     // 待进入毛坯拾取模式（GUI 线程写入，渲染线程消费后复位）
        bool pendingStockPickCancel = false; // 待取消毛坯拾取模式
        bool pendingStockClear = false;    // 待清除毛坯包围体
        bool hasStockShape = false;        // 有待显示/更新毛坯包围体请求
        QVariantMap stockParams;           // 毛坯包围体参数（mode/cx/cy/cz/sx/sy/sz/d/h）
        bool stockShowDims = true;         // 显示/更新毛坯时是否叠加尺寸标注（编辑预览 true，确定 false）
        bool pendingCommitStock = false;   // 待把当前预览毛坯固化为「已创建毛坯」
        int pendingSelectStock = -1;       // 待高亮的已创建毛坯 id（-1 = 无请求，0 = 取消高亮，>0 = 毛坯 id）
        bool pendingFacePick = false;      // 待进入平面拾取模式（加工坐标系三面法）
        bool pendingFacePickCancel = false; // 待取消平面拾取模式
        bool hasMcs = false;               // 有待创建/显示的加工坐标系
        QVariantMap mcsParams;             // 加工坐标系参数（origin/xAxis/yAxis/zAxis）
        int pendingSimSmooth = -1;       // 待切换的仿真毛坯着色模式（0=哑光/1=光滑）
        int pendingSimStockHighlightable = -1; // 待切换的仿真毛坯高亮开关（0=不可拾取/1=可拾取）
        int pendingSimStockHighlight = -1; // 待切换的毛坯分块悬停高亮（0/1/-1）
        // 仿真工件显示（GUI 线程写入，渲染线程消费后清空）
        std::shared_ptr<camx::sim::TriMesh> pendingSimWorkpiece; // 兼容路径:整网格
        std::shared_ptr<camx::sim::TriMesh> pendingSimStockReference; // 原始毛坯 STL 参考
        // 分页显示:整体替换 / 增量更新 / 移除。
        std::shared_ptr<const std::vector<camx::sim::ChunkPageMesh>> pendingSimPageSet;
        camx::sim::Aabb pendingSimStockBounds;
        bool pendingSimPageFit = false;
        std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::TriMesh>>
            pendingSimPageUpserts;
        std::set<camx::sim::ChunkCoord> pendingSimPageRemovals;
        std::shared_ptr<camx::sim::TriMesh> pendingSimToolMesh;  // 刀具模板网格(一次)
        std::shared_ptr<camx::sim::ToolPose> pendingSimToolPose; // 刀具位姿(每段)
        int pendingSimToolVisible = -1;   // 待切换的仿真刀具显示状态（0/1，-1=无请求）
        std::shared_ptr<camx::sim::TriMesh> pendingSimSweptVolume; // 扫掠体网格(一次)
        bool pendingSimSweptClear = false;                        // 待清除扫掠体
        bool pendingSimFit = false;                              // 首个仿真帧是否 FitAll
        std::shared_ptr<const camx::sim::TriMesh> fixture;
        std::vector<std::shared_ptr<const camx::sim::CollisionEvent>> contacts;
        bool resetContacts = false;
        int simToolNumber = 0;
        std::vector<camx::sim::ToolSection> simSections;
        double collisionRadius = 0;
        bool pendingSimClear = false;                            // 待清除仿真显示对象
        std::shared_ptr<camx::sim::Mat4> pendingSimStockPose;    // 分页毛坯世界矩阵
        int pendingSimStockVisible = -1;                         // 分页毛坯显示(0/1/-1)
        // 机床部件/刀具显示（GUI 线程写入，渲染线程消费后清空）
        std::shared_ptr<std::vector<MachinePartMesh>> pendingMachineParts;
        std::shared_ptr<std::vector<camx::sim::Mat4>> pendingMachineTransforms;
        std::shared_ptr<std::vector<bool>> pendingMachineVisibility;
        std::shared_ptr<camx::sim::TriMesh> pendingMachineToolMesh;
        std::shared_ptr<camx::sim::Mat4> pendingMachineToolPose;
        int pendingMachineToolVisible = -1;
        std::shared_ptr<camx::sim::TriMesh> pendingMachineStockMesh;
        std::shared_ptr<camx::sim::Mat4> pendingMachineStockPose;
        int pendingMachineStockVisible = -1;
        std::shared_ptr<camx::sim::TriMesh> pendingMachineWorkpieceMesh;
        std::shared_ptr<camx::sim::Mat4> pendingMachineWorkpiecePose;
        int pendingMachineWorkpieceVisible = -1;
        bool pendingMachineClear = false;
        bool pendingMachineFit = false;
    };

    std::unique_ptr<Input> m_input;
    ViewportFeed* m_feed = nullptr;      // 旁路消费者（不拥有）；GUI 线程访问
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
    QVariantList m_models;               // 已导入模型列表（GUI 线程镜像，供「模型」树显示）
    int m_selectedModelId = 0;           // 当前选中模型 id（0 = 无）
    QVariantMap m_stockBounds;           // 最近一次拾取模型的包围盒（GUI 线程镜像，供毛坯设置对话框）
    QVariantList m_stocks;               // 已创建毛坯列表（GUI 线程镜像，供「毛坯」树）
    bool m_simSmoothShading = false;     // 仿真毛坯是否用光滑着色（默认 MeshVS 哑光）
    bool m_simStockHighlightable = false; // 仿真毛坯是否可悬停高亮（普通仿真视口 true，机床视口 false）
    bool m_simStockHighlight = false;    // 仿真正常视图毛坯分块悬停高亮（默认关闭）

    // 中键框选放大的橡皮筋矩形状态（GUI 线程维护，供 QML 覆盖层绘制）
    bool m_rubberBandVisible = false;
    qreal m_rubberBandX = 0.0;
    qreal m_rubberBandY = 0.0;
    qreal m_rubberBandWidth = 0.0;
    qreal m_rubberBandHeight = 0.0;
    bool m_middleDragging = false;       // 中键框选是否进行中（GUI 线程）
    QPointF m_middlePressPos;            // 中键按下位置（逻辑像素，GUI 线程）
};
