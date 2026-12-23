#pragma once

#include <QQuickFramebufferObject>
#include <QPointF>
#include <QString>
#include <QStringList>
#include <QUrl>
#include <QVariant>
#include <QVariantAnimation>

#include <memory>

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
    void previewModeChanged();
    void rubberBandVisibleChanged();
    void rubberBandChanged();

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
    QVariantList m_models;               // 已导入模型列表（GUI 线程镜像，供「模型」树显示）
    int m_selectedModelId = 0;           // 当前选中模型 id（0 = 无）

    // 中键框选放大的橡皮筋矩形状态（GUI 线程维护，供 QML 覆盖层绘制）
    bool m_rubberBandVisible = false;
    qreal m_rubberBandX = 0.0;
    qreal m_rubberBandY = 0.0;
    qreal m_rubberBandWidth = 0.0;
    qreal m_rubberBandHeight = 0.0;
    bool m_middleDragging = false;       // 中键框选是否进行中（GUI 线程）
    QPointF m_middlePressPos;            // 中键按下位置（逻辑像素，GUI 线程）
};
