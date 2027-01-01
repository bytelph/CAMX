import QtQuick
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 中央 3D 视口：OCCT 可用时加载原生 AIS 视口，否则退回 Canvas 占位
Rectangle {
    id: viewport
    color: Theme.panelBg

    // 鼠标指向的 3D 坐标（底层 GraphicsViewport 悬停拾取后经 QueuedConnection 写回），
    // 经 Loader 透传给状态栏。空串表示鼠标未命中模型。
    property string cursorCoordinates: ""

    // 最近一次模型导入的结果消息（"已导入：xxx" / "导入失败：…"），透传给状态栏。
    property string importStatus: ""

    // 最近一次模型导出的结果消息（"已导出：xxx" / "导出失败：…"），透传给状态栏。
    property string exportStatus: ""

    // 模型导入进度（-1 = 隐藏，0..1 = 进行中），透传给状态栏进度条。
    property real importProgress: -1

    // 底层 OCCT 视口实例（GraphicsViewport），供 SimulationController 绑定；
    // Loader 未加载 / 占位 Canvas 时为 null。
    property var gfxViewport: loader.item

    // 当前显示模式（0..7，对应 Mayo::DisplayMode），由底层 GraphicsViewport 写回，供显示模式下拉框回显。
    property int displayMode: 0

    // 当前模型是否为网格型（STL/OBJ/PLY 为 true，STEP/IGES/BRep 为 false）。
    property bool isMeshModel: false

    // 当前拾取模式（0..4，对应 PickMode 枚举），由底层 GraphicsViewport 写回，供拾取下拉框回显。
    // 默认面选择（2）。
    property int pickMode: 2

    // 视图网格是否显示（「显示」工具栏「网格」开关）。
    property bool gridVisible: false

    // 原点坐标系是否显示（「显示」工具栏「坐标系」开关）。
    property bool originVisible: true

    // 已导入模型列表（[{id, name, visible, selected}, …]），由底层 GraphicsViewport 写回，
    // 供左侧「模型」树显示。
    property var models: []

    // 已创建毛坯列表（[{id, name}, …]），由底层 GraphicsViewport 写回，供左侧「操作 → 几何体 → 毛坯」树显示。
    property var stocks: []

    // 当前选中模型 id（0 = 无），供「模型」树高亮选中行。
    property int selectedModelId: 0

    // CAM 控制器（CamController，随原生 OCCT 视口创建；占位视口下为 null）。
    readonly property var cam: (loader.item && loader.item.cam) ? loader.item.cam : null
    // 仿真毛坯分块悬停高亮（普通仿真开启；机床仿真视口关闭）。
    property bool simulationStockHighlight: false

    function applySimulationStockHighlight() {
        if (loader.item)
            loader.item.simulationStockHighlight = simulationStockHighlight
    }
    onSimulationStockHighlightChanged: applySimulationStockHighlight()
    onGfxViewportChanged: applySimulationStockHighlight()

    // 把「导入模型」请求转发给底层 OCCT 视口（占位 Canvas 无此方法时忽略）
    function importFile(url) {
        if (loader.item && loader.item.importFile)
            loader.item.importFile(url)
    }

    // 把「导出模型」请求转发给底层 OCCT 视口
    function exportFile(url) {
        if (loader.item && loader.item.exportFile)
            loader.item.exportFile(url)
    }

    // 把「切换显示模式」请求转发给底层 OCCT 视口
    function setDisplayMode(mode) {
        if (loader.item && loader.item.setDisplayMode)
            loader.item.setDisplayMode(mode)
    }

    // 把「切换拾取模式」请求转发给底层 OCCT 视口
    function setPickMode(mode) {
        if (loader.item && loader.item.setPickMode)
            loader.item.setPickMode(mode)
    }

    // 把「显示/隐藏视图网格」请求转发给底层 OCCT 视口
    function setGridVisible(on) {
        if (loader.item && loader.item.setGridVisible)
            loader.item.setGridVisible(on)
    }

    // 把「显示/隐藏原点坐标系」请求转发给底层 OCCT 视口
    function setOriginVisible(on) {
        if (loader.item && loader.item.setOriginVisible)
            loader.item.setOriginVisible(on)
    }

    // 把「显示/隐藏某个模型」请求转发给底层 OCCT 视口
    function setModelVisible(id, on) {
        if (loader.item && loader.item.setModelVisible)
            loader.item.setModelVisible(id, on)
    }

    // 把「选中某个模型」请求转发给底层 OCCT 视口
    function selectModel(id) {
        if (loader.item && loader.item.selectModel)
            loader.item.selectModel(id)
    }

    // 把「高亮某个已创建毛坯」请求转发给底层 OCCT 视口
    function selectStock(id) {
        if (loader.item && loader.item.selectStock)
            loader.item.selectStock(id)
    }

    // 把 CAM 刀路（折线列表）转发给底层 OCCT 视口显示；空列表即清除
    function displayToolpath(polylines) {
        if (loader.item && loader.item.displayToolpath)
            loader.item.displayToolpath(polylines)
    }

    // 清除底层视口当前显示的刀路
    function clearToolpath() {
        if (loader.item && loader.item.clearToolpath)
            loader.item.clearToolpath()
    }

    // 把 APT/CLS 刀路段（逐段 {kind,color,start/end/mid}）转发给底层视口显示；空列表即清除
    function displayAptToolpath(segments) {
        if (loader.item && loader.item.displayAptToolpath)
            loader.item.displayAptToolpath(segments)
    }

    // 清除底层视口当前显示的 APT/CLS 刀路
    function clearAptToolpath() {
        if (loader.item && loader.item.clearAptToolpath)
            loader.item.clearAptToolpath()
    }

    // 把 APT/CLS 刀路上叠加的刀具模型转发给底层 OCCT 视口（空 kind 仅清除刀具）
    function displayAptTool(kind, params, x, y, z, i, j, k) {
        if (loader.item && loader.item.displayAptTool)
            loader.item.displayAptTool(kind, params, x, y, z, i, j, k)
    }

    // 把「移动 APT 刀具」转发给底层 OCCT 视口（仿真每帧）
    function moveAptTool(x, y, z, i, j, k) {
        if (loader.item && loader.item.moveAptTool)
            loader.item.moveAptTool(x, y, z, i, j, k)
    }

    // 把「显示/隐藏 APT 刀具」转发给底层 OCCT 视口（仿真按源行驱动：调刀显示 / 退刀隐藏）
    function setAptToolVisible(on) {
        if (loader.item && loader.item.setAptToolVisible)
            loader.item.setAptToolVisible(on)
    }

    // 把「仿真渐进显示 APT 刀路」转发给底层 OCCT 视口（只显示前 fullCount 段 + 当前部分段）
    function revealAptToolpath(fullCount, partial) {
        if (loader.item && loader.item.revealAptToolpath)
            loader.item.revealAptToolpath(fullCount, partial)
    }

    // 清空底层视口的全部已导入模型（打开项目时替换几何）
    function clearModels() {
        if (loader.item && loader.item.clearModels)
            loader.item.clearModels()
    }

    // 请求底层 OCCT 视口重绘一帧（布局/显隐变化后使用）。
    function requestRender() {
        if (loader.item && loader.item.requestRender)
            loader.item.requestRender()
    }

    onWidthChanged: requestRender()
    onHeightChanged: requestRender()
    onVisibleChanged: if (visible) requestRender()

    Loader {
        id: loader
        anchors.fill: parent
        // occAvailable 由 main.cpp 注入；避免无 OCCT 构建下解析 CAMX.Graphics 模块失败
        sourceComponent: occAvailable ? occViewport : placeholder
        onLoaded: viewport.applySimulationStockHighlight()
    }

    Connections {
        target: loader.item
        ignoreUnknownSignals: true
        function onCursorCoordinatesChanged() {
            viewport.cursorCoordinates = loader.item ? loader.item.cursorCoordinates : ""
        }
        function onImportStatusChanged() {
            viewport.importStatus = loader.item ? loader.item.importStatus : ""
        }
        function onExportStatusChanged() {
            viewport.exportStatus = loader.item ? loader.item.exportStatus : ""
        }
        function onImportProgressChanged() {
            viewport.importProgress = loader.item ? loader.item.importProgress : -1
        }
        function onDisplayModeChanged() {
            viewport.displayMode = loader.item ? loader.item.displayMode : 0
        }
        function onIsMeshModelChanged() {
            viewport.isMeshModel = loader.item ? loader.item.isMeshModel : false
        }
        function onPickModeChanged() {
            viewport.pickMode = loader.item ? loader.item.pickMode : 0
        }
        function onGridVisibleChanged() {
            viewport.gridVisible = loader.item ? loader.item.gridVisible : false
        }
        function onOriginVisibleChanged() {
            viewport.originVisible = loader.item ? loader.item.originVisible : true
        }
        function onModelsChanged() {
            viewport.models = loader.item ? loader.item.models : []
        }
        function onStocksChanged() {
            viewport.stocks = loader.item ? loader.item.stocks : []
        }
        function onSelectedModelIdChanged() {
            viewport.selectedModelId = loader.item ? loader.item.selectedModelId : 0
        }
    }

    Component {
        id: occViewport
        OccViewport { anchors.fill: parent }
    }

    Component {
        id: placeholder
        Canvas {
            id: canvas
            anchors.fill: parent
            onWidthChanged: requestPaint()
            onHeightChanged: requestPaint()

            onPaint: {
                var ctx = getContext("2d")
                var w = canvas.width
                var h = canvas.height

                // 淡灰背景（与功能区一致）
                ctx.fillStyle = "#f3f3f3"
                ctx.fillRect(0, 0, w, h)

                // 网格
                ctx.strokeStyle = "#e0e0e0"
                ctx.lineWidth = 1
                ctx.beginPath()
                var step = 40
                for (var x = 0; x < w; x += step) { ctx.moveTo(x + 0.5, 0); ctx.lineTo(x + 0.5, h) }
                for (var y = 0; y < h; y += step) { ctx.moveTo(0, y + 0.5); ctx.lineTo(w, y + 0.5) }
                ctx.stroke()

                // 中心坐标轴（X 红 / Y 绿）
                var cx = w / 2
                var cy = h / 2
                ctx.lineWidth = 2
                ctx.strokeStyle = "#d04a4a"
                ctx.beginPath(); ctx.moveTo(cx - 40, cy); ctx.lineTo(cx + 40, cy); ctx.stroke()
                ctx.strokeStyle = "#4ab04a"
                ctx.beginPath(); ctx.moveTo(cx, cy - 40); ctx.lineTo(cx, cy + 40); ctx.stroke()

                // 标签
                ctx.fillStyle = "#505050"
                ctx.font = "12px 'Microsoft YaHei', sans-serif"
                ctx.fillText("X", cx + 44, cy + 4)
                ctx.fillText("Y", cx + 4, cy - 44)

                // 底部提示
                ctx.fillStyle = "#8a8a8a"
                ctx.font = "11px 'Microsoft YaHei', sans-serif"
                ctx.fillText(Lang.t("视口占位 — 后续接入 OCCT AIS 渲染"), 12, h - 12)
            }
        }
    }

    // 右上角视图立方体 + 坐标系由 OCCT AIS_ViewCube 在 3D 视口内渲染，
    // 不再使用 QML 占位组件。
}
