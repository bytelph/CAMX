import QtQuick
import QtQuick.Controls
import QtQuick.Window
import CAMX.Theme 1.0
import CAMX.NotificationManager 1.0

// 单个 CAMX 文档窗口：由 WindowManager 在同一进程内动态创建（「新建项目」即再开一个）。
// 每个窗口拥有独立的 ribbon / 3D 视口 / 状态栏 / 项目树与无边框窗口控制。
ApplicationWindow {
    id: root
    // 默认窗口大小为当前屏幕的 75%（每次新建窗口均按此尺寸打开）。
    // Qt 6 中 Screen.width/height 已是逻辑像素（DIP），与 Window.width/height 同一坐标系，
    // 无需再除以 devicePixelRatio（否则高 DPI 缩放下窗口会缩成屏幕的 50%）。
    width: Math.round(Screen.width * 0.75)
    height: Math.round(Screen.height * 0.75)

    // 初始位置只在窗口创建时算一次。不能用 x/y 绑定：它们依赖 width/height，最大化
    // 时 width/height 被改变会触发绑定重算、把窗口重新居中，导致窗口整体下移、底部
    // 状态栏被挤出工作区（实测下移 24 逻辑像素，正是 (Screen.height-工作区高)/2）。
    Component.onCompleted: {
        x = Math.round((Screen.width - width) / 2)
        y = Math.round((Screen.height - height) / 2)
    }
    title: "CAMX — 计算机辅助制造"
    color: Theme.bg

    // 无边框窗口
    flags: Qt.Window | Qt.FramelessWindowHint

    // Windows 11 圆角：普通状态圆角，最大化/全屏不圆角（Win10 无此 API 自动回退）
    onVisibleChanged: if (visible) WindowController.applyWindowCorners(root)
    onVisibilityChanged: WindowController.applyWindowCorners(root)

    // 「导入模型」：把选中的文件转发给中央 3D 视口（Viewport 再转发到 GraphicsViewport），
    // 同时登记到 CAM 会话（加工模型另行导入 OCCT BRep，用于刀路计算）。
    function importFile(url) {
        mainViewport.importFile(url)
        var c = mainViewport.cam
        if (c)
            c.importModel(url)
    }

    // 「导出模型」：把保存路径转发给中央 3D 视口写文件
    function exportFile(url) {
        mainViewport.exportFile(url)
    }

    // 「导入刀路(APT)」：解析 APT/CLS 文件并把刀路段显示到 3D 视口（逐运动类型分色）。
    function importAptToolpath(url) {
        var c = mainViewport.cam
        if (!c) {
            NotificationManager.push("error", "无法导入刀路", "3D 视口尚未就绪")
            return
        }
        if (!c.importAptToolpath(url))
            NotificationManager.push("error", "导入刀路失败", c.status)
        else
            NotificationManager.push("success", "导入刀路", c.status)
    }

    // —— CAM 工序 ——

    // 新建工序（kind 为 CamController::addOperation 的工序类型序号）：
    // 面铣 0 / 单向面铣 1 / 中间面铣 2 / 平面轮廓 3 / 型腔 4 / 分层粗加工 5 /
    // 等高精加工 6 / 钻孔 7 / 深孔钻 8。
    function createCamOperation(kind) {
        var c = mainViewport.cam
        if (!c) {
            NotificationManager.push("error", "无法新建工序", "3D 视口尚未就绪")
            return
        }
        var id = c.addOperation(kind)
        if (id === "") {
            NotificationManager.push("error", "无法新建工序", c.status)
            return
        }
        projectPanel.activeTab = 1
    }

    // 删除当前选中的工序。
    function removeCamOperation() {
        var c = mainViewport.cam
        if (c && !c.removeCurrentOperation() && c.status)
            NotificationManager.push("warning", "删除工序", c.status)
    }

    // 生成当前工序刀路。
    function generateCamOperation() {
        var c = mainViewport.cam
        if (c)
            c.generateCurrent()
    }

    // 生成全部工序刀路。
    function generateAllCamOperations() {
        var c = mainViewport.cam
        if (c)
            c.generateAll()
    }

    // —— 项目 / NC（由 WindowManager 的对话框回调）——

    function saveCamProject(url) {
        var c = mainViewport.cam
        if (c)
            c.saveProject(url)
    }

    function openCamProject(url) {
        var c = mainViewport.cam
        if (!c) {
            NotificationManager.push("error", "打开项目失败", "3D 视口尚未就绪")
            return
        }
        if (!c.openProject(url)) {
            NotificationManager.push("error", "打开项目失败", c.status)
            return
        }
        // 用项目记录重新导入几何（项目只保存路径，打开时重建加工模型）。
        mainViewport.clearModels()
        var models = c.models
        for (var i = 0; i < models.length; i++) {
            var path = String(models[i].path).replace(/\\/g, "/")
            mainViewport.importFile("file:///" + path)
        }
        projectPanel.activeTab = 1
    }

    function exportCamNc(url) {
        var c = mainViewport.cam
        if (!c)
            return
        if (!c.exportNc(url))
            NotificationManager.push("error", "导出 NC 失败", c.status)
        else
            NotificationManager.push("success", "导出 NC", c.status)
    }

    // —— 项目数据（M0 占位）——
    // 刀具库的「装配列表」属于当前项目，而不是全局配置：
    //   * 新建窗口 = 新建项目 → 首次打开刀具库为空（不再回退到示例库 / 全局存档）
    //   * 同一窗口内关闭再打开刀具库 → 数据保留
    //   * .ccpj 读写尚未实现，因此项目状态先由窗口对象持有；接入文档模块后
    //     保存/打开项目时序列化 / 恢复本属性即可。
    // 注意：不要再写 %APPDATA%/CAMX/CAMX/tool_library.json——那是「全局刀具库」，
    // 若与项目列表共用会让所有窗口共享同一份装配数据。
    property var projectToolLibrary: ({ assemblies: [], equipSeq: 0 })

    // 几何体节点（MCS / WORKPIECE / MILL_AREA / MILL_BOUNDARY，由「创建几何体」对话框创建）。
    // 与刀具库一样属于当前项目，暂由窗口对象持有；项目树「操作 → 几何体」列出这些节点。
    property var geometryNodes: []

    // 「创建几何」：打开创建几何体对话框（Ribbon 的 CAM → 插入 → 创建几何）
    function openCreateGeometryDialog() {
        createGeometryDialog.open()
    }

    // 对话框确认/应用时回调：登记几何体节点并提示
    function createGeometryNode(node) {
        geometryNodes = geometryNodes.concat([node])
        projectPanel.activeTab = 1
        NotificationManager.push("success", "创建几何体", node.userName + "  (" + node.subtype + ")")
    }

    // Agent 模式：开启后隐藏左侧操作区与 ribbon 工具栏，界面变为「左 Agent 聊天 / 右 3D」。
    // 由标题栏搜索框左侧的拨钮切换（Ribbon 写回本属性），默认关闭（当前布局）。
    property bool agentMode: false

    // 「刀具库」：打开模态刀具库对话框（Ribbon 的「文件/配置」或「配置」页按钮调用）
    function openToolLibrary() {
        toolLibraryDialog.open()
    }

    // 主内容区：用显式锚点纵向堆叠（而非 ColumnLayout）。中央视口区直接锚在 ribbon 底部，
    // ribbon 收起/展开的高度动画会同步带动 3D 视口与项目树平滑向上填满 / 向下回缩，
    // 避免 ColumnLayout 重新布局时逐帧跳变（那会导致过渡时出现空隙）。
    Ribbon {
        id: mainRibbon
        anchors.top: parent.top
        anchors.left: parent.left
        anchors.right: parent.right
        target: root
        viewport: mainViewport
    }

    StatusBar {
        id: statusBar
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.bottom: parent.bottom
        cursorCoordinates: mainViewport.cursorCoordinates
        importStatus: mainViewport.importStatus
        exportStatus: mainViewport.exportStatus
        importProgress: mainViewport.importProgress
    }

    Item {
        id: viewportArea
        anchors.top: mainRibbon.bottom
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.bottom: statusBar.top

        // Agent 聊天窗（左侧）：默认与 3D 视口 1:1；右边界可拖拽调整比例。
        // agentChatWidth < 0 表示尚未手动拖拽 → 跟随窗口宽的一半（保持 1:1）。
        property real agentChatWidth: -1
        readonly property real effectiveAgentWidth:
            agentChatWidth >= 0 ? agentChatWidth : width / 2
        property bool resizingChat: false   // 拖拽边界中：关闭滑入动画，避免跟随滞后
        property real chatInset: root.agentMode ? effectiveAgentWidth : 0
        Behavior on chatInset {
            enabled: !viewportArea.resizingChat
            NumberAnimation { duration: 240; easing.type: Easing.OutCubic }
        }

        // 3D 视口铺满中央区域；Agent 模式时左侧让位给聊天窗（leftMargin = chatInset）。
        Viewport {
            id: mainViewport
            anchors.fill: parent
            anchors.leftMargin: viewportArea.chatInset
        }

        // 消息通知气泡：悬浮在 3D 视口顶部（ribbon 正下方），像手机推送一样弹出
        ToastLayer {
            id: toastLayer
            anchors.top: parent.top
            anchors.left: parent.left
            anchors.right: parent.right
            height: 0
            z: 200
        }

        // 全局消息通知（NotificationManager.push 广播）→ 本窗口气泡
        Connections {
            target: NotificationManager
            function onNotify(type, title, message) { toastLayer.push(type, title, message) }
        }

        // 模型导入结果 → 按类型弹出气泡（正在导入的中间态不弹，避免刷屏）
        Connections {
            target: mainViewport
            function onImportStatusChanged() {
                var s = mainViewport.importStatus
                if (s.indexOf("失败") >= 0)
                    toastLayer.push("error", "导入失败", s.replace("导入失败：", ""))
                else if (s.indexOf("已导入") === 0)
                    toastLayer.push("success", "导入成功", s.replace("已导入：", ""))
            }
        }

        // 模型导出结果 → 按类型弹出气泡（正在导出的中间态不弹）
        Connections {
            target: mainViewport
            function onExportStatusChanged() {
                var s = mainViewport.exportStatus
                if (s.indexOf("失败") >= 0)
                    toastLayer.push("error", "导出失败", s.replace("导出失败：", ""))
                else if (s.indexOf("已导出") === 0)
                    toastLayer.push("success", "导出成功", s.replace("已导出：", ""))
            }
        }

        // 项目树：白色底板悬浮在视口左侧（上/左/下边距一致 12）；宽度由面板内部管理
        // （默认 260，右缘可拉伸，右上角可折叠/展开）。Agent 模式开启时淡出隐藏。
        ProjectPanel {
            id: projectPanel
            anchors.top: parent.top
            anchors.left: parent.left
            anchors.bottom: parent.bottom
            anchors.topMargin: 12
            anchors.leftMargin: 12
            anchors.bottomMargin: 12
            viewport: mainViewport
            cam: mainViewport.cam
            geometryNodes: root.geometryNodes
            opacity: root.agentMode ? 0 : 1
            visible: opacity > 0
            Behavior on opacity { NumberAnimation { duration: 180 } }
        }

        // CAM 工序参数面板：悬浮在视口右侧，显示当前工序参数并提供「生成刀路 / 导出 NC」。
        CamOperationPanel {
            id: camPanel
            cam: mainViewport.cam
            anchors.right: parent.right
            anchors.verticalCenter: parent.verticalCenter
            anchors.rightMargin: 12
            z: 150
            onExportNcRequested: WindowManager.exportNc(root)
        }

        // APT 刀路内容面板：悬浮在项目树右侧，显示 APT 原文并在仿真时高亮当前行。
        AptPanel {
            id: aptPanel
            cam: mainViewport.cam
            agentMode: root.agentMode
            anchors.top: projectPanel.top
            anchors.bottom: projectPanel.bottom
            anchors.left: projectPanel.right
            anchors.leftMargin: 8
            z: 140
        }

        // 规则：左侧树面板右侧的弹出面板（APT 刀路）只要没关闭，树面板就保持不透明，
        // 避免弹出窗口的内容从树面板的半透明底透出来。
        Connections {
            target: aptPanel
            function onVisibleChanged() { projectPanel.forceOpaque = aptPanel.visible }
        }

        // CAM 刀路生成 / 清除 → 显示到 3D 视口（切削段蓝色、快速移动浅灰）。
        Connections {
            target: mainViewport.cam
            ignoreUnknownSignals: true
            function onToolpathChanged() {
                if (mainViewport.cam)
                    mainViewport.displayToolpath(mainViewport.cam.toolpathGeometry)
            }
        }

        // APT/CLS 刀路解析完成 → 显示到 3D 视口（逐运动类型分色），并在刀路起点叠加刀具模型。
        // 刀具不随导入立即显示：仿真走到「调刀（LOAD/TOOL）」行才显示（见 onAptSimulationChanged）。
        Connections {
            target: mainViewport.cam
            ignoreUnknownSignals: true
            function onAptToolpathChanged() {
                if (!mainViewport.cam)
                    return
                mainViewport.displayAptToolpath(mainViewport.cam.aptToolpathSegments)
                var tool = mainViewport.cam.aptTool
                if (tool && tool.kind)
                    mainViewport.displayAptTool(tool.kind, tool.params, tool.x, tool.y, tool.z,
                                                tool.i !== undefined ? tool.i : 0,
                                                tool.j !== undefined ? tool.j : 0,
                                                tool.k !== undefined ? tool.k : 1)
                else
                    mainViewport.displayAptTool("", {}, 0, 0, 0, 0, 0, 1)
                mainViewport.setAptToolVisible(false)
            }
        }

        // APT 刀路仿真推进 → 刀具沿路径移动，刀路渐进显示；停止时恢复完整刀路。
        // 刀具显隐跟随 APT 源行：走到调刀（LOAD/TOOL）行显示，走到 PAINT/TOOL,NOMORE 行隐藏。
        Connections {
            target: mainViewport.cam
            ignoreUnknownSignals: true
            function onAptSimulationChanged() {
                var c = mainViewport.cam
                if (!c)
                    return
                var sim = c.aptSimulation
                if (sim.running)
                    aptPanel.closed = false   // 点击「仿真」才弹出 APT 面板
                if (sim.running && sim.toolVisible === true) {
                    mainViewport.setAptToolVisible(true)
                    mainViewport.moveAptTool(sim.x, sim.y, sim.z,
                                             sim.i !== undefined ? sim.i : 0,
                                             sim.j !== undefined ? sim.j : 0,
                                             sim.k !== undefined ? sim.k : 1)
                } else {
                    mainViewport.setAptToolVisible(false)
                }
                if (sim.running)
                    mainViewport.revealAptToolpath(c.aptRevealFullCount, c.aptRevealPartial)
                else
                    mainViewport.displayAptToolpath(c.aptToolpathSegments)
            }
        }

        // Agent 聊天窗（左侧）：Agent 模式开启时从左缘滑入。
        AgentChatPanel {
            id: agentChatPanel
            width: viewportArea.effectiveAgentWidth
            height: parent.height
            x: viewportArea.chatInset - viewportArea.effectiveAgentWidth
            visible: viewportArea.chatInset > 0 || root.agentMode

            // 右边界拖拽把手：拖向右侧变宽、拖向左侧变窄（限制 360 .. 宽-360）
            MouseArea {
                id: chatResizeHandle
                anchors.right: parent.right
                anchors.top: parent.top
                anchors.bottom: parent.bottom
                width: 6
                cursorShape: Qt.SizeHorCursor
                property real pressX: 0
                property real startWidth: 0
                onPressed: {
                    pressX = mapToItem(null, mouseX, 0).x
                    startWidth = viewportArea.effectiveAgentWidth
                    viewportArea.resizingChat = true
                }
                onPositionChanged: {
                    if (pressed) {
                        var gx = mapToItem(null, mouseX, 0).x
                        var newW = startWidth + (gx - pressX)
                        var maxW = Math.max(360, viewportArea.width - 360)
                        viewportArea.agentChatWidth = Math.max(360, Math.min(maxW, newW))
                    }
                }
                onReleased: viewportArea.resizingChat = false
                onCanceled: viewportArea.resizingChat = false
            }
        }
    }

    // —— 刀具库弹窗：独立无边框浮动窗口，父窗口为主文档窗口（窗口级模态）——
    ToolLibraryDialog {
        id: toolLibraryDialog
        ownerWindow: root
        transientParent: root
        modality: Qt.WindowModal
    }

    // —— 创建几何体对话框（无边框浮动窗口，窗口级模态）——
    CreateGeometryDialog {
        id: createGeometryDialog
        ownerWindow: root
        transientParent: root
        modality: Qt.WindowModal
    }

    // —— 四周缩放把手（无边框窗口手动提供边缘拖拽缩放）——
    WindowResizeHandle { target: root; edges: 2;  cursorShape: Qt.SizeVerCursor;  anchors.top: parent.top;       anchors.left: parent.left;   anchors.right: parent.right;  height: 5; z: 100 }
    WindowResizeHandle { target: root; edges: 8;  cursorShape: Qt.SizeVerCursor;  anchors.bottom: parent.bottom; anchors.left: parent.left;   anchors.right: parent.right;  height: 5; z: 100 }
    WindowResizeHandle { target: root; edges: 1;  cursorShape: Qt.SizeHorCursor;  anchors.left: parent.left;     anchors.top: parent.top;      anchors.bottom: parent.bottom; width: 5;  z: 100 }
    WindowResizeHandle { target: root; edges: 4;  cursorShape: Qt.SizeHorCursor;  anchors.right: parent.right;   anchors.top: parent.top;      anchors.bottom: parent.bottom; width: 5;  z: 100 }
    WindowResizeHandle { target: root; edges: 3;  cursorShape: Qt.SizeFDiagCursor; anchors.top: parent.top;       anchors.left: parent.left;   width: 8; height: 8; z: 101 }
    WindowResizeHandle { target: root; edges: 6;  cursorShape: Qt.SizeBDiagCursor; anchors.top: parent.top;       anchors.right: parent.right;  width: 8; height: 8; z: 101 }
    WindowResizeHandle { target: root; edges: 9;  cursorShape: Qt.SizeBDiagCursor; anchors.bottom: parent.bottom; anchors.left: parent.left;   width: 8; height: 8; z: 101 }
    WindowResizeHandle { target: root; edges: 12; cursorShape: Qt.SizeFDiagCursor; anchors.bottom: parent.bottom; anchors.right: parent.right;  width: 8; height: 8; z: 101 }
}
