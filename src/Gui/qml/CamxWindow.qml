import QtQuick
import QtQuick.Controls
import QtQuick.Dialogs
import QtQuick.Window
import CAMX.Theme 1.0
import CAMX.NotificationManager 1.0
import CAMX.Simulation 1.0
import CAMX.Lang 1.0
import CAMX.WebView 1.0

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
        refreshMachineList()
        updateSimulationStockHighlight()
    }
    title: Lang.t("CAMX — 计算机辅助制造")
    color: Theme.bg

    // 原生窗口标题（任务栏/Alt-Tab）显式跟随语言切换（title 绑定不随 Settings 别名刷新）
    Connections {
        target: Lang
        function onLanguageChanged() { root.title = Lang.t("CAMX — 计算机辅助制造") }
    }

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
            NotificationManager.push("error", Lang.t("无法导入刀路"), Lang.t("3D 视口尚未就绪"))
            return
        }
        if (!c.importAptToolpath(url))
            NotificationManager.push("error", Lang.t("导入刀路失败"), Lang.td(c.status))
        else
            NotificationManager.push("success", Lang.t("导入刀路"), Lang.td(c.status))
    }

    // —— CAM 工序 ——

    // 新建工序（kind 为 CamController::addOperation 的工序类型序号）：
    // 面铣 0 / 单向面铣 1 / 中间面铣 2 / 平面轮廓 3 / 型腔 4 / 分层粗加工 5 /
    // 等高精加工 6 / 钻孔 7 / 深孔钻 8。
    function createCamOperation(kind) {
        var c = mainViewport.cam
        if (!c) {
            NotificationManager.push("error", Lang.t("无法新建工序"), Lang.t("3D 视口尚未就绪"))
            return
        }
        var id = c.addOperation(kind)
        if (id === "") {
            NotificationManager.push("error", Lang.t("无法新建工序"), Lang.td(c.status))
            return
        }
        projectPanel.activeModule = "CAM"
        projectPanel.activeTab = 1
    }

    // 删除当前选中的工序。
    function removeCamOperation() {
        var c = mainViewport.cam
        if (c && !c.removeCurrentOperation() && c.status)
            NotificationManager.push("warning", Lang.t("删除工序"), Lang.td(c.status))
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
            NotificationManager.push("error", Lang.t("打开项目失败"), Lang.t("3D 视口尚未就绪"))
            return
        }
        if (!c.openProject(url)) {
            NotificationManager.push("error", Lang.t("打开项目失败"), Lang.td(c.status))
            return
        }
        // 用项目记录重新导入几何（项目只保存路径，打开时重建加工模型）。
        mainViewport.clearModels()
        var models = c.models
        for (var i = 0; i < models.length; i++) {
            var path = String(models[i].path).replace(/\\/g, "/")
            mainViewport.importFile("file:///" + path)
        }
        projectPanel.activeModule = "CAM"
        projectPanel.activeTab = 1
    }

    function exportCamNc(url) {
        var c = mainViewport.cam
        if (!c)
            return
        if (!c.exportNc(url))
            NotificationManager.push("error", Lang.t("导出 NC 失败"), Lang.td(c.status))
        else
            NotificationManager.push("success", Lang.t("导出 NC"), Lang.td(c.status))
    }

    // 秒数 → 紧凑时间文本：<60 s 显示一位小数；再大显示 m:ss / h:mm:ss。
    function formatSeconds(sec) {
        if (!isFinite(sec) || sec < 0)
            return ""
        if (sec < 60)
            return sec.toFixed(1) + " s"
        var m = Math.floor(sec / 60)
        var s = Math.floor(sec % 60)
        if (m < 60)
            return m + ":" + (s < 10 ? "0" + s : s)
        var h = Math.floor(m / 60)
        m = m % 60
        return h + ":" + (m < 10 ? "0" + m : m) + ":" + (s < 10 ? "0" + s : s)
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

    // 加工坐标系节点（MCS，由「加工坐标」对话框三面法创建）：{ name, origin:[x,y,z], xAxis, yAxis, zAxis }。
    // 属当前项目（暂未写入 .ccpj），项目树「操作 → 几何体 → 加工坐标系」列出这些节点。
    property var mcsNodes: []

    // 项目树：软件启动时预置好各模块的树形根节点。不再有「建模 / 加工 / 仿真」总根节点，
    // 原来的二级节点直接作为根节点（例如 CAM 的根节点为：刀具、几何体、加工程序）。
    // 同一 module 可有多个不同的根节点（同一结构）。
    // kind = "tools" / "geometry" / "operations" 的根节点下分别挂刀具库刀具、几何体节点、工序刀路。
    property var moduleTrees: [
        { id: "cad-model", module: "CAD", root: "导入模型", detail: "模型名称: 新建模型" },
        { id: "cad-units", module: "CAD", root: "单位与精度", detail: "单位: 毫米 (mm) · 建模精度: 0.01 mm" },
        { id: "cad-sketch", module: "CAD", root: "草图", detail: "草图名称: 草图 1 · 基准面: XY 平面" },
        { id: "cad-feature", module: "CAD", root: "特征", detail: "特征类型: 拉伸 · 深度 / 角度: 20" },
        { id: "cad-boolean", module: "CAD", root: "布尔运算", detail: "运算方式: 并集 · 目标体: 实体 1 · 工具体: 实体 2" },

        { id: "cam-tool", module: "CAM", root: "刀具", kind: "tools" },
        { id: "cam-geometry", module: "CAM", root: "几何体", kind: "geometry" },
        { id: "cam-program", module: "CAM", root: "加工程序", kind: "operations" },

        { id: "sim-resource", module: "SIM", root: "导入资源" },
        { id: "sim-stock", module: "SIM", root: "毛坯设置", detail: "长度 X (mm): 100 · 宽度 Y (mm): 60 · 高度 Z (mm): 30" },
        { id: "sim-param", module: "SIM", root: "仿真参数", detail: "精度 / Dexel 步长: 1.0 mm · 结果模式: 逐段动画 · 三轴模型: 2.5D Z-MAP" },
        { id: "sim-machine", module: "SIM", root: "机床选择", detail: "仿真模式: 普通仿真 · 机床型号: 三轴立式加工中心" }
    ]

    // ribbon 标签页切换 → 项目树：CAD/CAM/SIM 显示对应模块的全部根节点；文件切到模型树形图
    function showProjectTreeForTab(title) {
        if (title === "文件") {
            projectPanel.activeTab = 0
        } else if (title === "CAD" || title === "CAM" || title === "SIM") {
            projectPanel.activeModule = title
            projectPanel.activeTab = 1
        }
    }

    // 「创建几何」：打开创建几何体对话框（Ribbon 的 CAM → 插入 → 创建几何）
    function openCreateGeometryDialog() {
        createGeometryDialog.open()
    }

    // 「毛坯」：打开毛坯设置对话框（选择包围块/包围圆柱体，拾取模型生成包围体）
    function openStockSetupDialog() {
        stockSetupDialog.open()
    }

    // 「加工坐标」：打开加工坐标系对话框（三面法拾取 3 个面创建 MCS）
    function openMcsDialog() {
        mcsDialog.open()
    }

    // 加工坐标系对话框确认时回调：登记树节点并在 3D 视图显示坐标系三轴
    function createMcsNode(node) {
        mcsNodes = mcsNodes.concat([node])
        if (mainViewport && mainViewport.gfxViewport)
            mainViewport.gfxViewport.addMcs(node)
        projectPanel.activeModule = "CAM"
        projectPanel.activeTab = 1
        NotificationManager.push("success", Lang.t("创建加工坐标系"), node.name)
    }

    // 对话框确认/应用时回调：登记几何体节点并提示
    function createGeometryNode(node) {
        geometryNodes = geometryNodes.concat([node])
        projectPanel.activeModule = "CAM"
        projectPanel.activeTab = 1
        NotificationManager.push("success", Lang.t("创建几何体"), node.userName + "  (" + Lang.t(node.subtype) + ")")
    }

    // Agent 模式：开启后隐藏左侧操作区与 ribbon 工具栏，界面变为「左 Agent 聊天 / 右 3D」。
    // 由标题栏搜索框左侧的拨钮切换（Ribbon 写回本属性），默认关闭（当前布局）。
    property bool agentMode: false

    // 「刀具库」：打开模态刀具库对话框（Ribbon 的「文件/配置」或「配置」页按钮调用）
    function openToolLibrary() {
        toolLibraryDialog.open()
    }

    // 确保当前选中的机床已加载（切换视图不重置任何仿真状态）。
    function ensureMachineForView() {
        refreshMachineList()
        if (selectedMachinePath === "") return
        if (machineSim.machineName !== "" && loadedMachinePath === selectedMachinePath)
            return
        loadedMachinePath = selectedMachinePath
        machineSim.loadMachine(localFileUrl(selectedMachinePath))
    }
    // 视图模式：0 普通仿真 / 1 机床仿真 / 2 同框对比（左机床、右普通）。
    // 只切换机床显示与视口布局，不重置毛坯/刀具/时间轴状态。
    function setSimulationViewMode(mode) {
        mode = Math.max(0, Math.min(2, parseInt(mode) || 0))
        if (viewMode === mode) return
        if (mode === 0) {
            viewMode = 0
            machineSim.machineVisible = false
        } else {
            viewMode = mode
            machineSim.machineVisible = true
            ensureMachineForView()
        }
        updateSimulationStockHighlight()
        // 布局/视口尺寸与显隐在本轮事件后生效；延迟到尺寸更新后再适配相机并强制重绘，
        // 避免切换后出现黑框或机床未居中（直到鼠标移入才刷新）。
        Qt.callLater(function() {
            if (mainViewport.gfxViewport) {
                if (mode !== 1 || machineSim.machineName !== "")
                    mainViewport.gfxViewport.machineFitAll()
                mainViewport.gfxViewport.requestRender()
            }
            if (normalViewport.gfxViewport) {
                if (mode === 2)
                    normalViewport.gfxViewport.machineFitAll()
                if (mode === 2)
                    normalViewport.gfxViewport.requestRender()
            }
        })
    }
    // 仿真毛坯悬停高亮只在「普通仿真」视口生效：单视图普通模式（viewMode 0）主视口即普通仿真；
    // 机床 / 同框对比（viewMode 1/2）主视口显示机床，不亮 IPW，右侧普通仿真副视口保持可高亮。
    function updateSimulationStockHighlight() {
        if (mainViewport.gfxViewport)
            mainViewport.gfxViewport.simulationStockHighlightable = (viewMode === 0)
        if (normalViewport.gfxViewport)
            normalViewport.gfxViewport.simulationStockHighlightable = true
    }
    function setSimulationMachineMode(on) { setSimulationViewMode(on ? 1 : 0) }
    function leaveMachineMode() { setSimulationViewMode(0) }
    // —— 「仿真」页动作：按当前仿真模式转发给普通仿真或机床仿真控制器 ——
    // 机床仿真模式下按钮驱动整机运动（刀路与普通仿真演示场景一致）；普通模式保持材料去除仿真。
    function runSDemo() {
        if (machineMode) { machineSim.startBuiltinDemo(7, 20, 6, 0, 0, 0); return }
        simulation.runS()
    }
    function run3AxisDemo() {
        if (machineMode) { machineSim.startBuiltinDemo(2, 20, 6, 0, 0, 0); return }
        simulation.run3AxisDemo()
    }
    function runCombinedDemo() {
        if (machineMode) { machineSim.startBuiltinDemo(1, 20, 6, 0, 0, 0); return }
        simulation.runCombinedDemo()
    }
    function runBallHoleDemo() {
        if (machineMode) { machineSim.startBuiltinDemo(3, 20, 6, 0, 0, 0); return }
        simulation.runBallHoleDemo()
    }
    function runFlatCircleDemo() {
        if (machineMode) { machineSim.startBuiltinDemo(4, 20, 6, 0, 0, 0); return }
        simulation.runFlatCircleDemo()
    }
    function runSquareRingDemo() {
        if (machineMode) { machineSim.startBuiltinDemo(5, 20, 6, 0, 0, 0); return }
        simulation.runSquareRingDemo()
    }
    function runTriangleRingDemo() {
        if (machineMode) { machineSim.startBuiltinDemo(6, 20, 6, 0, 0, 0); return }
        simulation.runTriangleRingDemo()
    }
    function runSLineDemo() {
        if (machineMode) { machineSim.startBuiltinDemo(8, 20, 6, 0, 0, 0); return }
        simulation.runSLineDemo()
    }
    // 「仿真 → 实测案例 → NC 文件仿真…」：先让用户选择 NC 与毛坯，再启动仿真。
    function openNcSimulationDialog() {
        // 机床仿真/同框视图下，实测案例统一走机床仿真 NC 流程（NC + 毛坯 + 刀具参数）。
        if (machineMode) {
            machineSimulationDialog.openWithSource(0)
            return
        }
        ncSimulationDialog.open()
    }
    // —— 「仿真 → 实测案例 → 机床仿真…」：转发给本窗口的 MachineSimulationController ——
    function localFileUrl(p) {
        if (!p) return ""
        var s = p.toString()
        if (s.indexOf("file:") === 0) return s
        return "file:///" + s.replace(/\\/g, "/").replace(/^\/+/, "")
    }
    function openMachineSimulationDialog() { machineSimulationDialog.open() }
    // 浏览器 WebGL2 3D 视口：启动本机服务并打开默认浏览器
    function toggleWebView() { webBridge.toggle() }
    // 左侧「机床仿真 → 程序」节点右键「仿真」：预填 NC/毛坯/机床后打开机床仿真对话框。
    function openMachineSimulationForProgram(ncPath, blankPath) {
        machineSimulationDialog.openForProgram(ncPath, blankPath)
    }
    function machineFiles() { return machineSim.discoverMachineFiles() }
    function refreshMachineList() {
        var list = machineSim.discoverMachineFiles()
        availableMachines = list
        if (selectedMachinePath === "" || list.indexOf(selectedMachinePath) < 0) {
            var def = ""
            for (var i = 0; i < list.length; ++i) {
                if (list[i].indexOf("Mill_5Axis_AC_Hermle42") >= 0) {
                    def = list[i]
                    break
                }
            }
            if (def === "" && list.length > 0)
                def = list[0]
            selectedMachinePath = def
        }
    }
    // 工具栏「机床」下拉：立即更换当前机床（机床/同框视图下重新加载）。
    function selectMachine(path) {
        if (!path) return
        selectedMachinePath = path
        if (machineMode) {
            loadedMachinePath = path
            machineSim.loadMachine(localFileUrl(path))
        }
    }
    function loadMachineFile(path) {
        var p = path.toString()
        if (availableMachines.indexOf(p) >= 0)
            selectedMachinePath = p
        loadedMachinePath = p
        machineSim.loadMachine(localFileUrl(p))
    }
    function prepareMachineSimulation() {
        simulation.reset()
        if (viewMode === 0) viewMode = 1
        machineSim.machineVisible = true
        ensureMachineForView()
    }
    property bool collisionEnabled: true
    property alias pauseOnContact: simulation.pauseOnContact
    property alias feedPlayback: simulation.feedPlayback
    function prepareCollision(machine, d, l, d2, l2) {
        var tools = JSON.parse(JSON.stringify(projectToolLibrary.assemblies || []))
        for (var i = 0; i < tools.length; ++i) {
            tools[i].diameter = !machine && tools[i].number === 2 ? d2 : d
            tools[i].length2 = l2
        }
        simulation.configureCollision(localFileUrl(simProjectPanel.fixturePath), tools,
                                      collisionEnabled, machine, l)
    }
    function startMachineNc(ncUrl, blankUrl, toolLength, toolDiameter, toolCornerRadius,
                            ox, oy, oz) {
        prepareMachineSimulation()
        prepareCollision(true, toolDiameter, Math.max(toolLength, toolCornerRadius), 0, 0)
        machineSim.startNcWithBlank(localFileUrl(ncUrl), localFileUrl(blankUrl),
                                    toolLength, toolDiameter, toolCornerRadius,
                                    ox, oy, oz)
    }
    function startMachineDemo(toolLength, toolDiameter, ox, oy, oz) {
        prepareMachineSimulation()
        machineSim.startDemoPoses(toolLength, toolDiameter, ox, oy, oz)
    }
    function startMachineThreeAxisDemo(toolLength, toolDiameter, ox, oy, oz) {
        prepareMachineSimulation()
        machineSim.startThreeAxisDemoPoses(toolLength, toolDiameter, ox, oy, oz)
    }
    function setMachineShowEnclosure(on) { machineSim.showEnclosure = on }
    function toggleMachineDoor() { machineSim.doorOpen = !machineSim.doorOpen }
    function setMachineDoorOpen(on) { machineSim.doorOpen = !!on }
    function setMachineShowTool(on) { machineSim.showTool = on }
    function setMachineShowStock(on) { machineSim.showStock = on }
    function setMachineWorkpiece(url) { machineSim.setWorkpieceModel(localFileUrl(url)) }
    function setMachineShowWorkpiece(on) { machineSim.showWorkpiece = on }
    // 毛坯设定：按长/宽/高参数生成方块 STL，返回本地文件路径（失败返回空串）。
    function generateStockBoxStl(length, width, height) {
        return simulation.generateBoxStockStl(length, width, height)
    }
    function scrubSeek(step) {
        simulation.seek(step)
    }
    function toggleActivePlayback() {
        simulation.toggleTimelinePlayback()
    }
    function runNcMillingDemo(ncUrl, blankUrl, toolDiameter, toolLength,
                              toolCornerRadius, tool2Diameter, tool2Length,
                              tool2CornerRadius) {
        prepareCollision(false, toolDiameter, toolLength, tool2Diameter, tool2Length)
        simulation.runNcMillingDemo(ncUrl, blankUrl, toolDiameter, toolLength,
                                    toolCornerRadius, tool2Diameter, tool2Length,
                                    tool2CornerRadius)
    }
    function pauseSimulation() {
        simulation.pause()
        if (machineMode) machineSim.pause()
    }
    function resetSimulation() {
        simulation.reset()
        if (machineMode) {
            machineSim.reset()
            if (selectedMachinePath !== "") {
                loadedMachinePath = selectedMachinePath
                machineSim.loadMachine(localFileUrl(selectedMachinePath))
            }
        }
    }
    // 「仿真 → 导出 → 导出毛坯 STL…」：选择保存路径后交给控制器（后台简化/缓存）。
    function exportStockStl() {
        stockStlDialog.open()
    }
    // 「仿真 → 精度」：修改 Dexel 步长（下次运行生效）。
    function setSimulationResolution(step) {
        simulation.dexelStep = step
    }
    // 「仿真 → 结果」：切换“只显示最终结果 / 逐段动画”（下次运行生效）。
    function setSimulationFinalOnly(on) {
        simulation.finalOnly = on
    }
    // 「仿真 → 模型」：三轴数据模型 0 = 2.5D Z-MAP，1 = Tri-Dexel（下次运行生效）。
    function setSimulationThreeAxisModel(kind) {
        simulation.threeAxisModel = kind
    }
    // 「仿真 → 速度」：动画/面片刷新速度（0.02..1.0，1=m最大；不改变底层仿真计算）。
    function setSimulationPlaybackSpeed(speed) {
        simulation.playbackSpeed = speed
    }
    // 「仿真 → 扫掠」：显示/隐藏刀具扫掠体（半透明透视）。
    function setSimulationSweptVolume(on) {
        simulation.showSweptVolume = on
    }
    // 「仿真 → 刀具」：显示/隐藏运动刀具（只影响显示；两种模式与同框共享）。
    function setSimulationToolVisible(on) {
        simulation.showTool = on
    }

    // 「仿真 → 毛坯」：哑光 / 光滑着色切换（仅影响显示，不改仿真数据）。
    function setSimulationSmoothShading(on) {
        if (mainViewport.gfxViewport)
            mainViewport.gfxViewport.simulationSmoothShading = on
        if (normalViewport.gfxViewport)
            normalViewport.gfxViewport.simulationSmoothShading = on
    }

    // 供 Ribbon 精度选择器/结果开关读取的只读镜像（两种模式共享同一份仿真状态）。
    property alias ncCutTolerance: simulation.ncCutTolerance
    readonly property real simulationResolution: simulation.dexelStep
    readonly property bool simulationRunning: simulation.running
    readonly property bool simulationFinalOnly: simulation.finalOnly
    readonly property int simulationThreeAxisModel: simulation.threeAxisModel
    readonly property real simulationPlaybackSpeed: simulation.playbackSpeed
    readonly property bool simulationSweptVolume: simulation.showSweptVolume
    readonly property bool simulationToolVisible: simulation.showTool
    readonly property bool simulationSmoothShading: mainViewport.gfxViewport
                                                    ? mainViewport.gfxViewport.simulationSmoothShading
                                                    : false

    // —— 视图模式与机床状态 ——
    // 0 = 普通仿真，1 = 机床仿真，2 = 同框对比（左机床、右普通）。
    property int viewMode: 0
    readonly property bool machineMode: viewMode !== 0
    readonly property bool splitView: viewMode === 2
    readonly property bool machineDoorOpen: machineSim.doorOpen
    property var availableMachines: []
    property string selectedMachinePath: ""
    property string loadedMachinePath: ""
    property string machineLoadText: machineSim.status
    property string machineInfoText: machineSim.machineInfo
    property string machineNameText: machineSim.machineName
    readonly property string activeStatus: simulation.status !== ""
                                            ? simulation.status : machineSim.status
    readonly property var activeSim: simulation
    readonly property bool activeRunning: simulation.running || machineSim.busy
    readonly property bool activeScrubEnabled: simulation.scrubEnabled
    readonly property bool activeTimelinePlaying: simulation.timelinePlaying || simulation.followingLive
    readonly property int activeDisplayStep: simulation.displayStep
    readonly property int activeTotalSteps: simulation.totalSteps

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
        onTabActivated: (title) => root.showProjectTreeForTab(title)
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

        // 主 3D 视口：单视图时铺满（Agent 模式左侧让位给聊天窗）；同框对比时为左侧机床视口。
        Viewport {
            id: mainViewport
            anchors.left: parent.left
            anchors.leftMargin: root.splitView ? 0 : viewportArea.chatInset
            anchors.top: parent.top
            anchors.bottom: parent.bottom
            width: root.splitView ? Math.round(parent.width / 2)
                                  : (parent.width - viewportArea.chatInset)
            simulationStockHighlight: !root.machineMode
        }
        // 同框对比右侧普通仿真视口：与主视口共享同一份仿真状态。
        Viewport {
            id: normalViewport
            visible: root.splitView
            anchors.right: parent.right
            anchors.top: parent.top
            anchors.bottom: parent.bottom
            width: Math.round(parent.width / 2)
            simulationStockHighlight: true
        }
        // 分屏标签
        Rectangle {
            visible: root.splitView
            x: 12
            y: 12
            width: 56
            height: 22
            radius: 4
            color: "#cc2b3038"
            z: 160
            Text {
                anchors.centerIn: parent
                text: Lang.t("机床")
                color: "#ffffff"
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }
        }
        Rectangle {
            visible: root.splitView
            x: Math.round(viewportArea.width / 2) + 12
            y: 12
            width: 56
            height: 22
            radius: 4
            color: "#cc2b3038"
            z: 160
            Text {
                anchors.centerIn: parent
                text: Lang.t("普通仿真")
                color: "#ffffff"
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }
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
                    toastLayer.push("error", Lang.t("导入失败"), Lang.td(s.replace("导入失败：", "")))
                else if (s.indexOf("已导入") === 0)
                    toastLayer.push("success", Lang.t("导入成功"), Lang.td(s.replace("已导入：", "")))
            }
        }

        // 模型导出结果 → 按类型弹出气泡（正在导出的中间态不弹）
        Connections {
            target: mainViewport
            function onExportStatusChanged() {
                var s = mainViewport.exportStatus
                if (s.indexOf("失败") >= 0)
                    toastLayer.push("error", Lang.t("导出失败"), Lang.td(s.replace("导出失败：", "")))
                else if (s.indexOf("已导出") === 0)
                    toastLayer.push("success", Lang.t("导出成功"), Lang.td(s.replace("已导出：", "")))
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
            mcsNodes: root.mcsNodes
            moduleTrees: root.moduleTrees
            toolLibrary: root.projectToolLibrary.assemblies
            simController: simulation
            opacity: (root.agentMode || root.machineMode || projectPanel.activeModule === "SIM") ? 0 : 1
            visible: opacity > 0
            Behavior on opacity { NumberAnimation { duration: 180 } }
        }

        SimProjectPanel {
            id: simProjectPanel
            ownerWindow: root
            anchors.top: projectPanel.top
            anchors.left: projectPanel.left
            anchors.bottom: projectPanel.bottom
            width: projectPanel.width
            visible: !root.agentMode && (root.machineMode || projectPanel.activeModule === "SIM")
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

        // 仿真状态浮层：视口左下角，显示当前段/总段与进度条。
        Rectangle {
            id: simOverlay
            visible: simulation.running || simulation.status !== ""
                     || (root.machineMode && (machineSim.status !== ""
                                              || machineSim.totalSteps > 0))
            anchors.left: parent.left
            anchors.bottom: parent.bottom
            anchors.leftMargin: 12
            anchors.bottomMargin: 12
            width: 360
            height: 84 + (collisionResult.visible ? collisionResult.height + 18 : 0)
                    + (precisionInfo.visible ? precisionInfo.implicitHeight + 4 : 0)
            radius: 8
            color: "#f7ffffff"
            border.color: Theme.borderLight
            border.width: 1
            z: 150

            Column {
                anchors.fill: parent
                anchors.margins: 10
                spacing: 4

                Text {
                    width: parent.width
                    text: Lang.td(root.activeStatus)
                    color: Theme.text
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    elide: Text.ElideRight
                }

                // 可拖动回放进度条：位置 = 当前显示帧。拖动时暂停实时仿真并同步视口。
                // 自绘（而非 Slider）：本项目使用原生样式，控件不支持自定义 background/handle。
                Item {
                    id: scrub
                    width: parent.width
                    height: 18

                    readonly property real frac: Math.max(0, Math.min(1,
                        root.activeDisplayStep / Math.max(1, root.activeTotalSteps)))

                    Rectangle {
                        anchors.verticalCenter: parent.verticalCenter
                        width: parent.width
                        height: 4
                        radius: 2
                        color: Theme.borderLight

                        Rectangle {
                            width: scrub.frac * parent.width
                            height: parent.height
                            radius: 2
                            color: Theme.accent
                            Behavior on width { NumberAnimation { duration: 120 } }
                        }
                    }

                    Rectangle {
                        width: 12
                        height: 12
                        radius: 6
                        anchors.verticalCenter: parent.verticalCenter
                        x: scrub.frac * (scrub.width - width)
                        color: mouse.pressed ? Theme.accent : Theme.bg
                        border.color: Theme.accent
                        border.width: 1.5
                    }

                    MouseArea {
                        id: mouse
                        anchors.fill: parent
                        anchors.topMargin: -6
                        anchors.bottomMargin: -6
                        hoverEnabled: true
                        cursorShape: Qt.PointingHandCursor
                        enabled: root.activeScrubEnabled

                        function stepAt(px) {
                            return Math.round(Math.max(0, Math.min(1, px / width))
                                              * root.activeTotalSteps)
                        }
                        onPressed: function(m) { root.scrubSeek(stepAt(m.x)) }
                        onPositionChanged: function(m) {
                            if (pressed)
                                root.scrubSeek(stepAt(m.x))
                        }
                    }
                }

                // 回放控制：进度条可拖动；仿真完成后可播放/暂停缓存时间轴（速度由功能区滑块控制）。
                Row {
                    id: playbackRow
                    visible: root.activeScrubEnabled
                    spacing: 8

                    Rectangle {
                        width: 62
                        height: 22
                        radius: 4
                        color: playMouse.pressed || root.activeTimelinePlaying ? Theme.accent : Theme.bg
                        border.color: Theme.accent
                        border.width: 1
                        opacity: playMouse.enabled ? 1.0 : 0.5

                        Text {
                            anchors.centerIn: parent
                            text: Lang.t(root.activeTimelinePlaying ? "⏸ 暂停" : "▶ 播放")
                            color: root.activeTimelinePlaying ? "#ffffff" : Theme.text
                            font.pixelSize: 10
                            font.family: Theme.fontFamily
                        }

                        MouseArea {
                            id: playMouse
                            anchors.fill: parent
                            enabled: !root.activeRunning || simulation.ncAnimation
                            cursorShape: Qt.PointingHandCursor
                            onClicked: root.toggleActivePlayback()
                        }
                    }

                    Text {
                        anchors.verticalCenter: parent.verticalCenter
                        text: Lang.t(root.activeTimelinePlaying ? "回放中"
                              : (root.activeRunning ? "仿真中…" : "回放"))
                        color: Theme.textDim
                        font.pixelSize: 10
                        font.family: Theme.fontFamily
                    }
                }

                Text {
                    width: parent.width
                    text: {
                        var unit = Lang.t(root.machineMode ? " 步" : " 段")
                        var t = simulation.displayStep + " / " + simulation.totalSteps + unit
                        if (!root.machineMode && simulation.ncPrecisionReport === "")
                            t += " · " + simulation.dexelStep.toFixed(1) + " mm"
                        if (simulation.running || simulation.elapsedSeconds > 0)
                            t += Lang.t(" · 用时 ") + formatSeconds(simulation.elapsedSeconds)
                        if (simulation.running && simulation.remainingSeconds >= 0)
                            t += Lang.t(" · 剩余约 ") + formatSeconds(simulation.remainingSeconds)
                        return t
                    }
                    color: Theme.textDim
                    font.pixelSize: 10
                    font.family: Theme.fontFamily
                    elide: Text.ElideRight
                }
                Column {
                    id: collisionResult
                    width: parent.width
                    visible: simulation.collisionSummary.length > 0
                    spacing: 3
                    Text {
                        width: parent.width
                        text: simulation.collisionSummary
                        wrapMode: Text.Wrap
                        font.pixelSize: 11
                        color: simulation.collisionItems.length > 0 ? "#b42318" : Theme.text
                    }
                    Row {
                        spacing: 6
                        visible: simulation.collisionItems.length > 0
                        height: visible ? 28 : 0
                        ComboBox {
                            id: collisionList
                            width: 263
                            height: 28
                            font.pixelSize: 12
                            model: simulation.collisionItems
                            onActivated: index => simulation.showCollision(index)
                        }
                        Button {
                            width: 64
                            height: 28
                            text: "定位"
                            enabled: !simulation.running
                            onClicked: simulation.showCollision(collisionList.currentIndex)
                        }
                    }
                }
                Text {
                    id: precisionInfo
                    width: parent.width
                    visible: !root.machineMode && text.length > 0
                    text: simulation.ncPrecisionReport
                    wrapMode: Text.Wrap
                    color: Theme.text
                    font.pixelSize: 11
                }
            }
        }
    }

    // 仿真控制器（每窗口一个）：worker 线程跑内核，经 queued invoke 刷新视口。
    SimulationController {
        id: simulation
        viewport: mainViewport.gfxViewport
        secondaryViewport: normalViewport.gfxViewport
    }

    // 机床仿真控制器（每窗口一个）：加载 .qmch 机床、构建轨迹并驱动视口部件运动。
    MachineSimulationController {
        id: machineSim
        viewport: mainViewport.gfxViewport
        secondaryViewport: normalViewport.gfxViewport
        cuttingController: simulation
    }

    // 视口加载完成后按当前视图模式同步毛坯悬停高亮开关（普通仿真视口可高亮、机床视口不可）。
    Connections {
        target: mainViewport
        function onGfxViewportChanged() { root.updateSimulationStockHighlight() }
    }
    Connections {
        target: normalViewport
        function onGfxViewportChanged() { root.updateSimulationStockHighlight() }
    }
    // 浏览器 WebGL2 3D 视口数据桥（旁路镜像主视口数据，供独立浏览器窗口查看）。
    WebBridge {
        id: webBridge
        viewport: mainViewport.gfxViewport
        simulation: simulation
        machineSimulation: machineSim
    }

    Connections {
        target: webBridge
        function onLastErrorChanged() {
            if (webBridge.lastError !== "")
                toastLayer.push("error", "网页 3D", webBridge.lastError)
        }
    }

    // 仿真完成/失败 → 顶部 toast。
    Connections {
        target: simulation
        function onSimulationCompleted(summary) {
            toastLayer.push("success", Lang.t("仿真完成"), Lang.td(summary))
        }
        function onSimulationFailed(message) {
            toastLayer.push("error", Lang.t("仿真失败"), Lang.td(message))
        }
    }

    // 机床仿真错误 / 轨迹就绪 → toast 与状态同步。
    Connections {
        target: machineSim
        function onErrorOccurred(message) {
            toastLayer.push("error", Lang.t("机床仿真失败"), Lang.td(message))
        }
        function onTrajectoryReady() {
            if (root.viewMode === 0)
                root.setSimulationViewMode(1)
        }
    }

    // 导出毛坯 STL：保存路径对话框（由仿真控制器在后台简化完成后原子写出）。
    FileDialog {
        id: stockStlDialog
        title: Lang.t("导出毛坯 STL")
        fileMode: FileDialog.SaveFile
        nameFilters: [Lang.t("STL 文件 (*.stl)")]
        onAccepted: {
            var p = selectedFile.toString()
            if (!/\.stl$/i.test(p))
                p += ".stl"
            simulation.exportStockStl(p)
        }
    }

    // 毛坯网格导出结果 → 顶部 toast（"正在简化/简化完成"等中间态不弹）。
    Connections {
        target: simulation
        function onExportStatusChanged() {
            var s = simulation.exportStatus
            if (s.indexOf("导出失败：") === 0)
                toastLayer.push("error", Lang.t("导出失败"), Lang.td(s.replace("导出失败：", "")))
            else if (s.indexOf("已导出：") === 0)
                toastLayer.push("success", Lang.t("导出成功"), Lang.td(s.replace("已导出：", "")))
            else if (s.indexOf("网格简化完成") === 0)
                toastLayer.push("success", Lang.t("网格已简化（显示/导出）"),
                                Lang.td(s.replace("网格简化完成", "")))
            else if (s.indexOf("网格简化失败：") === 0)
                toastLayer.push("error", Lang.t("网格简化失败"),
                                Lang.td(s.replace("网格简化失败：", "")))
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

    // —— 毛坯设置对话框（无边框浮动窗口，始终置顶、非模态，拾取时需与 3D 视图交互）——
    StockSetupDialog {
        id: stockSetupDialog
        ownerWindow: root
        viewport: mainViewport
        transientParent: root
    }

    // —— 加工坐标系对话框（无边框浮动窗口，始终置顶、非模态，拾取时需与 3D 视图交互）——
    McsDialog {
        id: mcsDialog
        ownerWindow: root
        viewport: mainViewport
        transientParent: root
    }

    // —— NC 文件仿真：选择 NC 程序与毛坯 STL 后启动 ——
    NcSimulationDialog {
        id: ncSimulationDialog
        ownerWindow: root
    }

    // —— 机床仿真：选择机床 / NC 程序或内置示例后启动 ——
    MachineSimulationDialog {
        id: machineSimulationDialog
        ownerWindow: root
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
