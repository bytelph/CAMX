import QtQuick
import QtQuick.Controls
import QtQuick.Window
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 刀具库弹窗（独立无边框浮动窗口）：
//   标题栏 → 菜单栏（刀具/探针/刀柄/配置/选项，前三个切换下方按钮区）
//   → 工具按钮区 → 左「装备列表」 / 中「装备信息表」 / 右「3D 窗口」→ 底部按钮
// 由 CamxWindow 以 ownerWindow / transientParent 绑定主窗口，首次打开时在主窗口中央弹出。
// 装备列表属于「项目」而非全局配置：数据读写 CamxWindow.projectToolLibrary（M0 由窗口
// 对象持有，.ccpj 接入后随项目保存/打开）。新窗口（新项目）首次打开为空；同一窗口内
// 关闭再打开保留。不要再落 %APPDATA%/CAMX/CAMX/tool_library.json（那是全局刀具库）。
Window {
    id: dlg
    title: Lang.t("刀具库")
    flags: Qt.Window | Qt.FramelessWindowHint
    color: "#f2f3f5"
    visible: false

    // 首次打开时居中的参考窗口（主文档窗口）
    property var ownerWindow: null
    property bool centered: false

    width: Math.min(1420, Screen.desktopAvailableWidth - 80)
    height: Math.min(900, Screen.desktopAvailableHeight - 80)
    minimumWidth: 1320
    minimumHeight: 720

    property string selectedTool: ""   // 当前点击的工具（3D 窗口预览名称）
    property string selectedKind: ""   // 当前点击工具的轮廓（3D 装配视图预览用）
    property int toolPage: 0           // 按钮区当前页：0=刀具 1=探针 2=刀柄

    // 3D 预览的显示规则（按当前选中的节点逐级区分，不要混用）：
    //   * 根节点（T+刀号） → 显示装配模型（刀具 + 刀柄，刀柄在刀具上方同轴）
    //   * 刀具子节点      → 只显示刀具模型
    //   * 刀柄子节点      → 只显示刀柄模型
    // 各入口（点击/拖放/按钮区）都显式调用 showToolModel/showAssembly；
    // 不再依赖 selectedKind 的 onChanged（同一类型换了参数时不会触发，会残留旧模型）。

    // 当前选中节点里与 selectedKind 匹配的参数（刀具或刀柄）；无匹配返回 null（用默认尺寸）。
    function currentToolParams() {
        if (!currentNode)
            return null
        if (selectedKind !== "" && selectedKind === currentNode.toolKind && currentNode.toolParams)
            return currentNode.toolParams
        if (selectedKind !== "" && selectedKind === currentNode.holderKind && currentNode.holderParams)
            return currentNode.holderParams
        return null
    }

    // 探针类刀具（球头探针 / 雷尼绍探头）：中间面板改用 ProbeParamsPanel（型号/测量速度等）。
    function isProbeKind(kind) {
        return kind === "probe_ball" || kind === "renishaw"
    }
    readonly property bool isProbeNode: currentNode ? isProbeKind(currentNode.toolKind) : false

    // 3D 预览参数：优先用当前节点里匹配选中类型的参数；无匹配时退回该类型默认参数。
    // 刀尖几何现由圆角半径 R 决定，若按钮区预览传空参数（R=0），球头刀/牛鼻刀会退化成平底，
    // 因此这里必须回退到该类型的默认 R（球头 R=D/2、牛鼻 R=2）。
    function previewParams(kind) {
        var p = currentToolParams()
        if (p)
            return p
        if (kind && kind.indexOf("holder_") === 0)
            return defaultHolderParams({ kind: kind })
        return defaultToolParams({ kind: kind })
    }

    // 请求 3D 预览视口显示程序化生成的刀具回转体；无 OCCT 或视口未就绪时静默忽略。
    function showToolModel(kind, params) {
        if (occAvailable && tool3dLoader.item && tool3dLoader.item.displayToolShape)
            tool3dLoader.item.displayToolShape(kind, params ? params : ({}))
    }

    readonly property color lineColor: "#dde1e6"
    readonly property color textColor: "#2b3038"
    readonly property color textMuted: "#6b7280"
    readonly property color accentBlue: "#2f6fd0"

    // —— 菜单栏：前三个切换按钮区，后两个为占位菜单 ——
    property var menuItems: [
        { text: "刀具", page: 0 },
        { text: "探针", page: 1 },
        { text: "刀柄", page: 2 },
        { text: "配置", page: -1 },
        { text: "选项", page: -2 }
    ]

    // —— 按钮区内容：按菜单页切换；kind 对应 ToolGlyph 轮廓 ——
    property var paletteGroups: [
        // 0：刀具 → 铣刀 / 车刀
        [
            { name: "铣刀", tools: [
                { label: "球头刀",       kind: "ball" },
                { label: "平底立铣刀",   kind: "flat" },
                { label: "圆鼻立铣刀",   kind: "bull" },
                { label: "锥度立铣刀",   kind: "taper" },
                { label: "倒角铣刀",     kind: "chamfer" },
                { label: "钻头",         kind: "drill" },
                { label: "定心钻",       kind: "spot" },
                { label: "燕尾铣刀",     kind: "dovetail" },
                { label: "T型槽铣刀",    kind: "tslot" },
                { label: "螺纹铣刀",     kind: "thread" },
                { label: "锯片铣刀",     kind: "disc" }
            ]},
            { name: "车刀", tools: [
                { label: "外圆车刀",     kind: "insert_diamond" },
                { label: "内孔车刀",     kind: "insert_square" },
                { label: "切槽刀",       kind: "insert_triangle" },
                { label: "螺纹车刀",     kind: "insert_round" }
            ]}
        ],
        // 1：探针
        [
            { name: "探针", tools: [
                { label: "球头探针",     kind: "probe_ball" }
            ]}
        ],
        // 2：刀柄
        [
            { name: "刀柄", tools: [
                { label: "参数化刀柄",   kind: "holder_param" },
                { label: "坐标化刀柄",   kind: "holder_coord" }
            ]}
        ]
    ]
    readonly property var currentGroups: paletteGroups[toolPage]

    // —— 装备树数据：把工具栏的刀具拖进「装备列表」后生成 ——
    // 每个节点是一台「刀号」装配：
    //   { id:"T1", number:1, asmId:"ASMB00001", asmDesc:"...", clampPoint:"0, 0, 188.9 mm",
    //     tool:"球头刀", toolKind:"ball", toolParams:{...}, holder:"", holderKind:"",
    //     holderParams:{...}, expanded:true }
    // 根节点 T+序号（刀号）；二级子节点「刀具」由刀具拖入生成，「刀柄」由刀柄拖入生成（可缺省）。
    property var equipNodes: []
    property int equipSeq: 0
    // 是否已完成首次加载：加载前禁止落盘，避免构造期 visible=false 触发的空写覆盖存档。
    property bool libraryLoaded: false
    property int selectedEquip: -1      // 当前选中的装配节点下标（中间面板显示该节点）
    property int hoverEquip: -1         // 拖拽悬停的装配节点下标（-1=未悬停），用于落点高亮
    property var dragTool: null         // 当前正在拖动的工具 { label, kind }，用于拖拽状态/高亮

    // 中间窗口内容页：0=装备信息表 1=装配信息（根节点）2=刀具参数 3=刀柄参数
    property int middlePage: 0
    readonly property var currentNode: (selectedEquip >= 0 && selectedEquip < equipNodes.length)
                                       ? equipNodes[selectedEquip] : null

    // 刀具默认参数：由 ToolLib 内核统一提供（C++ 端 makeDefaultToolParams）。
    // JSON 往返深拷贝：C++ 返回的嵌套 QVariantMap/QVariantList 在 QML 里是只读副本，
    // 参数面板的就地修改（toolParams.D / holderParams.sections）必须作用在普通 JS 对象上。
    function defaultToolParams(tool) {
        return JSON.parse(JSON.stringify(
            ToolLib.makeDefaultToolParams(tool.kind || "", tool.label || "")))
    }

    // 刀柄默认参数（两段：法兰 + 夹头）：由 ToolLib 内核统一提供。
    function defaultHolderParams(holder) {
        return JSON.parse(JSON.stringify(ToolLib.makeDefaultHolderParams()))
    }

    // —— 项目内持久化：装配列表写回当前项目（CamxWindow.projectToolLibrary）——
    // 结构变更 / 参数提交后调用。M0 尚无 .ccpj 读写，项目状态暂存在窗口对象里：
    // 新窗口（新项目）列表为空；同一窗口内关闭再打开刀具库不丢；不写全局 AppData。
    function persist() {
        if (!libraryLoaded)
            return
        if (ownerWindow)
            ownerWindow.projectToolLibrary = {
                assemblies: equipNodes,
                equipSeq: equipSeq
            }
    }

    // 从当前项目读取装配列表。没有项目数据（新窗口/新项目）时就是空列表，
    // 不回退到全局存档或内置示例库。
    function loadLibrary() {
        var data = (ownerWindow && ownerWindow.projectToolLibrary)
                 ? ownerWindow.projectToolLibrary : null
        // 关键：深拷贝成普通 JS 对象再使用。
        // 项目数据将来可能由 C++ / .ccpj 读写注入（QVariant 嵌套 map 是只读副本），
        // 参数面板里对 holderParams.sections / toolParams.D 的就地修改会写不回节点，
        // 表现为「加了几级刀柄，切走再切回又变回 2 级」。JSON 往返后所有嵌套对象可写。
        equipNodes = JSON.parse(JSON.stringify((data && data.assemblies) || []))
        equipSeq = (data && data.equipSeq) || 0
        selectedEquip = -1
        middlePage = 0
        libraryLoaded = true
    }

    Component.onCompleted: loadLibrary()

    function addEquipNode(tool) {
        equipSeq += 1
        var params = defaultToolParams(tool)
        var node = {
            id: "T" + equipSeq,
            number: equipSeq,
            asmId: "ASMB" + ("0000" + equipSeq).slice(-5),
            asmDesc: params.spec,
            clampPoint: "0, 0, 188.9 mm",
            tool: tool.label,
            toolKind: tool.kind,
            toolParams: params,
            holder: "",
            holderKind: "",
            holderParams: null,
            expanded: true
        }
        var arr = equipNodes.slice()
        arr.push(node)
        equipNodes = arr
        selectedEquip = arr.length - 1
        middlePage = 1          // 新刀号：中间显示「装配信息」
        // 装配新刀后，右侧 3D 窗口同步预览该刀具（新节点仅含刀具 → 只显示刀具模型）
        selectedTool = tool.label
        selectedKind = tool.kind
        showToolModel(tool.kind, params)
        persist()
    }

    // 把刀柄挂到当前选中的装配节点；没有选中节点时新建一个仅含刀柄的刀号
    function addHolder(holder) {
        var arr = equipNodes.slice()
        var params = defaultHolderParams(holder)
        if (selectedEquip >= 0 && selectedEquip < arr.length) {
            arr[selectedEquip].holder = holder.label
            arr[selectedEquip].holderKind = holder.kind
            arr[selectedEquip].holderParams = params
        }
        else {
            equipSeq += 1
            arr.push({
                id: "T" + equipSeq,
                number: equipSeq,
                asmId: "ASMB" + ("0000" + equipSeq).slice(-5),
                asmDesc: "",
                clampPoint: "0, 0, 188.9 mm",
                tool: "",
                toolKind: "",
                toolParams: null,
                holder: holder.label,
                holderKind: holder.kind,
                holderParams: params,
                expanded: true
            })
            selectedEquip = arr.length - 1
        }
        equipNodes = arr
        middlePage = 3          // 刚挂上的刀柄：中间显示「刀柄参数」
        selectedTool = holder.label
        selectedKind = holder.kind
        // 刀柄子节点被选中 → 只显示刀柄模型
        showToolModel(holder.kind, params)
        persist()
    }

    // 把工具直接装配到指定节点（拖到某个装配节点上时调用）：
    //   * 刀具 → 写入该节点的刀具槽（空则挂上、已有则替换），选中该节点并显示「刀具参数」
    //   * 刀柄 → 写入该节点的刀柄槽，选中该节点并显示「刀柄参数」
    // 节点自动展开、3D 预览刷新，并立即落盘。
    function dropOnNode(index, item) {
        if (!item || index < 0 || index >= equipNodes.length)
            return
        var isHolder = item.kind && item.kind.indexOf("holder_") === 0
        var arr = equipNodes.slice()
        var node = arr[index]
        if (isHolder) {
            node.holder = item.label
            node.holderKind = item.kind
            node.holderParams = defaultHolderParams(item)
        }
        else {
            var params = defaultToolParams(item)
            node.tool = item.label
            node.toolKind = item.kind
            node.toolParams = params
            if (node.asmDesc === "")
                node.asmDesc = params.spec
        }
        node.expanded = true
        arr[index] = node
        equipNodes = arr
        selectedEquip = index
        middlePage = isHolder ? 3 : 2
        // 落点选中了刀具/刀柄子节点 → 3D 窗口只显示对应单件模型
        var dropped = equipNodes[index]
        if (isHolder) {
            selectedTool = dropped.holder
            selectedKind = dropped.holderKind
            showToolModel(dropped.holderKind, dropped.holderParams)
        }
        else {
            selectedTool = dropped.tool
            selectedKind = dropped.toolKind
            showToolModel(dropped.toolKind, dropped.toolParams)
        }
        persist()
    }

    // 请求 3D 视口显示「刀具 + 刀柄」装配（刀柄自动平移到刀具正上方、同轴）
    function showAssembly(node) {
        if (!node)
            return
        selectedTool = (node.tool !== "" && node.holder !== "")
            ? (node.tool + " + " + node.holder)
            : (node.tool !== "" ? node.tool : node.holder)
        if (occAvailable && tool3dLoader.item && tool3dLoader.item.displayToolAssembly) {
            tool3dLoader.item.displayToolAssembly(
                node.tool !== "" ? node.toolKind : "",
                node.toolParams ? node.toolParams : ({}),
                node.holder !== "" ? node.holderKind : "",
                node.holderParams ? node.holderParams : ({}))
        }
    }

    // 点击根节点：选中该刀号并显示「装配信息」；展开子节点（刀具/刀柄）并预览装配
    function selectRoot(index) {
        if (index < 0 || index >= equipNodes.length)
            return
        selectedEquip = index
        middlePage = 1

        // 展开以显示「刀具」「刀柄」子节点
        if (!equipNodes[index].expanded) {
            var arr = equipNodes.slice()
            arr[index].expanded = true
            equipNodes = arr
        }

        // 3D 窗口预览该刀号的装配（刀具 + 刀柄，刀柄在刀具上方同轴）
        showAssembly(equipNodes[index])
    }

    // 点击「刀具」子节点：中间显示刀具参数，3D 窗口只显示刀具模型
    function selectToolNode(index) {
        if (index < 0 || index >= equipNodes.length)
            return
        selectedEquip = index
        middlePage = 2
        var node = equipNodes[index]
        if (node.tool !== "") {
            selectedTool = node.tool
            selectedKind = node.toolKind
            showToolModel(node.toolKind, node.toolParams)
        }
    }

    // 点击「刀柄」子节点：中间显示刀柄参数，3D 窗口只显示刀柄模型
    function selectHolderNode(index) {
        if (index < 0 || index >= equipNodes.length)
            return
        selectedEquip = index
        middlePage = 3
        var node = equipNodes[index]
        if (node.holder !== "") {
            selectedTool = node.holder
            selectedKind = node.holderKind
            showToolModel(node.holderKind, node.holderParams)
        }
    }

    function toggleEquip(index) {
        var arr = equipNodes.slice()
        if (index >= 0 && index < arr.length)
            arr[index].expanded = !arr[index].expanded
        equipNodes = arr
        persist()
    }

    // 装备信息表表头（width = -1 表示自适应剩余宽度）
    property var assemblyColumns: [
        { label: "ID",   width: 48 },
        { label: "名称", width: 110 },
        { label: "刀具", width: 110 },
        { label: "刀柄", width: 100 },
        { label: "直径", width: 70 },
        { label: "悬伸", width: 70 },
        { label: "描述", width: -1 },
        { label: "状态", width: 56 }
    ]
    readonly property int fixedColumnWidth: 564   // 上表固定列宽之和
    readonly property int equipListWidth: 220     // 左侧「装备列表」宽度
    readonly property int view3dWidth: 500        // 右侧「3D 窗口」宽度

    // 重新建立 3D 预览：刀具库关闭时 Loader 会卸载原生视口（见下方 tool3dLoader.active），
    // 重新打开时视口是新建的，需要按当前选中节点把模型重新显示一次。
    // 原因：窗口隐藏会让 OCCT 的 GL 上下文 / FBO 失效，若复用旧视口，重新打开后画面会停在
    // 关闭前的最后一帧，既不响应鼠标旋转，也不会在新的节点选择/参数修改时更新。
    function refreshPreview() {
        if (currentNode) {
            if (middlePage === 1)
                showAssembly(currentNode)
            else if (middlePage === 2 && currentNode.tool !== "")
                showToolModel(currentNode.toolKind, currentNode.toolParams)
            else if (middlePage === 3 && currentNode.holder !== "")
                showToolModel(currentNode.holderKind, currentNode.holderParams)
            else if (currentNode.tool !== "")
                showToolModel(currentNode.toolKind, currentNode.toolParams)
            else if (currentNode.holder !== "")
                showToolModel(currentNode.holderKind, currentNode.holderParams)
        }
        else if (selectedKind !== "") {
            showToolModel(selectedKind, previewParams(selectedKind))
        }
    }

    // 打开弹窗：首次打开时相对主窗口居中，之后保留用户拖动的位置
    function open() {
        if (!centered && ownerWindow) {
            x = Math.round(ownerWindow.x + (ownerWindow.width - width) / 2)
            y = Math.round(ownerWindow.y + (ownerWindow.height - height) / 2)
            centered = true
        }
        show()
        raise()
        requestActivate()
    }

    // Windows 11 圆角（与主窗口一致）；关闭时落盘，确保数据不随界面关闭而丢失
    onVisibleChanged: {
        if (visible)
            WindowController.applyWindowCorners(dlg)
        else
            persist()
    }

    // Esc 关闭
    Shortcut {
        sequence: StandardKey.Cancel
        context: Qt.WindowShortcut
        onActivated: dlg.close()
    }

    // —— 窗口内容 ——
    Rectangle {
        id: frame
        anchors.fill: parent
        color: "#f2f3f5"
        border.color: "#9aa0a8"
        border.width: 1

        // ================= 标题栏 + 菜单栏 =================
        Rectangle {
            id: headerBlock
            anchors.top: parent.top
            anchors.left: parent.left
            anchors.right: parent.right
            height: 72
            color: "#ffffff"

            Rectangle {
                anchors.bottom: parent.bottom
                anchors.left: parent.left
                anchors.right: parent.right
                height: 1
                color: dlg.lineColor
            }

            // 标题行（整行可拖动窗口）
            Item {
                id: titleRow
                anchors.top: parent.top
                anchors.left: parent.left
                anchors.right: parent.right
                height: 44

                MouseArea {
                    id: titleDrag
                    anchors.fill: parent
                    acceptedButtons: Qt.LeftButton

                    property bool dragging: false
                    property real pressX: 0
                    property real pressY: 0

                    onPressed: (mouse) => {
                        dragging = false
                        pressX = mouse.x
                        pressY = mouse.y
                    }
                    onPositionChanged: (mouse) => {
                        if (dragging) return
                        if (Math.abs(mouse.x - pressX) + Math.abs(mouse.y - pressY) > 6) {
                            dragging = true
                            WindowController.startSystemMove(dlg)
                        }
                    }
                    onReleased: dragging = false
                    onCanceled: dragging = false
                }

                Row {
                    anchors.left: parent.left
                    anchors.leftMargin: 14
                    anchors.verticalCenter: parent.verticalCenter
                    spacing: 8

                    ToolIcon {
                        name: "toollib"
                        size: 20
                        color: dlg.accentBlue
                    }
                    Text {
                        text: Lang.t("刀具库")
                        color: "#1f2329"
                        font.pixelSize: 15
                        font.bold: true
                        font.family: Theme.fontFamily
                    }
                }

                // 窗口控制按钮（最小化 / 关闭）
                Row {
                    anchors.right: parent.right
                    anchors.top: parent.top
                    height: 40

                    WindowButton {
                        type: "min"
                        onClicked: WindowController.minimize(dlg)
                    }
                    WindowButton {
                        type: "close"
                        onClicked: dlg.close()
                    }
                }
            }

            // 菜单栏：刀具 / 探针 / 刀柄 / 配置 / 选项
            Row {
                anchors.left: parent.left
                anchors.leftMargin: 8
                anchors.top: titleRow.bottom
                height: 28
                spacing: 2

                Repeater {
                    model: dlg.menuItems

                    Item {
                        width: menuLabel.implicitWidth + 26
                        height: 28
                        readonly property bool active: modelData.page === dlg.toolPage

                        Rectangle {
                            anchors.fill: parent
                            radius: 3
                            color: parent.active ? "#eef4fd"
                                                   : (menuMouse.containsMouse ? "#f2f4f7" : "transparent")
                        }

                        Text {
                            id: menuLabel
                            anchors.centerIn: parent
                            text: Lang.t(modelData.text)
                            color: parent.active ? dlg.accentBlue
                                                 : (menuMouse.containsMouse ? "#1f2329" : "#4b5563")
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                        }

                        Rectangle {
                            anchors.bottom: parent.bottom
                            anchors.horizontalCenter: parent.horizontalCenter
                            width: parent.active ? parent.width - 12 : 0
                            height: 2
                            radius: 1
                            color: dlg.accentBlue
                        }

                        MouseArea {
                            id: menuMouse
                            anchors.fill: parent
                            hoverEnabled: true
                            cursorShape: Qt.PointingHandCursor
                            onClicked: {
                                if (modelData.page >= 0)
                                    dlg.toolPage = modelData.page
                                else
                                    console.log(modelData.text + "菜单（待接入）")
                            }
                        }
                    }
                }
            }
        }

        // ================= 工具按钮区（按菜单页切换） =================
        Rectangle {
            id: toolbar
            anchors.top: headerBlock.bottom
            anchors.left: parent.left
            anchors.right: parent.right
            height: 96
            color: "#f8f9fa"
            clip: true

            Rectangle {
                anchors.bottom: parent.bottom
                anchors.left: parent.left
                anchors.right: parent.right
                height: 1
                color: dlg.lineColor
            }

            Row {
                anchors.left: parent.left
                anchors.leftMargin: 10
                anchors.top: parent.top
                anchors.topMargin: 4
                spacing: 10

                Repeater {
                    model: dlg.currentGroups

                    // 一组按钮：[分类标签 + 按钮排] + 组间分割线
                    Row {
                        spacing: 10

                        Column {
                            spacing: 2

                            Item {
                                width: toolsRow.width
                                height: 16

                                Text {
                                    anchors.right: parent.right
                                    anchors.rightMargin: 2
                                    text: Lang.t(modelData.name)
                                    color: "#4b5563"
                                    font.pixelSize: 12
                                    font.bold: true
                                    font.family: Theme.fontFamily
                                }
                            }

                            Row {
                                id: toolsRow
                                spacing: 2

                                Repeater {
                                    model: modelData.tools

                                    Rectangle {
                                        id: toolBtn
                                        width: Math.max(46, toolCaption.implicitWidth + 12)
                                        height: 64
                                        radius: 4
                                        readonly property bool selected: dlg.selectedTool === modelData.label
                                        color: selected ? "#dce8fa"
                                                       : (toolMouse.containsMouse ? "#e9ecef" : "transparent")
                                        border.color: selected ? dlg.accentBlue : "transparent"
                                        border.width: selected ? 1 : 0

                                        // 拖拽源：左键按住拖动，把该工具拖到「装备列表」生成装配节点
                                        Drag.dragType: Drag.Automatic
                                        Drag.hotSpot.x: toolBtn.width / 2
                                        Drag.hotSpot.y: toolBtn.height / 2
                                        Drag.mimeData: { "application/x-camx-tool": JSON.stringify(modelData) }
                                        Drag.supportedActions: Qt.CopyAction
                                        Drag.onDragStarted: dlg.dragTool = modelData
                                        Drag.onDragFinished: {
                                            dlg.dragTool = null
                                            dlg.hoverEquip = -1
                                            toolMouse.moved = false
                                        }

                                        Column {
                                            anchors.centerIn: parent
                                            spacing: 2

                                            ToolGlyph {
                                                width: 26
                                                height: 40
                                                x: (toolBtn.width - width) / 2
                                                kind: modelData.kind
                                            }

                                            Text {
                                                id: toolCaption
                                                width: toolBtn.width
                                                text: Lang.t(modelData.label)
                                                horizontalAlignment: Text.AlignHCenter
                                                color: toolBtn.selected ? dlg.accentBlue : "#4b5563"
                                                font.pixelSize: 10
                                                font.family: Theme.fontFamily
                                            }
                                        }

                                        ToolTip.visible: toolMouse.containsMouse && !toolMouse.moved
                                        ToolTip.text: Lang.t(modelData.label)
                                        ToolTip.delay: 400

                                        MouseArea {
                                            id: toolMouse
                                            anchors.fill: parent
                                            hoverEnabled: true
                                            cursorShape: Qt.PointingHandCursor
                                            property bool moved: false
                                            property real pressX: 0
                                            property real pressY: 0
                                            onPressed: (mouse) => {
                                                moved = false
                                                pressX = mouse.x
                                                pressY = mouse.y
                                            }
                                            onPositionChanged: (mouse) => {
                                                if (!moved && Math.abs(mouse.x - pressX) + Math.abs(mouse.y - pressY) > 8) {
                                                    moved = true
                                                    toolBtn.Drag.active = true
                                                }
                                            }
                                            onClicked: {
                                                dlg.selectedTool = modelData.label
                                                dlg.selectedKind = modelData.kind
                                                // 按钮区预览：显示该类型单件模型（有对应节点参数时沿用其尺寸；
                                                // 无对应节点则退回该类型默认参数，保证球头 R=D/2、牛鼻 R=2 的预览正确）
                                                dlg.showToolModel(modelData.kind, dlg.previewParams(modelData.kind))
                                            }
                                        }
                                    }
                                }
                            }
                        }

                        // 组间分割线（最后一组不画）
                        Rectangle {
                            width: index < dlg.currentGroups.length - 1 ? 1 : 0
                            height: 70
                            color: dlg.lineColor
                        }
                    }
                }
            }
        }

        // ================= 底部按钮 =================
        Rectangle {
            id: footer
            anchors.bottom: parent.bottom
            anchors.left: parent.left
            anchors.right: parent.right
            height: 56
            color: "#ffffff"

            Rectangle {
                anchors.top: parent.top
                anchors.left: parent.left
                anchors.right: parent.right
                height: 1
                color: dlg.lineColor
            }

            DialogButton {
                anchors.horizontalCenter: parent.horizontalCenter
                anchors.verticalCenter: parent.verticalCenter
                width: 160
                text: Lang.t("进入全局刀具库")
                onClicked: console.log("进入全局刀具库（待接入）")
            }

            Row {
                anchors.right: parent.right
                anchors.rightMargin: 14
                anchors.verticalCenter: parent.verticalCenter
                spacing: 10

                DialogButton {
                    width: 96
                    text: Lang.t("确定")
                    primary: true
                    onClicked: {
                        dlg.persist()
                        dlg.close()
                    }
                }
                DialogButton {
                    width: 96
                    text: Lang.t("取消")
                    onClicked: dlg.close()
                }
            }
        }

        // ================= 主体：左「装备列表」/ 中「装备信息表」/ 右「3D 窗口」=================
        Item {
            id: body
            anchors.top: toolbar.bottom
            anchors.left: parent.left
            anchors.right: parent.right
            anchors.bottom: footer.top

            // —— 左：装备列表（可勾选/排序的装备项，数据接入后替换为 ListView）——
            Column {
                id: equipListPanel
                anchors.left: parent.left
                anchors.leftMargin: 12
                anchors.top: parent.top
                anchors.topMargin: 10
                anchors.bottom: parent.bottom
                anchors.bottomMargin: 12
                width: dlg.equipListWidth

                Text {
                    height: 22
                    text: Lang.t("装备列表")
                    color: dlg.textColor
                    font.pixelSize: 12
                    font.bold: true
                    font.family: Theme.fontFamily
                    verticalAlignment: Text.AlignVCenter
                }

                Rectangle {
                    id: equipListBox
                    width: parent.width
                    height: parent.height - 22
                    color: "#ffffff"
                    border.color: (equipDrop.containsDrag || dlg.hoverEquip >= 0) ? dlg.accentBlue : "#d3d7dc"
                    border.width: (equipDrop.containsDrag || dlg.hoverEquip >= 0) ? 2 : 1
                    radius: 3
                    clip: true

                    // 装备树：根节点 T+序号（刀号），二级子节点「刀具」「刀柄」
                    Flickable {
                        id: equipFlick
                        anchors.fill: parent
                        contentWidth: width
                        contentHeight: treeColumn.height
                        clip: true
                        interactive: true
                        z: 1            // 高于下方整框 DropArea，节点自己的 DropArea 优先接管拖放

                        Column {
                            id: treeColumn
                            width: equipFlick.width

                            Repeater {
                                model: dlg.equipNodes

                                Item {
                                    id: equipNodeItem
                                    width: equipListBox.width
                                    height: equipNodeColumn.height

                                    Column {
                                        id: equipNodeColumn
                                        width: parent.width

                                    // —— 根节点：T+序号（刀号）——
                                    Item {
                                        width: parent.width
                                        height: 28

                                        Rectangle {
                                            anchors.fill: parent
                                            color: (index === dlg.hoverEquip || (index === dlg.selectedEquip && dlg.middlePage === 1)) ? "#cfe0f8"
                                                 : (index === dlg.selectedEquip ? "#dce8fa"
                                                 : (rootRowMouse.containsMouse ? "#f2f4f7" : "transparent"))
                                        }

                                        Row {
                                            anchors.left: parent.left
                                            anchors.leftMargin: 6
                                            anchors.verticalCenter: parent.verticalCenter
                                            spacing: 4

                                            Text {
                                                id: caretText
                                                width: 14
                                                text: modelData.expanded ? "▾" : "▸"
                                                color: dlg.textMuted
                                                font.pixelSize: 10
                                                font.family: Theme.fontFamily
                                            }
                                            Text {
                                                text: modelData.id
                                                color: dlg.textColor
                                                font.pixelSize: 12
                                                font.bold: true
                                                font.family: Theme.fontFamily
                                            }
                                            Text {
                                                text: Lang.t("刀号")
                                                color: dlg.textMuted
                                                font.pixelSize: 11
                                                font.family: Theme.fontFamily
                                            }
                                        }

                                        MouseArea {
                                            id: rootRowMouse
                                            anchors.fill: parent
                                            hoverEnabled: true
                                            cursorShape: Qt.PointingHandCursor
                                            onClicked: dlg.selectRoot(index)   // 根节点 → 中间显示「装配信息」
                                        }

                                        // 折叠三角单独响应：只切换展开，不改变中间内容
                                        MouseArea {
                                            width: 20
                                            height: parent.height
                                            anchors.left: parent.left
                                            cursorShape: Qt.PointingHandCursor
                                            onClicked: dlg.toggleEquip(index)
                                        }
                                    }

                                    // —— 二级子节点：刀具（由刀具拖入生成）——
                                    Item {
                                        width: parent.width
                                        height: 24
                                        visible: modelData.expanded && modelData.tool !== ""
                                        z: 1

                                        Rectangle {
                                            anchors.fill: parent
                                            color: (index === dlg.hoverEquip) ? "#e8f1fd"
                                                 : (index === dlg.selectedEquip && dlg.middlePage === 2) ? "#dce8fa"
                                                 : (toolRowMouse.containsMouse ? "#f6f7f9" : "transparent")
                                        }

                                        Row {
                                            anchors.left: parent.left
                                            anchors.leftMargin: 26
                                            anchors.verticalCenter: parent.verticalCenter
                                            spacing: 6

                                            Text {
                                                width: 30
                                                text: Lang.t("刀具")
                                                color: dlg.textMuted
                                                font.pixelSize: 11
                                                font.family: Theme.fontFamily
                                            }
                                            Text {
                                                text: Lang.t(modelData.tool)
                                                color: dlg.textColor
                                                font.pixelSize: 11
                                                font.family: Theme.fontFamily
                                            }
                                        }

                                        MouseArea {
                                            id: toolRowMouse
                                            anchors.fill: parent
                                            hoverEnabled: true
                                            cursorShape: Qt.PointingHandCursor
                                            onClicked: dlg.selectToolNode(index)   // → 中间显示「刀具参数」
                                        }
                                    }

                                    // —— 二级子节点：刀柄（由刀柄拖入生成）——
                                    Item {
                                        width: parent.width
                                        height: 24
                                        visible: modelData.expanded && modelData.holder !== ""
                                        z: 1

                                        Rectangle {
                                            anchors.fill: parent
                                            color: (index === dlg.hoverEquip) ? "#e8f1fd"
                                                 : (index === dlg.selectedEquip && dlg.middlePage === 3) ? "#dce8fa"
                                                 : (holderRowMouse.containsMouse ? "#f6f7f9" : "transparent")
                                        }

                                        Row {
                                            anchors.left: parent.left
                                            anchors.leftMargin: 26
                                            anchors.verticalCenter: parent.verticalCenter
                                            spacing: 6

                                            Text {
                                                width: 30
                                                text: Lang.t("刀柄")
                                                color: dlg.textMuted
                                                font.pixelSize: 11
                                                font.family: Theme.fontFamily
                                            }
                                            Text {
                                                text: Lang.t(modelData.holder)
                                                color: dlg.textColor
                                                font.pixelSize: 11
                                                font.family: Theme.fontFamily
                                            }
                                        }

                                        MouseArea {
                                            id: holderRowMouse
                                            anchors.fill: parent
                                            hoverEnabled: true
                                            cursorShape: Qt.PointingHandCursor
                                            onClicked: dlg.selectHolderNode(index)  // → 中间显示「刀柄参数」
                                        }
                                    }
                                    }

                                    // 拖拽悬停高亮：整个装配节点（根 + 子节点）描边
                                    Rectangle {
                                        anchors.fill: parent
                                        z: 5
                                        visible: dlg.hoverEquip === index
                                        color: "transparent"
                                        border.color: dlg.accentBlue
                                        border.width: 1
                                    }

                                    // 拖放目标：把工具拖到该装配节点上 → 直接装配进本节点
                                    // （刀具挂该节点的刀具槽，刀柄挂刀柄槽；与空白处的「新建节点」区分）
                                    DropArea {
                                        anchors.fill: parent
                                        z: 6
                                        keys: ["application/x-camx-tool"]
                                        onEntered: {
                                            dlg.hoverEquip = index
                                        }
                                        onExited: {
                                            if (dlg.hoverEquip === index)
                                                dlg.hoverEquip = -1
                                        }
                                        onDropped: (drop) => {
                                            var item = JSON.parse(drop.getDataAsString("application/x-camx-tool"))
                                            drop.accept(Qt.CopyAction)
                                            // 先结束拖放事件、下一轮事件循环再改模型：
                                            // 在 onDropped 内同步重建 Repeater 会重入拖放派发，
                                            // 导致同一拖放被投递到其它节点（串改装配数据）。
                                            Qt.callLater(dlg.dropOnNode, index, item)
                                        }
                                    }
                                }
                            }
                        }
                    }

                    // 空态提示
                    Text {
                        visible: dlg.equipNodes.length === 0
                        anchors.centerIn: parent
                        text: Lang.t("拖入刀具或刀柄到此处")
                        color: "#a0a6ae"
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                    }

                    // 拖放目标（列表空白处）：刀具 → 新建 T+序号 装配节点；刀柄 → 挂到当前选中的装配节点。
                    // 悬停/落在某个装配节点上时由该节点自己的 DropArea 接管（见上方 Repeater delegate）。
                    DropArea {
                        id: equipDrop
                        anchors.fill: parent
                        z: 0
                        keys: ["application/x-camx-tool"]
                        onDropped: (drop) => {
                            var item = JSON.parse(drop.getDataAsString("application/x-camx-tool"))
                            drop.accept(Qt.CopyAction)
                            // 延迟到下一轮事件循环再改模型（原因见节点 DropArea 注释）
                            Qt.callLater(function() {
                                if (item.kind && item.kind.indexOf("holder_") === 0)
                                    dlg.addHolder(item)
                                else
                                    dlg.addEquipNode(item)
                            })
                        }
                    }
                }
            }

            // —— 中：装备信息表 / 装配信息 / 刀具参数 / 刀柄参数（按树节点点击切换）——
            Column {
                id: infoTablePanel
                anchors.left: equipListPanel.right
                anchors.leftMargin: 12
                anchors.right: view3dPanel.left
                anchors.rightMargin: 12
                anchors.top: parent.top
                anchors.topMargin: 10
                anchors.bottom: parent.bottom
                anchors.bottomMargin: 12

                Text {
                    height: 22
                    text: dlg.middlePage === 1 ? Lang.t("装配信息")
                        : dlg.middlePage === 2 ? Lang.t("刀具参数")
                        : dlg.middlePage === 3 ? Lang.t("刀柄参数") : Lang.t("装备信息表")
                    color: dlg.textColor
                    font.pixelSize: 12
                    font.bold: true
                    font.family: Theme.fontFamily
                    verticalAlignment: Text.AlignVCenter
                }

                Item {
                    id: middleStack
                    width: parent.width
                    height: parent.height - 22
                    clip: true

                    // 0：装备信息表（未选中节点时的默认页）
                    Rectangle {
                        anchors.fill: parent
                        visible: dlg.middlePage === 0
                        color: "#ffffff"
                        border.color: "#d3d7dc"
                        border.width: 1
                        radius: 3
                        clip: true

                        // 表头
                        Row {
                            id: tableHeader
                            anchors.top: parent.top
                            anchors.left: parent.left
                            anchors.right: parent.right
                            height: 32

                            Repeater {
                                model: dlg.assemblyColumns

                                Item {
                                    width: modelData.width > 0
                                           ? modelData.width
                                           : Math.max(80, tableHeader.width - dlg.fixedColumnWidth)
                                    height: tableHeader.height

                                    Text {
                                        anchors.left: parent.left
                                        anchors.leftMargin: 8
                                        anchors.verticalCenter: parent.verticalCenter
                                        text: Lang.t(modelData.label)
                                        color: "#4b5563"
                                        font.pixelSize: 12
                                        font.family: Theme.fontFamily
                                    }
                                    Rectangle {
                                        width: 1
                                        anchors.right: parent.right
                                        anchors.top: parent.top
                                        anchors.bottom: parent.bottom
                                        color: "#eceff2"
                                    }
                                }
                            }
                        }

                        Rectangle {
                            anchors.top: tableHeader.bottom
                            anchors.left: parent.left
                            anchors.right: parent.right
                            height: 1
                            color: dlg.lineColor
                        }

                        // 空列表区（数据接入后替换为 ListView / TableView）
                        Text {
                            anchors.centerIn: parent
                            text: Lang.t("暂无装备信息")
                            color: "#a0a6ae"
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                        }
                    }

                    // 1：装配信息（点击根节点 T+刀号）
                    AssemblyInfoPanel {
                        anchors.fill: parent
                        visible: dlg.middlePage === 1
                        node: dlg.currentNode
                    }

                    // 2：刀具参数（点击「刀具」子节点；探针节点改用下方的 ProbeParamsPanel）
                    ToolParamsPanel {
                        anchors.fill: parent
                        visible: dlg.middlePage === 2 && !dlg.isProbeNode
                        params: dlg.currentNode ? dlg.currentNode.toolParams : null
                        toolKind: dlg.currentNode ? dlg.currentNode.toolKind : ""
                        onCommitted: {
                            if (dlg.currentNode)
                                dlg.showToolModel(dlg.currentNode.toolKind,
                                                  dlg.currentNode.toolParams)
                            dlg.persist()
                        }
                    }

                    // 2：探针参数（球头探针 / 雷尼绍探头）：型号 / 刃部 / 非刃部 / 测量速度
                    ProbeParamsPanel {
                        anchors.fill: parent
                        visible: dlg.middlePage === 2 && dlg.isProbeNode
                        params: dlg.currentNode ? dlg.currentNode.toolParams : null
                        onCommitted: {
                            if (dlg.currentNode)
                                dlg.showToolModel(dlg.currentNode.toolKind,
                                                  dlg.currentNode.toolParams)
                            dlg.persist()
                        }
                    }

                    // 3：刀柄参数（点击「刀柄」子节点）
                    HolderParamsPanel {
                        anchors.fill: parent
                        visible: dlg.middlePage === 3
                        params: dlg.currentNode ? dlg.currentNode.holderParams : null
                        // 段参数增删/编辑后：2D 图纸自动重绘（面板内部），3D 窗口只刷新刀柄模型并落盘
                        onSectionsChanged: {
                            if (dlg.currentNode) {
                                dlg.selectedTool = dlg.currentNode.holder
                                dlg.selectedKind = dlg.currentNode.holderKind
                                dlg.showToolModel(dlg.currentNode.holderKind,
                                                  dlg.currentNode.holderParams)
                            }
                            dlg.persist()
                        }
                    }
                }
            }

            // —— 右：3D 窗口（深色画布，待接入 Graphics 模块后替换为真实渲染）——
            Column {
                id: view3dPanel
                anchors.right: parent.right
                anchors.rightMargin: 12
                anchors.top: parent.top
                anchors.topMargin: 10
                anchors.bottom: parent.bottom
                anchors.bottomMargin: 12
                width: dlg.view3dWidth

                Text {
                    height: 22
                    text: Lang.t("3D 窗口")
                    color: dlg.textColor
                    font.pixelSize: 12
                    font.bold: true
                    font.family: Theme.fontFamily
                    verticalAlignment: Text.AlignVCenter
                }

                Rectangle {
                    width: parent.width
                    height: parent.height - 22
                    color: "#3a3d42"
                    radius: 3
                    clip: true

                    // 3D 预览：OCCT 可用时嵌入原生 AIS 视口（显示程序化生成的刀具回转体），
                    // 否则退回 2D 轮廓占位。occAvailable 由 main.cpp 注入。
                    // active 跟随窗口可见性：关闭弹窗时卸载（销毁 FBO 视口），再次打开时重建。
                    // 隐藏再显示的旧视口会沿用失效的 GL 上下文/FBO，表现为画面冻结、不能旋转、
                    // 切换节点也不更新；重建视口后由 onLoaded 调 refreshPreview() 恢复模型。
                    Loader {
                        id: tool3dLoader
                        anchors.fill: parent
                        active: dlg.visible
                        sourceComponent: occAvailable ? occToolViewport : toolGlyphPlaceholder
                        onLoaded: dlg.refreshPreview()
                    }

                    // 底部名称（叠加在 3D 视口之上）
                    Text {
                        anchors.horizontalCenter: parent.horizontalCenter
                        anchors.bottom: parent.bottom
                        anchors.bottomMargin: 12
                        text: dlg.selectedTool !== "" ? Lang.t(dlg.selectedTool) : Lang.t("请选择刀具或刀柄以预览装配")
                        color: dlg.selectedTool !== "" ? "#cfd4da" : "#8f959d"
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                    }
                }
            }
        }
    }

    // —— 3D 预览组件（按 OCCT 可用性经 Loader 二选一）——
    // OCCT 原生 AIS 视口（复用 OccViewport.qml，与主视口一致）；仅在 occAvailable 时实例化，
    // 避免无 OCCT 构建下解析 CAMX.Graphics 模块失败。
    Component {
        id: occToolViewport
        OccViewport { anchors.fill: parent; previewMode: true }
    }

    // 无 OCCT 时的 2D 轮廓占位
    Component {
        id: toolGlyphPlaceholder
        Item {
            ToolGlyph {
                anchors.horizontalCenter: parent.horizontalCenter
                anchors.verticalCenter: parent.verticalCenter
                anchors.verticalCenterOffset: -20
                width: 120
                height: 180
                visible: dlg.selectedKind !== ""
                kind: dlg.selectedKind !== "" ? dlg.selectedKind : "flat"
            }
        }
    }

    // —— 四周缩放把手（无边框窗口手动提供边缘拖拽缩放）——
    WindowResizeHandle { target: dlg; edges: 2;  cursorShape: Qt.SizeVerCursor;  anchors.top: parent.top;       anchors.left: parent.left;   anchors.right: parent.right;  height: 5; z: 100 }
    WindowResizeHandle { target: dlg; edges: 8;  cursorShape: Qt.SizeVerCursor;  anchors.bottom: parent.bottom; anchors.left: parent.left;   anchors.right: parent.right;  height: 5; z: 100 }
    WindowResizeHandle { target: dlg; edges: 1;  cursorShape: Qt.SizeHorCursor;  anchors.left: parent.left;     anchors.top: parent.top;      anchors.bottom: parent.bottom; width: 5;  z: 100 }
    WindowResizeHandle { target: dlg; edges: 4;  cursorShape: Qt.SizeHorCursor;  anchors.right: parent.right;   anchors.top: parent.top;      anchors.bottom: parent.bottom; width: 5;  z: 100 }
    WindowResizeHandle { target: dlg; edges: 3;  cursorShape: Qt.SizeFDiagCursor; anchors.top: parent.top;       anchors.left: parent.left;   width: 8; height: 8; z: 101 }
    WindowResizeHandle { target: dlg; edges: 6;  cursorShape: Qt.SizeBDiagCursor; anchors.top: parent.top;       anchors.right: parent.right;  width: 8; height: 8; z: 101 }
    WindowResizeHandle { target: dlg; edges: 9;  cursorShape: Qt.SizeBDiagCursor; anchors.bottom: parent.bottom; anchors.left: parent.left;   width: 8; height: 8; z: 101 }
    WindowResizeHandle { target: dlg; edges: 12; cursorShape: Qt.SizeFDiagCursor; anchors.bottom: parent.bottom; anchors.right: parent.right;  width: 8; height: 8; z: 101 }
}
