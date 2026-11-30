import QtQuick
import QtQuick.Controls
import QtQuick.Window
import CAMX.Theme 1.0

// 刀具库弹窗（独立无边框浮动窗口）：
//   标题栏 → 菜单栏（刀具/探针/刀柄/配置/选项，前三个切换下方按钮区）
//   → 工具按钮区 → 左「装备列表」 / 中「装备信息表」 / 右「3D 窗口」→ 底部按钮
// 由 CamxWindow 以 ownerWindow / transientParent 绑定主窗口，首次打开时在主窗口中央弹出。
// M0 阶段仅界面与轻量交互：点击工具按钮在右侧 3D 窗口中预览对应轮廓。
// 真正的装备数据、装配与全局刀具库由 ToolLib 模块接入后再绑定。
Window {
    id: dlg
    title: "刀具库"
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
                { label: "球头探针",     kind: "probe_ball" },
                { label: "雷尼绍探头",   kind: "renishaw" }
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
    property int selectedEquip: -1      // 当前选中的装配节点下标（刀柄拖入时挂载到这里）
    property var dragTool: null         // 当前正在拖动的工具 { label, kind }，用于拖拽状态/高亮

    // 中间窗口内容页：0=装备信息表 1=装配信息（根节点）2=刀具参数 3=刀柄参数
    property int middlePage: 0
    readonly property var currentNode: (selectedEquip >= 0 && selectedEquip < equipNodes.length)
                                       ? equipNodes[selectedEquip] : null

    // 刀具默认参数（M0：按刀具类型给出一组示意参数，后续由 ToolLib 模块接管）
    function defaultToolParams(tool) {
        var kind = tool.kind || ""
        var isBall = kind === "ball"
        return {
            id: kind.toUpperCase() + "001",
            name: tool.label,
            spec: "D10*R" + (isBall ? 5 : 0) + "*0°*30*D0*100L*4F",
            desc: kind.toUpperCase(),
            D: 10,
            R: isBall ? 5 : 0,
            LC: 30,
            B: 0,
            flutes: 4,
            mode: 0,
            LT: 100,
            DB: 0,
            feed: 0,
            speed: 0
        }
    }

    // 刀柄默认参数（两段：法兰 + 夹头）
    function defaultHolderParams(holder) {
        return {
            id: "HSEC001",
            name: "",
            spec: "",
            desc: "",
            custom: false,
            sections: [
                { D: 15, L: 6,  B: 0, R: 0 },
                { D: 25, L: 20, B: 3, R: 2 }
            ]
        }
    }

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
        // 装配新刀后，右侧 3D 窗口同步预览该刀具
        selectedTool = tool.label
        selectedKind = tool.kind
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
    }

    // 点击根节点：选中该刀号并显示「装配信息」
    function selectRoot(index) {
        if (index < 0 || index >= equipNodes.length)
            return
        selectedEquip = index
        middlePage = 1
        // 3D 窗口预览该刀号的刀具（未装刀时退回刀柄）
        var node = equipNodes[index]
        selectedTool = node.tool !== "" ? node.tool : node.holder
        selectedKind = node.tool !== "" ? node.toolKind : node.holderKind
    }

    // 点击「刀具」子节点：中间显示刀具参数
    function selectToolNode(index) {
        if (index < 0 || index >= equipNodes.length)
            return
        selectedEquip = index
        middlePage = 2
        var node = equipNodes[index]
        if (node.tool !== "") {
            selectedTool = node.tool
            selectedKind = node.toolKind
        }
    }

    // 点击「刀柄」子节点：中间显示刀柄参数
    function selectHolderNode(index) {
        if (index < 0 || index >= equipNodes.length)
            return
        selectedEquip = index
        middlePage = 3
        var node = equipNodes[index]
        if (node.holder !== "") {
            selectedTool = node.holder
            selectedKind = node.holderKind
        }
    }

    function toggleEquip(index) {
        var arr = equipNodes.slice()
        if (index >= 0 && index < arr.length)
            arr[index].expanded = !arr[index].expanded
        equipNodes = arr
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
    readonly property int view3dWidth: 420        // 右侧「3D 窗口」宽度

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

    // Windows 11 圆角（与主窗口一致）
    onVisibleChanged: if (visible) WindowController.applyWindowCorners(dlg)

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
                        text: "刀具库"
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
                            text: modelData.text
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
                                    text: modelData.name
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
                                        Drag.onDragFinished: { dlg.dragTool = null; toolMouse.moved = false }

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
                                                text: modelData.label
                                                horizontalAlignment: Text.AlignHCenter
                                                color: toolBtn.selected ? dlg.accentBlue : "#4b5563"
                                                font.pixelSize: 10
                                                font.family: Theme.fontFamily
                                            }
                                        }

                                        ToolTip.visible: toolMouse.containsMouse && !toolMouse.moved
                                        ToolTip.text: modelData.label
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
                text: "进入全局刀具库"
                onClicked: console.log("进入全局刀具库（待接入）")
            }

            Row {
                anchors.right: parent.right
                anchors.rightMargin: 14
                anchors.verticalCenter: parent.verticalCenter
                spacing: 10

                DialogButton {
                    width: 96
                    text: "确定"
                    primary: true
                    onClicked: {
                        console.log("刀具库 · 确定")
                        dlg.close()
                    }
                }
                DialogButton {
                    width: 96
                    text: "取消"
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
                    text: "装备列表"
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
                    border.color: equipDrop.containsDrag ? dlg.accentBlue : "#d3d7dc"
                    border.width: equipDrop.containsDrag ? 2 : 1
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

                        Column {
                            id: treeColumn
                            width: equipFlick.width

                            Repeater {
                                model: dlg.equipNodes

                                Column {
                                    width: equipListBox.width

                                    // —— 根节点：T+序号（刀号）——
                                    Item {
                                        width: parent.width
                                        height: 28

                                        Rectangle {
                                            anchors.fill: parent
                                            color: (index === dlg.selectedEquip && dlg.middlePage === 1) ? "#cfe0f8"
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
                                                text: "刀号"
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
                                            color: (index === dlg.selectedEquip && dlg.middlePage === 2) ? "#dce8fa"
                                                 : (toolRowMouse.containsMouse ? "#f6f7f9" : "transparent")
                                        }

                                        Row {
                                            anchors.left: parent.left
                                            anchors.leftMargin: 26
                                            anchors.verticalCenter: parent.verticalCenter
                                            spacing: 6

                                            Text {
                                                width: 30
                                                text: "刀具"
                                                color: dlg.textMuted
                                                font.pixelSize: 11
                                                font.family: Theme.fontFamily
                                            }
                                            Text {
                                                text: modelData.tool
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
                                            color: (index === dlg.selectedEquip && dlg.middlePage === 3) ? "#dce8fa"
                                                 : (holderRowMouse.containsMouse ? "#f6f7f9" : "transparent")
                                        }

                                        Row {
                                            anchors.left: parent.left
                                            anchors.leftMargin: 26
                                            anchors.verticalCenter: parent.verticalCenter
                                            spacing: 6

                                            Text {
                                                width: 30
                                                text: "刀柄"
                                                color: dlg.textMuted
                                                font.pixelSize: 11
                                                font.family: Theme.fontFamily
                                            }
                                            Text {
                                                text: modelData.holder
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
                            }
                        }
                    }

                    // 空态提示
                    Text {
                        visible: dlg.equipNodes.length === 0
                        anchors.centerIn: parent
                        text: "拖入刀具或刀柄到此处"
                        color: "#a0a6ae"
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                    }

                    // 拖放目标：刀具 → 新建 T+序号 装配节点；刀柄 → 挂到当前选中的装配节点
                    DropArea {
                        id: equipDrop
                        anchors.fill: parent
                        z: 2
                        keys: ["application/x-camx-tool"]
                        onDropped: (drop) => {
                            var item = JSON.parse(drop.getDataAsString("application/x-camx-tool"))
                            if (item.kind && item.kind.indexOf("holder_") === 0)
                                dlg.addHolder(item)
                            else
                                dlg.addEquipNode(item)
                            drop.accept(Qt.CopyAction)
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
                    text: dlg.middlePage === 1 ? "装配信息"
                        : dlg.middlePage === 2 ? "刀具参数"
                        : dlg.middlePage === 3 ? "刀柄参数" : "装备信息表"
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
                                        text: modelData.label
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
                            text: "暂无装备信息"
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

                    // 2：刀具参数（点击「刀具」子节点）
                    ToolParamsPanel {
                        anchors.fill: parent
                        visible: dlg.middlePage === 2
                        params: dlg.currentNode ? dlg.currentNode.toolParams : null
                    }

                    // 3：刀柄参数（点击「刀柄」子节点）
                    HolderParamsPanel {
                        anchors.fill: parent
                        visible: dlg.middlePage === 3
                        params: dlg.currentNode ? dlg.currentNode.holderParams : null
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
                    text: "3D 窗口"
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

                    // 选中刀具的示意轮廓（真的 3D 装配渲染接入前的占位）
                    ToolGlyph {
                        anchors.horizontalCenter: parent.horizontalCenter
                        anchors.verticalCenter: parent.verticalCenter
                        anchors.verticalCenterOffset: -20
                        width: 120
                        height: 180
                        visible: dlg.selectedKind !== ""
                        kind: dlg.selectedKind !== "" ? dlg.selectedKind : "flat"
                    }

                    Text {
                        anchors.horizontalCenter: parent.horizontalCenter
                        anchors.bottom: parent.bottom
                        anchors.bottomMargin: 12
                        text: dlg.selectedTool !== "" ? dlg.selectedTool : "请选择刀具或刀柄以预览装配"
                        color: dlg.selectedTool !== "" ? "#cfd4da" : "#8f959d"
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                    }
                }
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
