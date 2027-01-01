import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 左侧项目树：透明底板悬浮在 3D 视口之上，分「模型」「操作」两个标签页。
//   · 模型：列出已导入的模型（每个文件一个节点，可点眼睛切换显示/隐藏、点击选中）。
//   · 操作：只显示当前 ribbon 标签页对应模块的全部树形根节点（如 CAM：刀具 / 几何体 / 加工程序）；几何体与工序/刀路（含 APT 刀路）挂在「几何体」「加工程序」根节点下。
// 右上角「« / »」按钮折叠/展开面板；右缘可拖拽改变展开宽度。
Rectangle {
    id: panel
    color: "transparent"
    radius: 6
    border.color: panel.hovered ? Qt.rgba(0, 0, 0, 0.14) : "transparent"
    border.width: 1

    // 中央视口（Viewport）：提供模型列表与显示/隐藏、选中能力
    property var viewport: null
    // CAM 控制器（CamController）：提供工序列表与选中能力
    property var cam: null
    // 仿真控制器（SimulationController）：供工序节点右键「SIM 仿真」做材料去除仿真
    property var simController: null
    // 几何体节点列表（创建几何体对话框创建，属当前项目）
    property var geometryNodes: []
    // 加工坐标系节点列表（「加工坐标」对话框三面法创建，属当前项目）
    property var mcsNodes: []
    // 软件预置的模块树根节点列表：每项是一棵树（同一 module 可有多个不同的根节点，
    // 如 CAM 的「几何体」「加工程序」等），操作页只显示当前模块的全部根节点。
    property var moduleTrees: []
    // 当前 ribbon 标签页对应的模块（"CAD" / "CAM" / "SIM"；空串表示不过滤）
    property string activeModule: ""

    // 当前标签页：0 = 模型，1 = 操作
    property int activeTab: 0

    // 操作树当前焦点节点的唯一键（"stock:<id>" / "geometry:<index>" / "tool:<id>" / "operation:<id>"，
    // 空串 = 无）。同一时刻只有一个节点高亮；焦点从毛坯节点切走时同步取消该毛坯在 3D 中的高亮。
    property string focusedKey: ""
    // 当前在 3D 视图中高亮的毛坯 id（0 = 无），对应被聚焦的毛坯节点。
    property int highlightedStockId: 0
    // 上次已同步到树焦点的当前工序 id（仅当前工序 id 真正变化时才移动焦点：
    // applyParameters / generate 等也会发 currentOperationChanged，不能据此抢走焦点）
    property string lastSyncedOperationId: ""

    // 折叠状态与展开宽度：右上角按钮切换折叠；右缘把手拖动改变展开宽度。
    property bool collapsed: false
    property int expandedWidth: 260
    readonly property int collapsedWidth: 30
    // 是否悬停：无鼠标 → 全透明；悬停 → 半透明白底（由 HoverHandler 维护）。
    property bool hovered: false
    // 强制不透明：右侧有弹出面板（如 APT 刀路面板）打开时置 true，让树面板保持实底，
    // 避免后面的弹出窗口内容透过树面板显示。由 CamxWindow 根据 aptPanel.visible 绑定。
    property bool forceOpaque: false
    // 刀具库装配列表（项目数据，来自 CamxWindow.projectToolLibrary.assemblies）。
    // 「刀具」树节点据此按类型分组显示各刀具。
    property var toolLibrary: []

    // 刀具库装配列表里带刀具的节点，按刀具类型（node.tool 标签）分组：
    // 返回 [{ type:"球头刀", tools:[node, …] }, …]，供「刀具」树节点的类型分组与三层叶子显示。
    function toolGroups() {
        var groups = []
        var idxByType = {}
        var nodes = panel.toolLibrary || []
        for (var i = 0; i < nodes.length; ++i) {
            var n = nodes[i]
            if (!n || !n.tool || n.tool === "")
                continue
            var type = n.tool
            if (idxByType[type] === undefined) {
                idxByType[type] = groups.length
                groups.push({ type: type, tools: [] })
            }
            groups[idxByType[type]].tools.push(n)
        }
        return groups
    }

    // 单个刀具的简洁名称：D{直径}R{圆角}L{总长}（如 D10R5L100）；无参数时回退规格/刀号。
    function toolName(node) {
        var p = node && node.toolParams
        if (p && Number(p.D) > 0) {
            var r = (p.R !== undefined && p.R !== null) ? p.R : 0
            var lt = (p.LT !== undefined && p.LT !== null) ? p.LT : 0
            return "D" + p.D + "R" + r + "L" + lt
        }
        if (p && p.spec)
            return p.spec
        return (node && node.id) ? node.id : ""
    }

    // 取消当前毛坯在 3D 视图中的高亮（树焦点切走时调用）。
    function clearStockHighlight() {
        if (panel.highlightedStockId === 0)
            return
        panel.highlightedStockId = 0
        if (panel.viewport)
            panel.viewport.selectStock(0)
    }

    // 切换操作树焦点节点：焦点离开毛坯节点时取消毛坯 3D 高亮。
    function setTreeFocus(key) {
        if (panel.focusedKey === key)
            return
        panel.focusedKey = key
        if (key.indexOf("stock:") !== 0)
            panel.clearStockHighlight()
    }

    // 点击毛坯节点：设为焦点节点并在 3D 视图中高亮对应毛坯。
    function focusStock(id) {
        panel.focusedKey = "stock:" + id
        panel.highlightedStockId = id
        if (panel.viewport)
            panel.viewport.selectStock(id)
    }

    // 清空操作树焦点（切到模型树、切换模块等）：同时取消毛坯 3D 高亮。
    function clearTreeFocus() {
        panel.focusedKey = ""
        panel.clearStockHighlight()
    }

    // 切到「模型」页或切换模块（ribbon 标签页 → 另一棵模块树）时清空树焦点与毛坯高亮。
    onActiveTabChanged: if (panel.activeTab === 0) panel.clearTreeFocus()
    onActiveModuleChanged: panel.clearTreeFocus()

    // 已创建毛坯被清空/重建（如打开项目）时丢弃失效的毛坯焦点。
    Connections {
        target: panel.viewport
        function onStocksChanged() {
            if (panel.highlightedStockId === 0 || !panel.viewport)
                return
            var stocks = panel.viewport.stocks || []
            for (var i = 0; i < stocks.length; ++i) {
                if (stocks[i].id === panel.highlightedStockId)
                    return
            }
            panel.clearTreeFocus()
        }
    }

    // 当前工序变化（新建/选中/删除工序）时把操作树焦点同步到对应工序节点。
    Connections {
        target: panel.cam
        function onCurrentOperationChanged() {
            var id = panel.cam ? panel.cam.currentOperationId : ""
            if (id === panel.lastSyncedOperationId)
                return
            panel.lastSyncedOperationId = id
            if (id !== "")
                panel.setTreeFocus("operation:" + id)
            else if (panel.focusedKey.indexOf("operation:") === 0)
                panel.clearTreeFocus()
        }
    }

    width: collapsed ? collapsedWidth : expandedWidth
    Behavior on width { NumberAnimation { duration: 160; easing.type: Easing.OutCubic } }

    // 半透明白底：随悬停淡入淡出（离开 0 / 悬停 0.9 / 强制不透明 1.0），文字层不受其透明度影响。
    Rectangle {
        anchors.fill: parent
        radius: panel.radius
        color: "#ffffff"
        opacity: panel.forceOpaque ? 1.0 : (panel.hovered ? 0.9 : 0.0)
        Behavior on opacity { NumberAnimation { duration: 150 } }
    }

    // 内容层：折叠时隐藏，仅保留右上角展开按钮
    Column {
        anchors.fill: parent
        anchors.margins: 4
        visible: !panel.collapsed

        // 面板标题
        Text {
            width: parent.width - 24   // 留出右上角折叠按钮空间
            height: 28
            text: Lang.t("项目")
            color: "#1a1a1a"
            font.pixelSize: 12
            font.bold: true
            font.family: Theme.fontFamily
            verticalAlignment: Text.AlignVCenter
            leftPadding: 10
        }

        // 标签头：模型 / 操作
        Row {
            id: tabHeader
            width: parent.width
            height: 26

            // —— 模型标签 ——（固定宽度、左对齐紧凑排列；拉伸时留白而不拉开）
            Item {
                width: 64
                height: parent.height
                Text {
                    anchors.centerIn: parent
                    text: Lang.t("模型")
                    color: panel.activeTab === 0 ? "#1a1a1a" : "#8a8a8a"
                    font.pixelSize: 12
                    font.bold: panel.activeTab === 0
                    font.family: Theme.fontFamily
                }
                Rectangle {
                    anchors.bottom: parent.bottom
                    anchors.horizontalCenter: parent.horizontalCenter
                    width: panel.activeTab === 0 ? 40 : 0
                    height: 2
                    color: "#2f6fd0"
                    Behavior on width { NumberAnimation { duration: 120 } }
                }
                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: panel.activeTab = 0
                }
            }

            // —— 操作标签 ——
            Item {
                width: 64
                height: parent.height
                Text {
                    anchors.centerIn: parent
                    text: Lang.t("操作")
                    color: panel.activeTab === 1 ? "#1a1a1a" : "#8a8a8a"
                    font.pixelSize: 12
                    font.bold: panel.activeTab === 1
                    font.family: Theme.fontFamily
                }
                Rectangle {
                    anchors.bottom: parent.bottom
                    anchors.horizontalCenter: parent.horizontalCenter
                    width: panel.activeTab === 1 ? 40 : 0
                    height: 2
                    color: "#2f6fd0"
                    Behavior on width { NumberAnimation { duration: 120 } }
                }
                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: panel.activeTab = 1
                }
            }
        }

        // 内容区（标题 28 + 标签头 26 + 上下边距 8 + 间隙 4 = 66）
        Item {
            width: parent.width
            height: Math.max(0, panel.height - 66)
            clip: true

            // —— 模型标签页：已导入模型列表 ——
            ListView {
                id: modelList
                anchors.fill: parent
                clip: true
                visible: panel.activeTab === 0
                model: panel.viewport ? panel.viewport.models : []
                delegate: modelDelegate
                spacing: 1
                ScrollBar.vertical: ScrollBar { }

                // 空态提示
                Text {
                    anchors.fill: parent
                    visible: modelList.count === 0
                    text: Lang.t("尚未导入模型\n（文件 → 导入模型，可多选）")
                    color: "#8a8a8a"
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    horizontalAlignment: Text.AlignHCenter
                    verticalAlignment: Text.AlignVCenter
                    lineHeight: 1.4
                }
            }

            // —— 操作标签页：只显示当前 ribbon 模块的全部树形根节点 ——
            Column {
                anchors.fill: parent
                visible: panel.activeTab === 1

                Repeater {
                    model: panel.moduleTrees.filter(function(t) {
                        return panel.activeModule === "" || t.module === panel.activeModule
                    })

                    TreeSection {
                        // 每个模块的各个二级节点直接作为独立根节点（如 CAM 的「刀具」「几何体」「加工程序」）
                        title: Lang.t(modelData.root)
                        expanded: true
                        // 显式指定可展开：折叠时子项隐藏，自动判断会丢失图标；
                        // 「几何体」「加工程序」「刀具」始终有内容（至少显示空态提示）
                        hasContent: modelData.kind === "geometry" || modelData.kind === "operations"
                                    || modelData.kind === "tools"
                        // 根节点点击也纳入操作树焦点：表头高亮显示当前节点位置
                        selected: panel.focusedKey === "root:" + modelData.id
                        onHeaderClicked: panel.setTreeFocus("root:" + modelData.id)

                        // CAM「几何体」根节点下：几何体节点
                        Repeater {
                            model: modelData.kind === "geometry" ? panel.geometryNodes : []

                            TreeRow {
                                label: modelData.userName + "  ·  " + modelData.subtype
                                level: 1
                                selected: panel.focusedKey === "geometry:" + index
                                onClicked: panel.setTreeFocus("geometry:" + index)
                            }
                        }

                        // CAM「几何体」根节点下：「加工坐标系」分组——MCS 节点
                        TreeSection {
                            title: Lang.t("加工坐标系")
                            level: 1
                            expanded: true
                            visible: modelData.kind === "geometry" && panel.mcsNodes.length > 0
                            hasContent: true
                            selected: panel.focusedKey === "group:mcs"
                            onHeaderClicked: panel.setTreeFocus("group:mcs")

                            Repeater {
                                model: modelData.kind === "geometry" ? panel.mcsNodes : []

                                TreeRow {
                                    label: modelData.name
                                    level: 2
                                    selected: panel.focusedKey === "mcs:" + index
                                    onClicked: panel.setTreeFocus("mcs:" + index)
                                }
                            }
                        }

                        // CAM「几何体」根节点下：「毛坯」分组——已创建毛坯（点击高亮对应模型）
                        TreeSection {
                            title: Lang.t("毛坯")
                            level: 1
                            expanded: true
                            visible: modelData.kind === "geometry" && panel.viewport
                                     && panel.viewport.stocks.length > 0
                            hasContent: true
                            selected: panel.focusedKey === "group:stock"
                            onHeaderClicked: panel.setTreeFocus("group:stock")

                            Repeater {
                                model: (modelData.kind === "geometry" && panel.viewport)
                                       ? panel.viewport.stocks : []

                                TreeRow {
                                    label: modelData.name
                                    level: 2
                                    selected: panel.focusedKey === "stock:" + modelData.id
                                    onClicked: panel.focusStock(modelData.id)
                                }
                            }
                        }

                        // CAM「刀具」根节点下：按类型分组显示刀具库装配列表里的刀具
                        // （类型节点为 1 级、具体刀具为 2 级，如 刀具 → 球头刀 → D10R5L100）
                        Repeater {
                            model: modelData.kind === "tools" ? panel.toolGroups() : []

                            TreeSection {
                                title: Lang.t(modelData.type)
                                level: 1
                                expanded: true
                                hasContent: true
                                selected: panel.focusedKey === "toolgroup:" + modelData.type
                                onHeaderClicked: panel.setTreeFocus("toolgroup:" + modelData.type)

                                Repeater {
                                    model: modelData.tools

                                    TreeRow {
                                        readonly property string toolKey: "tool:" + ((modelData && modelData.id) ? modelData.id : index)
                                        label: panel.toolName(modelData)
                                        level: 2
                                        selected: panel.focusedKey === toolKey
                                        onClicked: panel.setTreeFocus(toolKey)
                                    }
                                }
                            }
                        }

                        // CAM「加工程序」根节点下：普通工序（直接挂在其下，1 级）
                        Repeater {
                            model: (modelData.kind === "operations" && panel.cam)
                                   ? panel.cam.operations.filter(function(o) { return o.apt !== true }) : []
                            delegate: operationRowDelegate
                        }

                        // CAM「加工程序」根节点下：「程序组」子节点——导入的 APT 刀路统一挂在这里（2 级）
                        TreeSection {
                            title: Lang.t("程序组")
                            level: 1
                            expanded: true
                            visible: modelData.kind === "operations" && panel.cam
                                     && panel.cam.operations.filter(function(o) { return o.apt === true }).length > 0
                            hasContent: true
                            selected: panel.focusedKey === "group:apt"
                            onHeaderClicked: panel.setTreeFocus("group:apt")

                            Repeater {
                                model: (modelData.kind === "operations" && panel.cam)
                                       ? panel.cam.operations.filter(function(o) { return o.apt === true }) : []
                                delegate: operationRowDelegate
                            }
                        }

                        // 「加工程序」空态提示
                        Item {
                            width: parent.width
                            height: 22
                            visible: modelData.kind === "operations"
                                     && (!panel.cam || panel.cam.operations.length === 0)
                            Rectangle {
                                x: 13
                                anchors.verticalCenter: parent.verticalCenter
                                width: 19
                                height: 1
                                color: "#c9ced6"
                            }
                            Text {
                                anchors.fill: parent
                                leftPadding: 34
                                verticalAlignment: Text.AlignVCenter
                                text: Lang.t("暂无工序（CAM → 导入刀路 / 创建工序）")
                                color: "#9a9a9a"
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                                elide: Text.ElideRight
                            }
                        }

                        // 「几何体」空态提示
                        Item {
                            width: parent.width
                            height: 22
                            visible: modelData.kind === "geometry"
                                     && panel.geometryNodes.length === 0
                                     && panel.mcsNodes.length === 0
                                     && (!panel.viewport || panel.viewport.stocks.length === 0)
                            Rectangle {
                                x: 13
                                anchors.verticalCenter: parent.verticalCenter
                                width: 19
                                height: 1
                                color: "#c9ced6"
                            }
                            Text {
                                anchors.fill: parent
                                leftPadding: 34
                                verticalAlignment: Text.AlignVCenter
                                text: Lang.t("暂无几何体（CAM → 创建几何）")
                                color: "#9a9a9a"
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                                elide: Text.ElideRight
                            }
                        }

                        // 「刀具」空态提示
                        Item {
                            width: parent.width
                            height: 22
                            visible: modelData.kind === "tools"
                                     && panel.toolGroups().length === 0
                            Rectangle {
                                x: 13
                                anchors.verticalCenter: parent.verticalCenter
                                width: 19
                                height: 1
                                color: "#c9ced6"
                            }
                            Text {
                                anchors.fill: parent
                                leftPadding: 34
                                verticalAlignment: Text.AlignVCenter
                                text: Lang.t("暂无刀具（CAM → 刀具库）")
                                color: "#9a9a9a"
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                                elide: Text.ElideRight
                            }
                        }
                    }
                }
            }

            // —— 机床仿真子树（仅服务仿真模块）——
            TreeSection {
                title: "机床仿真"
                expanded: true
                selected: panel.selectedId === "machineSim"
                onClicked: panel.selectedId = "machineSim"

                TreeSection {
                    title: "机床"
                    level: 1
                    expanded: true
                    selected: panel.selectedId === "machine"
                    onClicked: panel.selectedId = "machine"

                    TreeRow {
                        label: "机床模型"
                        level: 2
                        detail: panel.selectedMachineDetail()
                        selected: panel.selectedId === "machineModel"
                        onClicked: panel.selectedId = "machineModel"
                        onContextMenuRequested: function(source, x, y) {
                            popupAt(machineModelMenu, source, x, y)
                        }
                    }
                    TreeRow {
                        label: "数控系统"
                        level: 2
                        selected: panel.selectedId === "ncSystem"
                        onClicked: panel.selectedId = "ncSystem"
                    }
                }

                TreeSection {
                    title: "几何体"
                    level: 1
                    expanded: true
                    selected: panel.selectedId === "geometry"
                    onClicked: panel.selectedId = "geometry"

                    TreeRow {
                        label: "夹具"
                        level: 2
                        detail: panel.fileBasename(panel.fixturePath)
                        selected: panel.selectedId === "fixture"
                        onClicked: panel.selectedId = "fixture"
                        onContextMenuRequested: function(source, x, y) {
                            stlMenu.target = "fixture"
                            popupAt(stlMenu, source, x, y)
                        }
                    }
                    TreeRow {
                        label: "毛坯"
                        level: 2
                        detail: panel.fileBasename(panel.stockPath)
                        selected: panel.selectedId === "stock"
                        onClicked: panel.selectedId = "stock"
                        onContextMenuRequested: function(source, x, y) {
                            stlMenu.target = "stock"
                            popupAt(stlMenu, source, x, y)
                        }
                    }
                }

                TreeSection {
                    title: "坐标系"
                    level: 1
                    expanded: true
                    selected: panel.selectedId === "coordSystem"
                    onClicked: panel.selectedId = "coordSystem"

                    TreeRow {
                        label: "工件坐标系"
                        level: 2
                        selected: panel.selectedId === "wcs"
                        onClicked: panel.selectedId = "wcs"
                    }
                }

                TreeSection {
                    title: "程序"
                    level: 1
                    expanded: true
                    forceExpandable: true
                    showAddButton: true
                    selected: panel.selectedId === "program"
                    onClicked: panel.selectedId = "program"
                    onAddRequested: function(source, x, y) {
                        popupAt(programRootMenu, source, x, y)
                    }
                    onContextMenuRequested: function(source, x, y) {
                        popupAt(programRootMenu, source, x, y)
                    }

                    Repeater {
                        model: panel.programs
                        delegate: Column {
                            id: programDelegate
                            width: parent ? parent.width : 0
                            property string nodeId: modelData.id
                            property string nodeKind: modelData.kind
                            property string nodeName: modelData.name

                            // 程序组（可展开，组内为程序节点）
                            TreeSection {
                                visible: programDelegate.nodeKind === "group"
                                width: parent ? parent.width : 0
                                title: programDelegate.nodeName
                                level: 2
                                expanded: true
                                forceExpandable: true
                                selected: panel.selectedId === programDelegate.nodeId
                                onClicked: panel.selectedId = programDelegate.nodeId
                                onContextMenuRequested: function(source, x, y) {
                                    groupMenu.nodeId = programDelegate.nodeId
                                    popupAt(groupMenu, source, x, y)
                                }

                                Repeater {
                                    model: modelData.children || []
                                    delegate: TreeRow {
                                        label: modelData.name
                                        detail: panel.programDetail(modelData)
                                        level: 3
                                        selected: panel.selectedId === modelData.id
                                        onClicked: panel.selectedId = modelData.id
                                        onContextMenuRequested: function(source, x, y) {
                                            programMenu.nodeId = modelData.id
                                            popupAt(programMenu, source, x, y)
                                        }
                                    }
                                }
                            }

                            // 程序节点（直接挂在「程序」下）
                            TreeRow {
                                visible: programDelegate.nodeKind === "program"
                                width: parent ? parent.width : 0
                                label: programDelegate.nodeName
                                detail: visible ? panel.programDetail(modelData) : ""
                                level: 2
                                selected: panel.selectedId === programDelegate.nodeId
                                onClicked: panel.selectedId = programDelegate.nodeId
                                onContextMenuRequested: function(source, x, y) {
                                    programMenu.nodeId = programDelegate.nodeId
                                    popupAt(programMenu, source, x, y)
                                }
                            }
                        }
                    }
                }

                TreeSection {
                    title: "刀具"
                    level: 1
                    expanded: true
                    selected: panel.selectedId === "tools"
                    onClicked: panel.selectedId = "tools"

                    TreeRow {
                        label: "刀具库"
                        level: 2
                        selected: panel.selectedId === "toolLib"
                        onClicked: {
                            panel.selectedId = "toolLib"
                            if (panel.ownerWindow && panel.ownerWindow.openToolLibrary)
                                panel.ownerWindow.openToolLibrary()
                        }
                    }
                }
            }
        }
    }

    // —— 右键 / 新增菜单 ——
    Menu {
        id: programRootMenu
        MenuItem {
            text: "新增程序组"
            onTriggered: panel.addProgramRoot("group")
        }
        MenuItem {
            text: "新增程序"
            onTriggered: panel.requestAddProgram("addRoot", "")
        }
    }

    Menu {
        id: groupMenu
        property string nodeId: ""
        MenuItem {
            text: "新增程序"
            onTriggered: panel.requestAddProgram("addGroup", groupMenu.nodeId)
        }
        MenuItem {
            text: "重命名…"
            onTriggered: panel.openRenameDialog(groupMenu.nodeId)
        }
        MenuItem {
            text: "删除"
            onTriggered: panel.deleteProgramNode(groupMenu.nodeId)
        }
    }

    Menu {
        id: programMenu
        property string nodeId: ""
        MenuItem {
            text: "仿真"
            onTriggered: panel.simulateProgram(programMenu.nodeId)
        }
        MenuItem {
            text: "更换 NC 文件…"
            onTriggered: panel.requestChangeNcFile(programMenu.nodeId)
        }
        MenuItem {
            text: "重新解析"
            onTriggered: panel.reparseProgramNode(programMenu.nodeId)
        }
        MenuSeparator { }
        MenuItem {
            text: "重命名…"
            onTriggered: panel.openRenameDialog(programMenu.nodeId)
        }
        MenuItem {
            text: "删除"
            onTriggered: panel.deleteProgramNode(programMenu.nodeId)
        }
    }

    // —— 添加/更换程序 NC 文件 ——
    FileDialog {
        id: ncFileDialog
        title: "选择 NC 程序文件"
        fileMode: FileDialog.OpenFile
        nameFilters: [
            "NC 程序 (*.h *.H *.i *.I *.hc *.HC *.nc *.NC *.tap *.TAP *.gcode *.ngc *.txt)",
            "海德汉 (*.h *.H *.i *.I *.hc *.HC)",
            "标准 G 代码 (*.nc *.NC *.tap *.TAP *.gcode *.ngc *.txt)",
            "所有文件 (*)"
        ]
        onAccepted: panel.onNcFileSelected(selectedFile)
        onRejected: panel.ncDialogMode = ""
    }

    Menu {
        id: machineModelMenu
        MenuItem {
            text: "选择机床模型…"
            onTriggered: panel.openMachineDialog()
        }
    }

    Menu {
        id: stlMenu
        property string target: ""
        MenuItem {
            text: "导入 STL…"
            onTriggered: {
                panel.stlTarget = stlMenu.target
                stlImportDialog.open()
            }
        }
        MenuItem {
            text: "清除"
            enabled: stlMenu.target === "fixture" ? panel.fixturePath !== ""
                                                    : panel.stockPath !== ""
            onTriggered: {
                if (stlMenu.target === "fixture")
                    panel.fixturePath = ""
                else if (stlMenu.target === "stock")
                    panel.stockPath = ""
            }
        }
    }

    // —— 夹具 / 毛坯 STL 导入 ——
    FileDialog {
        id: stlImportDialog
        title: "导入 STL"
        fileMode: FileDialog.OpenFile
        nameFilters: ["STL 模型 (*.stl *.STL)"]
        onAccepted: {
            var p = selectedFile.toString()
            if (panel.stlTarget === "fixture")
                panel.fixturePath = p
            else if (panel.stlTarget === "stock")
                panel.stockPath = p
        }
    }

    // —— 选择机床模型对话框 ——
    Window {
        id: machineDialog
        title: "选择机床模型"
        flags: Qt.Dialog | Qt.WindowTitleHint | Qt.WindowCloseButtonHint
        modality: Qt.WindowModal
        transientParent: panel.ownerWindow
        width: 560
        height: 230
        visible: false

        property var machineList: []
        property int currentIndex: -1
        property url customUrl: ""

        function displayPath(u) {
            if (!u || u.toString() === "") return ""
            var s = u.toString()
            if (s.indexOf("file:///") === 0) s = s.substring(8)
            try { s = decodeURIComponent(s) } catch (e) { }
            return s
        }

        function refreshMachines() {
            var list = []
            if (panel.ownerWindow && panel.ownerWindow.machineFiles)
                list = panel.ownerWindow.machineFiles() || []
            machineList = list
            customUrl = ""
            var sel = panel.ownerWindow ? panel.ownerWindow.selectedMachinePath || "" : ""
            currentIndex = -1
            for (var i = 0; i < list.length; ++i) {
                if (list[i] === sel) {
                    currentIndex = i
                    break
                }
            }
            if (currentIndex < 0 && list.length > 0)
                currentIndex = 0
            combo.currentIndex = currentIndex
        }

        function selectedPath() {
            if (customUrl.toString() !== "")
                return customUrl.toString()
            if (currentIndex >= 0 && currentIndex < machineList.length)
                return machineList[currentIndex].toString()
            return ""
        }

        function openDialog() {
            refreshMachines()
            if (panel.ownerWindow) {
                x = panel.ownerWindow.x + Math.round((panel.ownerWindow.width - width) / 2)
                y = panel.ownerWindow.y + Math.round((panel.ownerWindow.height - height) / 2)
            }
            visible = true
            raise()
            requestActivate()
        }

        function acceptDialog() {
            var p = selectedPath()
            if (p !== "" && panel.ownerWindow) {
                if (machineList.indexOf(p) >= 0 && panel.ownerWindow.selectMachine)
                    panel.ownerWindow.selectMachine(p)
                else if (panel.ownerWindow.loadMachineFile)
                    panel.ownerWindow.loadMachineFile(p)
            }
            visible = false
        }

        Rectangle {
            anchors.fill: parent
            color: "#f2f3f5"

            Column {
                anchors.fill: parent
                anchors.margins: 16
                spacing: 10

                Text {
                    text: "机床模型文件"
                    color: "#2b3038"
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                }

                Item {
                    width: parent.width
                    height: 32
                    Row {
                        spacing: 8
                        ComboBox {
                            id: combo
                            width: 360
                            height: 30
                            enabled: machineDialog.machineList.length > 0
                            model: machineDialog.machineList
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                            displayText: machineDialog.currentIndex >= 0
                                         && machineDialog.currentIndex < machineDialog.machineList.length
                                         ? panel.fileBasename(machineDialog.machineList[machineDialog.currentIndex])
                                         : (machineDialog.customUrl.toString() !== ""
                                            ? panel.fileBasename(machineDialog.customUrl)
                                            : "未找到机床库文件（请浏览选择 .qmch）")
                            onActivated: function(index) {
                                machineDialog.currentIndex = index
                                machineDialog.customUrl = ""
                            }
                        }
                        DialogButton {
                            text: "刷新"
                            onClicked: machineDialog.refreshMachines()
                        }
                        DialogButton {
                            text: "浏览…"
                            onClicked: machineFileDialog.open()
                        }
                    }
                }

                Rectangle {
                    width: parent.width
                    height: 30
                    radius: 3
                    color: "#ffffff"
                    border.color: "#c8ccd2"
                    border.width: 1

                    Text {
                        anchors.left: parent.left
                        anchors.leftMargin: 8
                        anchors.right: parent.right
                        anchors.rightMargin: 8
                        anchors.verticalCenter: parent.verticalCenter
                        text: {
                            var p = machineDialog.customUrl.toString() !== ""
                                    ? machineDialog.customUrl
                                    : (machineDialog.currentIndex >= 0
                                       && machineDialog.currentIndex < machineDialog.machineList.length
                                       ? machineDialog.machineList[machineDialog.currentIndex] : "")
                            return machineDialog.displayPath(p)
                        }
                        color: "#2b3038"
                        font.pixelSize: 11
                        font.family: Theme.fontFamily
                        elide: Text.ElideMiddle
                    }
                }

                Item {
                    width: parent.width
                    height: 30
                    Row {
                        anchors.right: parent.right
                        spacing: 8
                        DialogButton {
                            text: "取消"
                            onClicked: machineDialog.visible = false
                        }
                        DialogButton {
                            text: "确定"
                            primary: true
                            onClicked: machineDialog.acceptDialog()
                        }
                    }
                }
            }
        }

        Shortcut {
            sequence: "Escape"
            onActivated: machineDialog.visible = false
        }

        FileDialog {
            id: machineFileDialog
            title: "选择机床模型文件"
            fileMode: FileDialog.OpenFile
            nameFilters: ["机床模型 (*.qmch)", "所有文件 (*)"]
            onAccepted: {
                machineDialog.customUrl = selectedFile
                combo.currentIndex = -1
            }
        }
    }

    // —— 重命名程序组 / 程序节点 ——
    Window {
        id: renameDialog
        title: "重命名"
        flags: Qt.Dialog | Qt.WindowTitleHint | Qt.WindowCloseButtonHint
        modality: Qt.WindowModal
        transientParent: panel.ownerWindow
        width: 360
        height: 150
        visible: false

        property string nodeId: ""

        function openFor(id) {
            var n = panel.findProgramNode(id)
            if (!n) return
            nodeId = id
            renameField.text = n.name
            if (panel.ownerWindow) {
                x = panel.ownerWindow.x + Math.round((panel.ownerWindow.width - width) / 2)
                y = panel.ownerWindow.y + Math.round((panel.ownerWindow.height - height) / 2)
            }
            visible = true
            raise()
            requestActivate()
            renameField.forceActiveFocus()
            renameField.selectAll()
        }

        function acceptRename() {
            var t = renameField.text.replace(/^\s+|\s+$/g, "")
            if (t !== "" && nodeId !== "")
                panel.renameProgramNode(nodeId, t)
            visible = false
        }

        Rectangle {
            anchors.fill: parent
            color: "#f2f3f5"

            Column {
                anchors.fill: parent
                anchors.margins: 16
                spacing: 10

                Text {
                    text: "名称"
                    color: "#2b3038"
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                }

                TextField {
                    id: renameField
                    width: parent.width
                    height: 30
                    selectByMouse: true
                    color: "#2b3038"
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    verticalAlignment: TextInput.AlignVCenter
                    leftPadding: 8
                    rightPadding: 8
                    background: Rectangle {
                        radius: 3
                        color: "#ffffff"
                        border.color: renameField.activeFocus ? "#2f6fd0" : "#c8ccd2"
                        border.width: 1
                    }
                    onAccepted: renameDialog.acceptRename()
                }

                Item {
                    width: parent.width
                    height: 30
                    Row {
                        anchors.right: parent.right
                        spacing: 8
                        DialogButton {
                            text: "取消"
                            onClicked: renameDialog.visible = false
                        }
                        DialogButton {
                            text: "确定"
                            primary: true
                            onClicked: renameDialog.acceptRename()
                        }
                    }
                }
            }
        }

        Shortcut {
            sequence: "Escape"
            onActivated: renameDialog.visible = false
        }
    }

    // 右缘拉伸把手：拖拽改变展开宽度（折叠时隐藏）
    MouseArea {
        id: resizeHandle
        anchors.right: parent.right
        anchors.top: parent.top
        anchors.bottom: parent.bottom
        width: 5
        visible: !panel.collapsed
        cursorShape: Qt.SizeHorCursor
        property real pressX: 0
        property int startWidth: 0
        onPressed: {
            pressX = mapToItem(null, mouseX, 0).x
            startWidth = panel.expandedWidth
        }
        onPositionChanged: {
            if (pressed) {
                var gx = mapToItem(null, mouseX, 0).x
                panel.expandedWidth = Math.max(200, Math.min(560, startWidth + (gx - pressX)))
            }
        }
    }

    // 折叠/展开按钮（右上角；折叠时落在窄条顶部）。声明在把手之后，确保点击时优先命中。
    Rectangle {
        id: collapseButton
        anchors.top: parent.top
        anchors.right: parent.right
        anchors.topMargin: 4
        anchors.rightMargin: panel.collapsed ? 3 : 4
        width: panel.collapsed ? 24 : 20
        height: 20
        radius: 3
        color: collapseMouse.containsMouse ? "#eef1f5" : "transparent"
        border.color: Qt.rgba(0, 0, 0, 0.16)
        border.width: 1
        Text {
            anchors.centerIn: parent
            text: panel.collapsed ? "»" : "«"
            color: "#4b5563"
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
        MouseArea {
            id: collapseMouse
            anchors.fill: parent
            hoverEnabled: true
            cursorShape: Qt.PointingHandCursor
            onClicked: panel.collapsed = !panel.collapsed
        }
    }

    // 悬停检测：驱动半透明白底的淡入淡出（覆盖整个面板，含透明空白区）。
    HoverHandler {
        id: panelHover
        onHoveredChanged: panel.hovered = hovered
    }

    // 工序 / 刀路树节点（普通工序与导入的 APT 刀路共用）。
    // rowLevel 由 apt 标记推导：普通工序挂在「加工程序」下为 1 级；APT 刀路挂在「程序组」下为 2 级
    // （缩进 + 树形结构线整体右移 14px）。点击节点经 selectOperation 互斥显示（自动取消上一刀路）。
    Component {
        id: operationRowDelegate
        Rectangle {
            id: operationRow
            width: parent.width
            height: 26
            radius: 3
            readonly property int rowLevel: (modelData && modelData.apt === true) ? 2 : 1
            // 节点高亮跟随操作树焦点（当前工序变化时由下方 Connections 同步到焦点）
            readonly property bool focused: panel.focusedKey === "operation:" + modelData.id
            color: focused ? "#d6e4f7"
                 : (opMouse.containsMouse ? "#d8d8d8" : "transparent")

            MouseArea {
                id: opMouse
                anchors.fill: parent
                hoverEnabled: true
                cursorShape: Qt.PointingHandCursor
                acceptedButtons: Qt.LeftButton | Qt.RightButton
                onClicked: function(mouse) {
                    if (!panel.cam)
                        return
                    if (mouse.button === Qt.RightButton) {
                        // APT 刀路节点提供「仿真」；已生成刀路的工序（含 APT）提供「SIM 仿真」。
                        if (modelData.apt === true || modelData.generated === true)
                            opMenu.popup()
                    } else {
                        panel.lastSyncedOperationId = modelData.id
                        panel.setTreeFocus("operation:" + modelData.id)
                        panel.cam.selectOperation(modelData.id)
                    }
                }
            }

            // 右键菜单：APT 节点 → 仿真（刀具沿刀路动画）/ 已生成工序 → SIM 仿真（材料去除）
            Menu {
                id: opMenu
                MenuItem {
                    visible: modelData.apt === true
                    text: panel.cam && panel.cam.aptSimulation.running
                          ? Lang.t("停止仿真") : Lang.t("仿真")
                    onTriggered: {
                        if (!panel.cam)
                            return
                        if (panel.cam.aptSimulation.running)
                            panel.cam.stopAptSimulation()
                        else
                            panel.cam.startAptSimulation()
                    }
                }
                MenuItem {
                    visible: modelData.generated === true
                    text: Lang.t("SIM 仿真")
                    onTriggered: {
                        if (!panel.cam)
                            return
                        panel.cam.selectOperation(modelData.id)
                        panel.cam.simulateInSim(panel.simController)
                    }
                }
            }

            // 树形结构线：水平分支（父节点竖线 → 本行状态圆点）
            Rectangle {
                x: 13 + (operationRow.rowLevel - 1) * 14
                anchors.verticalCenter: parent.verticalCenter
                width: 19
                height: 1
                color: "#c9ced6"
            }

            // 工序状态圆点：有效=绿，失败=红，未生成=灰
            Rectangle {
                id: stateDot
                anchors.left: parent.left
                anchors.leftMargin: 34 + (operationRow.rowLevel - 1) * 14
                anchors.verticalCenter: parent.verticalCenter
                width: 8
                height: 8
                radius: 4
                color: modelData.state === "valid" ? "#3a9a4a"
                     : (modelData.state === "failed" ? "#c8423a"
                     : (modelData.state === "out_of_date" ? "#d9a12b" : "#9aa0a8"))
            }

            Text {
                anchors.left: stateDot.right
                anchors.leftMargin: 6
                anchors.right: parent.right
                anchors.rightMargin: 6
                anchors.verticalCenter: parent.verticalCenter
                text: Lang.td(modelData.name) + " · " + Lang.td(modelData.stateText)
                color: "#333333"
                font.pixelSize: 12
                font.family: Theme.fontFamily
                elide: Text.ElideRight
            }
        }
    }

    // 模型列表行：选中高亮；点击选中，点眼睛切换显示/隐藏
    Component {
        id: modelDelegate
        Rectangle {
            id: modelRow
            width: ListView.view.width
            height: 26
            radius: 3
            color: modelData.selected ? "#d6e4f7"
                 : (rowMouse.containsMouse ? "#d8d8d8" : "transparent")

            // 行点击（选中）——先声明，让眼睛开关叠在其上拦截点击
            MouseArea {
                id: rowMouse
                anchors.fill: parent
                hoverEnabled: true
                cursorShape: Qt.PointingHandCursor
                onClicked: {
                    panel.clearTreeFocus()
                    if (panel.viewport)
                        panel.viewport.selectModel(modelData.id)
                }
            }

            // 眼睛（可见性）开关：勾选 = 显示
            Rectangle {
                id: eye
                anchors.left: parent.left
                anchors.leftMargin: 6
                anchors.verticalCenter: parent.verticalCenter
                width: 16
                height: 16
                radius: 3
                color: modelData.visible ? "#2f6fd0" : "transparent"
                border.color: "#9a9a9a"
                border.width: 1
                Text {
                    anchors.centerIn: parent
                    text: modelData.visible ? "✓" : ""
                    color: "#ffffff"
                    font.pixelSize: 10
                    font.bold: true
                    font.family: Theme.fontFamily
                }
                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: { if (panel.viewport) panel.viewport.setModelVisible(modelData.id, !modelData.visible) }
                }
            }

            // 模型名
            Text {
                anchors.left: eye.right
                anchors.leftMargin: 8
                anchors.right: parent.right
                anchors.rightMargin: 6
                anchors.verticalCenter: parent.verticalCenter
                text: modelData.name
                color: "#333333"
                font.pixelSize: 12
                font.family: Theme.fontFamily
                elide: Text.ElideRight
            }
        }
    }
}
