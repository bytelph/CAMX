import QtQuick
import QtQuick.Controls
import QtQuick.Dialogs
import CAMX.Theme 1.0
import CAMX.NotificationManager 1.0

// 左侧项目树：浅灰底板悬浮在 3D 视口之上。
// 底板随悬停淡入淡出（悬停 50% / 离开 0），文字始终 100% 不透明，保持清晰可读。
Rectangle {
    id: panel
    color: "transparent"   // 仅作整体命中区域（空白处也能触发悬停），本身不显示

    // 所属文档窗口（CamxWindow），用于刀具库、机床列表/选择等窗口能力
    property var ownerWindow: null

    // 当前选中节点 id
    property string selectedId: ""

    // 机床仿真 → 程序：动态节点树
    //   group:   { id, kind: "group", name, children: [program...] }
    //   program: { id, kind: "program", name, children,
    //              ncPath, ncOk, ncDialect, ncDialectName, ncProgramName,
    //              ncBlockCount, ncSkipped, ncUnsupported, ncError }
    property var programs: []
    property int nextNodeId: 1
    property int nextGroupNo: 1
    property int nextProgramNo: 1

    // 添加/更换 NC 文件对话框上下文
    property string ncDialogMode: ""       // "addRoot" | "addGroup" | "replace"
    property string ncDialogGroupId: ""
    property string ncDialogNodeId: ""

    // 夹具 / 毛坯已导入的 STL 文件路径
    property string fixturePath: ""
    property string stockPath: ""
    property string stlTarget: ""   // 当前 STL 导入目标："fixture" | "stock"

    // —— 路径与节点工具函数 ——
    function fileBasename(p) {
        if (!p) return ""
        var s = p.toString()
        if (s.indexOf("file:///") === 0) s = s.substring(8)
        try { s = decodeURIComponent(s) } catch (e) { }
        s = s.replace(/\\/g, "/")
        var parts = s.split("/")
        return parts[parts.length - 1]
    }

    function selectedMachineDetail() {
        if (!ownerWindow || !ownerWindow.selectedMachinePath) return ""
        return fileBasename(ownerWindow.selectedMachinePath)
    }

    function fileStem(p) {
        var name = fileBasename(p)
        var dot = name.lastIndexOf(".")
        return dot > 0 ? name.substring(0, dot) : name
    }

    function toLocalPath(u) {
        if (!u) return ""
        var s = u.toString()
        if (s.indexOf("file:///") === 0) s = s.substring(8)
        else if (s.indexOf("file://") === 0) s = s.substring(7)
        try { s = decodeURIComponent(s) } catch (e) { }
        return s
    }

    function popupAt(menu, source, x, y) {
        menu.parent = source
        menu.x = x
        menu.y = y
        menu.open()
    }

    // —— 程序树增删改（整体替换 programs 数组以触发 Repeater 刷新）——
    function makeProgramNode(kind) {
        var id = (kind === "group" ? "g" : "p") + nextNodeId
        nextNodeId = nextNodeId + 1
        if (kind === "group") {
            var gn = "程序组" + nextGroupNo
            nextGroupNo = nextGroupNo + 1
            return { id: id, kind: "group", name: gn, children: [] }
        }
        var pn = "程序" + nextProgramNo
        nextProgramNo = nextProgramNo + 1
        return {
            id: id, kind: "program", name: pn, children: [],
            ncPath: "", ncOk: false, ncDialect: "", ncDialectName: "",
            ncProgramName: "", ncBlockCount: 0, ncSkipped: 0,
            ncUnsupported: 0, ncError: ""
        }
    }

    // 复制节点(保留 NC 解析字段)，用于不可变更新后触发 Repeater 刷新。
    function cloneProgramNode(n) {
        return {
            id: n.id, kind: n.kind, name: n.name,
            children: (n.children || []).slice(),
            ncPath: n.ncPath || "",
            ncOk: n.ncOk === true,
            ncDialect: n.ncDialect || "",
            ncDialectName: n.ncDialectName || "",
            ncProgramName: n.ncProgramName || "",
            ncBlockCount: n.ncBlockCount || 0,
            ncSkipped: n.ncSkipped || 0,
            ncUnsupported: n.ncUnsupported || 0,
            ncError: n.ncError || ""
        }
    }

    // 调用 C++ NC 解析桥，得到写入程序节点的解析结果字段。
    function ncFieldsFromParse(path) {
        var out = {
            ncPath: path, ncOk: false, ncDialect: "", ncDialectName: "",
            ncProgramName: "", ncBlockCount: 0, ncSkipped: 0,
            ncUnsupported: 0, ncError: "NC 解析模块不可用"
        }
        if (typeof NcParser !== "undefined" && NcParser) {
            var res = NcParser.parseFile(path)
            if (res) {
                out.ncOk = res.ok === true
                out.ncDialect = res.dialect || ""
                out.ncDialectName = res.dialectName || ""
                out.ncProgramName = res.programName || ""
                out.ncBlockCount = res.blockCount || 0
                out.ncSkipped = res.skipped || 0
                out.ncUnsupported = res.unsupported || 0
                out.ncError = res.error || ""
            }
        }
        return out
    }

    function applyNcFields(node, fields) {
        for (var k in fields)
            node[k] = fields[k]
        return node
    }

    function buildProgramNodeFromFile(path) {
        var node = makeProgramNode("program")
        var stem = fileStem(path)
        if (stem !== "") node.name = stem
        return applyNcFields(node, ncFieldsFromParse(path))
    }

    function notifyParseFailureIfNeeded(node) {
        if (!node || node.kind !== "program" || node.ncOk) return
        NotificationManager.push("error", "NC 解析失败",
                                 (node.ncError !== "" ? node.ncError : "未知错误")
                                 + (node.ncPath !== "" ? "\n" + node.ncPath : ""))
    }

    function addProgramRoot(kind) {
        var arr = programs.slice()
        arr.push(makeProgramNode(kind))
        programs = arr
    }

    function addProgramToGroup(groupId, child) {
        var node = child || makeProgramNode("program")
        function rec(list) {
            var out = []
            for (var i = 0; i < list.length; ++i) {
                var n = list[i]
                if (n.kind === "group") {
                    var copy = cloneProgramNode(n)
                    if (n.id === groupId) {
                        copy.children.push(node)
                        out.push(copy)
                    } else {
                        copy.children = rec(n.children || [])
                        out.push(copy)
                    }
                } else {
                    out.push(cloneProgramNode(n))
                }
            }
            return out
        }
        programs = rec(programs)
    }

    function findProgramNode(id) {
        function rec(list) {
            for (var i = 0; i < list.length; ++i) {
                if (list[i].id === id) return list[i]
                if (list[i].kind === "group") {
                    var r = rec(list[i].children || [])
                    if (r) return r
                }
            }
            return null
        }
        return rec(programs)
    }

    function collectProgramIds(node) {
        var ids = [node.id]
        var ch = node.children || []
        for (var i = 0; i < ch.length; ++i)
            ids = ids.concat(collectProgramIds(ch[i]))
        return ids
    }

    function renameProgramNode(id, name) {
        function rec(list) {
            var out = []
            for (var i = 0; i < list.length; ++i) {
                var n = list[i]
                var copy = cloneProgramNode(n)
                if (n.id === id) {
                    copy.name = name
                    out.push(copy)
                } else if (n.kind === "group") {
                    copy.children = rec(n.children || [])
                    out.push(copy)
                } else {
                    out.push(copy)
                }
            }
            return out
        }
        programs = rec(programs)
    }

    function deleteProgramNode(id) {
        var node = findProgramNode(id)
        var removedIds = node ? collectProgramIds(node) : [id]
        function rec(list) {
            var out = []
            for (var i = 0; i < list.length; ++i) {
                var n = list[i]
                if (n.id === id) continue
                var copy = cloneProgramNode(n)
                if (n.kind === "group")
                    copy.children = rec(n.children || [])
                out.push(copy)
            }
            return out
        }
        programs = rec(programs)
        if (removedIds.indexOf(selectedId) >= 0)
            selectedId = ""
    }

    // 重新解析程序节点当前 NC 文件(或更换后的新文件)，更新节点字段。
    function updateProgramNodeNc(id, path) {
        function rec(list) {
            var out = []
            for (var i = 0; i < list.length; ++i) {
                var n = list[i]
                var copy = cloneProgramNode(n)
                if (n.id === id) {
                    applyNcFields(copy, ncFieldsFromParse(path))
                    out.push(copy)
                } else if (n.kind === "group") {
                    copy.children = rec(n.children || [])
                    out.push(copy)
                } else {
                    out.push(copy)
                }
            }
            return out
        }
        programs = rec(programs)
        notifyParseFailureIfNeeded(findProgramNode(id))
    }

    function reparseProgramNode(id) {
        var n = findProgramNode(id)
        if (!n || n.kind !== "program") return
        if (!n.ncPath) {
            NotificationManager.push("warning", "无法重新解析", "该程序尚未选择 NC 文件")
            return
        }
        updateProgramNodeNc(id, n.ncPath)
    }

    function requestAddProgram(mode, groupId) {
        ncDialogMode = mode
        ncDialogGroupId = groupId || ""
        ncDialogNodeId = ""
        ncFileDialog.open()
    }

    function requestChangeNcFile(id) {
        ncDialogMode = "replace"
        ncDialogGroupId = ""
        ncDialogNodeId = id
        ncFileDialog.open()
    }

    function onNcFileSelected(url) {
        var path = toLocalPath(url.toString())
        var mode = ncDialogMode
        ncDialogMode = ""
        if (path === "") return
        if (mode === "addRoot") {
            var node = buildProgramNodeFromFile(path)
            var arr = programs.slice()
            arr.push(node)
            programs = arr
            selectedId = node.id
            notifyParseFailureIfNeeded(node)
        } else if (mode === "addGroup") {
            var child = buildProgramNodeFromFile(path)
            addProgramToGroup(ncDialogGroupId, child)
            selectedId = child.id
            notifyParseFailureIfNeeded(child)
        } else if (mode === "replace") {
            var id = ncDialogNodeId
            updateProgramNodeNc(id, path)
        }
    }

    function programDetail(node) {
        if (!node || node.kind !== "program") return ""
        if (!node.ncPath) return "未选择 NC 文件"
        if (!node.ncOk) return "解析失败"
        var s = node.ncDialectName || node.ncDialect
        if (node.ncDialect === "heidenhain") s = "海德汉"
        else if (node.ncDialect === "standard_gcode") s = "标准 G 代码"
        if (node.ncBlockCount > 0)
            s += " · " + node.ncBlockCount + " 段"
        return s
    }

    function simulateProgram(id) {
        var n = findProgramNode(id)
        if (!n || n.kind !== "program") return
        if (!n.ncPath) {
            NotificationManager.push("warning", "无法仿真", "该程序尚未选择 NC 文件")
            return
        }
        if (!n.ncOk) {
            NotificationManager.push("error", "无法仿真",
                                     "NC 解析失败：" + (n.ncError || "未知错误"))
            return
        }
        if (ownerWindow && ownerWindow.openMachineSimulationForProgram) {
            ownerWindow.openMachineSimulationForProgram(n.ncPath, stockPath)
        } else {
            NotificationManager.push("error", "无法仿真", "窗口不支持机床仿真")
        }
    }

    function openRenameDialog(id) {
        renameDialog.openFor(id)
    }

    function openMachineDialog() {
        machineDialog.openDialog()
    }

    // 底板：浅灰 + 圆角边框，随悬停淡入淡出
    Rectangle {
        anchors.fill: parent
        color: "#e8e8e8"
        radius: 6
        border.color: Qt.rgba(0, 0, 0, 0.12)
        border.width: 1
        opacity: panelHover.hovered ? 0.5 : 0.0
        Behavior on opacity { NumberAnimation { duration: 150 } }
    }

    // 内容层：文字不透明度恒为 1，不受底板透明度影响
    // 面板标题
    Text {
        id: panelTitle
        anchors.top: parent.top
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.topMargin: 4
        anchors.leftMargin: 4
        anchors.rightMargin: 4
        height: 28
        text: "项目"
        color: "#1a1a1a"
        font.pixelSize: 12
        font.bold: true
        font.family: Theme.fontFamily
        verticalAlignment: Text.AlignVCenter
        leftPadding: 10
    }

    // 树内容可滚动（节点增多/窗口较矮时不溢出面板）
    Flickable {
        id: treeFlick
        anchors.top: panelTitle.bottom
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.bottom: parent.bottom
        anchors.leftMargin: 4
        anchors.rightMargin: 4
        anchors.bottomMargin: 4
        contentWidth: width
        contentHeight: treeColumn.implicitHeight
        clip: true
        boundsBehavior: Flickable.StopAtBounds
        ScrollBar.vertical: ScrollBar { policy: ScrollBar.AsNeeded }

        Column {
            id: treeColumn
            width: treeFlick.width

            TreeSection {
                title: "项目"
                expanded: true

                TreeSection {
                    title: "零件"
                    level: 1
                    expanded: true
                    TreeRow { label: "Body"; level: 2 }
                    TreeRow { label: "毛坯 (Stock)"; level: 2 }
                }
                TreeSection {
                    title: "设置 (Setup)"
                    level: 1
                    expanded: true
                    TreeRow { label: "刀具库"; level: 2 }
                    TreeRow { label: "工序 (Operations)"; level: 2 }
                }
                TreeSection {
                    title: "结果"
                    level: 1
                    expanded: true
                    TreeRow { label: "仿真结果"; level: 2 }
                    TreeRow { label: "测量报告"; level: 2 }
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

    HoverHandler {
        id: panelHover
    }
}
