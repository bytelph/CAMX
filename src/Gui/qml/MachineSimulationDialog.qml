import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtQuick.Dialogs
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 机床仿真对话框：选择/加载 .qmch 机床、选择 NC 程序或内置五轴刀路示例、
// 设置刀具与工件偏置参数，然后启动机床运动仿真。
Window {
    id: dlg
    title: Lang.t("机床仿真")
    flags: Qt.Dialog | Qt.WindowTitleHint | Qt.WindowCloseButtonHint
    modality: Qt.WindowModal
    transientParent: ownerWindow
    color: "#f2f3f5"
    visible: false

    width: 680
    height: 780
    minimumWidth: 620
    minimumHeight: 700

    property var ownerWindow: null
    property var machineList: []
    property int currentIndex: -1
    property url qmchUrl: ""
    property url ncUrl: ""
    property url blankUrl: ""
    // 毛坯设定：0 = 导入 STL，1 = 参数生成方块（长/宽/高，顶面中心在原点、Z 轴朝上）
    property int blankMode: 0
    property string blankError: ""
    property url workpieceUrl: ""   // 理论工件模型（仅显示对照，与毛坯同坐标系）
    property int sourceMode: 0   // 0 = NC 程序，1 = 内置五轴刀路示例

    readonly property color textColor: "#2b3038"
    readonly property color mutedColor: "#6b7280"
    readonly property color lineColor: "#c8ccd2"
    readonly property color accentBlue: "#2f6fd0"
    readonly property color errorColor: "#d9534f"

    function displayPath(u) {
        if (!u || u.toString() === "") return ""
        var s = u.toString()
        if (s.indexOf("file:///") === 0) s = s.substring(8)
        try { s = decodeURIComponent(s) } catch (e) { }
        return s
    }

    function fileBasename(p) {
        if (!p) return ""
        var s = p.toString()
        if (s.indexOf("file:///") === 0) s = s.substring(8)
        try { s = decodeURIComponent(s) } catch (e) { }
        s = s.replace(/\\/g, "/")
        var parts = s.split("/")
        return parts[parts.length - 1]
    }

    function refreshMachines() {
        var list = (ownerWindow && ownerWindow.machineFiles) ? ownerWindow.machineFiles() : []
        if (!list)
            list = []
        machineList = list
        if (machineList.length === 0)
            currentIndex = -1
        else if (currentIndex < 0 || currentIndex >= machineList.length)
            currentIndex = 0
        if (machineCombo)
            machineCombo.currentIndex = currentIndex
    }

    function selectedMachinePath() {
        if (qmchUrl.toString() !== "")
            return qmchUrl.toString()
        if (currentIndex >= 0 && currentIndex < machineList.length)
            return machineList[currentIndex].toString()
        return ""
    }

    function machinePathText() {
        var p = selectedMachinePath()
        return p === "" ? "" : displayPath(p)
    }

    function toolTypeFor(dText, rText) {
        var d = parseFloat(dText)
        var r = parseFloat(rText)
        if (!isFinite(d) || !isFinite(r) || r < 0 || d <= 0) return Lang.t("参数无效")
        if (r <= 1e-9) return Lang.t("平底刀")
        if (r >= d * 0.5 - 1e-9) return Lang.t("球头刀")
        return Lang.t("圆角刀")
    }

    function toolTypeText() {
        return toolTypeFor(diameterField.text, cornerField.text)
    }

    function paramValid() {
        var l = parseFloat(lengthField.text)
        var d = parseFloat(diameterField.text)
        var r = parseFloat(cornerField.text)
        var ox = parseFloat(offsetXField.text)
        var oy = parseFloat(offsetYField.text)
        var oz = parseFloat(offsetZField.text)
        return isFinite(l) && l > 0 && isFinite(d) && d > 0
               && isFinite(r) && r >= 0 && r <= d * 0.5 + 1e-6
               && isFinite(ox) && isFinite(oy) && isFinite(oz)
    }

    function machineLoaded() {
        return ownerWindow !== null && ownerWindow.machineNameText !== ""
    }

    function boxBlankValid() {
        var l = parseFloat(boxLengthField.text)
        var w = parseFloat(boxWidthField.text)
        var h = parseFloat(boxHeightField.text)
        return isFinite(l) && l > 0 && isFinite(w) && w > 0 && isFinite(h) && h > 0
    }

    function blankValid() {
        if (blankMode === 1)
            return boxBlankValid()
        return blankUrl.toString() !== ""
    }

    // 生效的毛坯文件 URL：导入模式直接用已选 STL；参数模式先生成方块临时 STL。
    function effectiveBlankUrl() {
        if (blankMode === 0)
            return blankUrl.toString()
        var p = ""
        if (ownerWindow && ownerWindow.generateStockBoxStl) {
            p = ownerWindow.generateStockBoxStl(parseFloat(boxLengthField.text),
                                                parseFloat(boxWidthField.text),
                                                parseFloat(boxHeightField.text))
        }
        if (!p) {
            blankError = "毛坯方块生成失败：请检查长/宽/高参数"
            return ""
        }
        blankError = ""
        return ownerWindow && ownerWindow.localFileUrl
               ? ownerWindow.localFileUrl(p) : p
    }

    function ready() {
        if (!machineLoaded() || !paramValid())
            return false
        if (sourceMode === 0)
            return ncUrl.toString() !== "" && blankValid()
        return true
    }

    function loadSelectedMachine() {
        var p = selectedMachinePath()
        if (p !== "" && ownerWindow)
            ownerWindow.loadMachineFile(p)
    }

    function startSimulation() {
        if (!ready())
            return
        var l = parseFloat(lengthField.text)
        var d = parseFloat(diameterField.text)
        var r = parseFloat(cornerField.text)
        var ox = parseFloat(offsetXField.text)
        var oy = parseFloat(offsetYField.text)
        var oz = parseFloat(offsetZField.text)
        if (sourceMode === 0) {
            var blank = effectiveBlankUrl()
            if (blank === "")
                return
            ownerWindow.startMachineNc(ncUrl.toString(), blank, l, d, r, ox, oy, oz)
        }
        else if (sourceMode === 1)
            ownerWindow.startMachineDemo(l, d, ox, oy, oz)
        else
            ownerWindow.startMachineThreeAxisDemo(l, d, ox, oy, oz)
        close()
    }

    function openWithSource(mode) {
        sourceMode = mode
        open()
    }

    // 从左侧「机床仿真 → 程序」节点右键「仿真」进入：预填 NC 文件、树中毛坯与已选机床，
    // 并确保所选机床已加载，用户确认刀具/偏置参数后即可开始仿真。
    function openForProgram(ncPath, blankPath) {
        sourceMode = 0
        ncUrl = ncPath ? ownerWindow.localFileUrl(ncPath) : ""
        blankUrl = blankPath ? ownerWindow.localFileUrl(blankPath) : ""
        if (blankPath) blankMode = 0
        blankError = ""
        qmchUrl = ""
        var sel = ownerWindow ? (ownerWindow.selectedMachinePath || "") : ""
        currentIndex = -1
        refreshMachines()
        if (sel !== "") {
            for (var i = 0; i < machineList.length; ++i) {
                if (machineList[i].toString() === sel) {
                    currentIndex = i
                    break
                }
            }
        }
        if (machineCombo) machineCombo.currentIndex = currentIndex
        if (sel !== "" && ownerWindow
                && (ownerWindow.loadedMachinePath !== sel || ownerWindow.machineNameText === "")) {
            ownerWindow.loadMachineFile(sel)
        }
        open()
    }

    function open() {
        refreshMachines()
        if (ownerWindow) {
            x = ownerWindow.x + Math.round((ownerWindow.width - width) / 2)
            y = ownerWindow.y + Math.round((ownerWindow.height - height) / 2)
        }
        if (ownerWindow) {
            ownerWindow.setMachineShowEnclosure(showEnclosureCheck.checked)
            ownerWindow.setMachineShowTool(showToolCheck.checked)
            ownerWindow.setMachineShowStock(showStockCheck.checked)
            ownerWindow.setMachineShowWorkpiece(showWorkpieceCheck.checked)
            if (workpieceUrl.toString() !== "")
                ownerWindow.setMachineWorkpiece(workpieceUrl)
        }
        visible = true
        raise()
        requestActivate()
    }

    component ParamField: ColumnLayout {
        id: pf
        property alias text: field.text
        property string label: ""
        Layout.fillWidth: true
        spacing: 4

        Text {
            text: pf.label
            color: "#6b7280"
            font.pixelSize: 11
            font.family: Theme.fontFamily
        }
        TextField {
            id: field
            Layout.fillWidth: true
            height: 30
            selectByMouse: true
            color: "#2b3038"
            font.pixelSize: 12
            font.family: Theme.fontFamily
            verticalAlignment: TextInput.AlignVCenter
            leftPadding: 8
            rightPadding: 8
            inputMethodHints: Qt.ImhFormattedNumbersOnly
            background: Rectangle {
                radius: 3
                color: "#ffffff"
                border.color: field.activeFocus ? "#2f6fd0" : "#c8ccd2"
                border.width: 1
            }
        }
    }

    Shortcut {
        sequence: "Escape"
        onActivated: dlg.close()
    }
    Shortcut {
        sequence: "Return"
        onActivated: if (dlg.ready()) dlg.startSimulation()
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 18
        spacing: 10

        // —— 机床选择 ——
        Text {
            text: Lang.t("机床")
            color: dlg.textColor
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            ComboBox {
                id: machineCombo
                Layout.fillWidth: true
                height: 30
                enabled: dlg.machineList.length > 0
                model: dlg.machineList
                currentIndex: dlg.currentIndex
                font.pixelSize: 12
                font.family: Theme.fontFamily
                displayText: dlg.currentIndex >= 0 && dlg.currentIndex < dlg.machineList.length
                             ? dlg.fileBasename(dlg.machineList[dlg.currentIndex])
                             : Lang.t("未找到机床库文件（请浏览选择 .qmch）")
                onActivated: function(index) {
                    dlg.currentIndex = index
                    dlg.qmchUrl = ""
                }
            }
            DialogButton {
                text: Lang.t("刷新")
                onClicked: dlg.refreshMachines()
            }
            DialogButton {
                text: Lang.t("浏览…")
                onClicked: machineFileDialog.open()
            }
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            TextField {
                id: machinePathField
                Layout.fillWidth: true
                height: 30
                text: dlg.machinePathText()
                readOnly: true
                selectByMouse: true
                placeholderText: Lang.t("请选择机床 .qmch 文件")
                color: dlg.textColor
                placeholderTextColor: "#9aa0a8"
                font.pixelSize: 12
                font.family: Theme.fontFamily
                verticalAlignment: TextInput.AlignVCenter
                leftPadding: 8
                rightPadding: 8
                background: Rectangle {
                    radius: 3
                    color: "#ffffff"
                    border.color: dlg.lineColor
                    border.width: 1
                }
            }
            DialogButton {
                text: Lang.t("加载机床")
                primary: true
                onClicked: dlg.loadSelectedMachine()
            }
        }
        Text {
            Layout.fillWidth: true
            visible: dlg.ownerWindow !== null && dlg.ownerWindow.machineLoadText !== ""
            text: dlg.ownerWindow ? dlg.ownerWindow.machineLoadText : ""
            color: dlg.textColor
            font.pixelSize: 11
            font.family: Theme.fontFamily
            wrapMode: Text.WordWrap
        }
        Text {
            Layout.fillWidth: true
            visible: dlg.ownerWindow !== null && dlg.ownerWindow.machineInfoText !== ""
            text: dlg.ownerWindow ? dlg.ownerWindow.machineInfoText : ""
            color: dlg.mutedColor
            font.pixelSize: 11
            font.family: Theme.fontFamily
            wrapMode: Text.WordWrap
        }

        // —— 输入源 ——
        Text {
            text: Lang.t("输入源")
            color: dlg.textColor
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 16
            RadioButton {
                id: ncModeRadio
                text: Lang.t("NC 程序")
                checked: dlg.sourceMode === 0
                font.pixelSize: 12
                font.family: Theme.fontFamily
                onClicked: dlg.sourceMode = 0
            }
            RadioButton {
                id: demoModeRadio
                text: Lang.t("内置五轴刀路示例")
                checked: dlg.sourceMode === 1
                font.pixelSize: 12
                font.family: Theme.fontFamily
                onClicked: dlg.sourceMode = 1
            }
            RadioButton {
                id: demo3AxisRadio
                text: Lang.t("内置三轴综合刀路示例")
                checked: dlg.sourceMode === 2
                font.pixelSize: 12
                font.family: Theme.fontFamily
                onClicked: dlg.sourceMode = 2
            }
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            visible: dlg.sourceMode === 0
            TextField {
                id: ncField
                Layout.fillWidth: true
                height: 30
                text: dlg.displayPath(dlg.ncUrl)
                readOnly: true
                selectByMouse: true
                placeholderText: Lang.t("请选择 .nc / .h / .tap 程序（标准 G 代码 / 海德汉）")
                color: dlg.textColor
                placeholderTextColor: "#9aa0a8"
                font.pixelSize: 12
                font.family: Theme.fontFamily
                verticalAlignment: TextInput.AlignVCenter
                leftPadding: 8
                rightPadding: 8
                background: Rectangle {
                    radius: 3
                    color: "#ffffff"
                    border.color: dlg.lineColor
                    border.width: 1
                }
            }
            DialogButton {
                text: Lang.t("浏览…")
                onClicked: ncFileDialog.open()
            }
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 16
            visible: dlg.sourceMode === 0
            RadioButton {
                id: blankStlRadio
                text: "导入 STL"
                checked: dlg.blankMode === 0
                font.pixelSize: 12
                font.family: Theme.fontFamily
                onClicked: {
                    dlg.blankMode = 0
                    dlg.blankError = ""
                }
            }
            RadioButton {
                id: blankBoxRadio
                text: "参数生成方块"
                checked: dlg.blankMode === 1
                font.pixelSize: 12
                font.family: Theme.fontFamily
                onClicked: {
                    dlg.blankMode = 1
                    dlg.blankError = ""
                }
            }
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            visible: dlg.sourceMode === 0 && dlg.blankMode === 0
            TextField {
                id: blankField
                Layout.fillWidth: true
                height: 30
                text: dlg.displayPath(dlg.blankUrl)
                readOnly: true
                selectByMouse: true
                placeholderText: Lang.t("毛坯 STL（必选，按工件坐标显示并参与切削）")
                color: dlg.textColor
                placeholderTextColor: "#9aa0a8"
                font.pixelSize: 12
                font.family: Theme.fontFamily
                verticalAlignment: TextInput.AlignVCenter
                leftPadding: 8
                rightPadding: 8
                background: Rectangle {
                    radius: 3
                    color: "#ffffff"
                    border.color: dlg.lineColor
                    border.width: 1
                }
            }
            DialogButton {
                text: Lang.t("浏览…")
                onClicked: blankFileDialog.open()
            }
            DialogButton {
                text: Lang.t("清除")
                onClicked: dlg.blankUrl = ""
            }
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 12
            visible: dlg.sourceMode === 0 && dlg.blankMode === 1
            ParamField {
                id: boxLengthField
                label: "长度 X (mm)"
                text: "100"
            }
            ParamField {
                id: boxWidthField
                label: "宽度 Y (mm)"
                text: "60"
            }
            ParamField {
                id: boxHeightField
                label: "高度 Z (mm)"
                text: "20"
            }
        }
        Text {
            Layout.fillWidth: true
            visible: dlg.sourceMode === 0 && dlg.blankMode === 1
            text: "坐标原点默认位于方块顶面中心 (0,0,0)，Z 轴朝上（方块位于 z = 0 至 -高度）。"
            color: dlg.mutedColor
            font.pixelSize: 11
            font.family: Theme.fontFamily
            wrapMode: Text.WordWrap
        }
        Text {
            Layout.fillWidth: true
            visible: dlg.blankError !== ""
            text: dlg.blankError
            color: dlg.errorColor
            font.pixelSize: 11
            font.family: Theme.fontFamily
            wrapMode: Text.WordWrap
        }
        Text {
            text: "工件模型（理论模型，仅显示，与毛坯同坐标系）"
            color: dlg.textColor
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            TextField {
                id: workpieceField
                Layout.fillWidth: true
                height: 30
                text: dlg.displayPath(dlg.workpieceUrl)
                readOnly: true
                selectByMouse: true
                placeholderText: "工件 / 理论模型 STL（仅显示对照，不参与切削）"
                color: dlg.textColor
                placeholderTextColor: "#9aa0a8"
                font.pixelSize: 12
                font.family: Theme.fontFamily
                verticalAlignment: TextInput.AlignVCenter
                leftPadding: 8
                rightPadding: 8
                background: Rectangle {
                    radius: 3
                    color: "#ffffff"
                    border.color: dlg.lineColor
                    border.width: 1
                }
            }
            DialogButton {
                text: "浏览…"
                onClicked: workpieceFileDialog.open()
            }
            DialogButton {
                text: "清除"
                onClicked: {
                    dlg.workpieceUrl = ""
                    if (dlg.ownerWindow) dlg.ownerWindow.setMachineWorkpiece("")
                }
            }
        }
        Text {
            Layout.fillWidth: true
            visible: dlg.sourceMode !== 0
            text: dlg.sourceMode === 2
                  ? Lang.t("复用既有三轴综合测试刀路（圆/方/三角/直线/下刀），刀尖按工件坐标系驱动机床。")
                  : Lang.t("使用内置五轴联动位姿流驱动机床运动，无需 NC 文件。")
            color: dlg.mutedColor
            font.pixelSize: 11
            font.family: Theme.fontFamily
            wrapMode: Text.WordWrap
        }

        // —— 刀具与偏置参数 ——
        Text {
            text: Lang.t("刀具与工件偏置")
            color: dlg.textColor
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 12
            ParamField {
                id: diameterField
                label: Lang.t("刀具直径 D (mm)")
                text: "12"
            }
            ParamField {
                id: lengthField
                label: Lang.t("切削部分长度 L (mm)")
                text: "50"
            }
            ParamField {
                id: cornerField
                label: Lang.t("底部圆角 R (mm)")
                text: "0"
            }
        }
        Text {
            Layout.fillWidth: true
            visible: dlg.sourceMode === 0
            text: Lang.t("刀具类型：") + dlg.toolTypeText()
                  + Lang.t("（R=0 平底刀，R=D/2 球头刀，中间为圆角刀）")
            color: dlg.paramValid() ? dlg.mutedColor : dlg.errorColor
            font.pixelSize: 11
            font.family: Theme.fontFamily
            wrapMode: Text.WordWrap
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 12
            ParamField {
                id: offsetXField
                label: Lang.t("工件偏置 X (mm)")
                text: "0"
            }
            ParamField {
                id: offsetYField
                label: Lang.t("工件偏置 Y (mm)")
                text: "0"
            }
            ParamField {
                id: offsetZField
                label: Lang.t("工件偏置 Z (mm)")
                text: "0"
            }
        }
        Text {
            Layout.fillWidth: true
            visible: !dlg.paramValid()
            text: Lang.t("参数无效：需满足 D > 0、L > 0、0 ≤ R ≤ D/2，且 X/Y/Z 为有效数字")
            color: dlg.errorColor
            font.pixelSize: 11
            font.family: Theme.fontFamily
            wrapMode: Text.WordWrap
        }

        // —— 显示开关 ——
        RowLayout {
            Layout.fillWidth: true
            spacing: 20
            CheckBox {
                id: showEnclosureCheck
                text: Lang.t("显示外壳/门")
                checked: true
                font.pixelSize: 12
                font.family: Theme.fontFamily
                onToggled: if (dlg.ownerWindow) dlg.ownerWindow.setMachineShowEnclosure(checked)
            }
            CheckBox {
                id: showToolCheck
                text: Lang.t("显示刀具")
                checked: true
                font.pixelSize: 12
                font.family: Theme.fontFamily
                onToggled: if (dlg.ownerWindow) dlg.ownerWindow.setMachineShowTool(checked)
            }
            CheckBox {
                id: showStockCheck
                text: Lang.t("显示毛坯")
                checked: true
                font.pixelSize: 12
                font.family: Theme.fontFamily
                onToggled: if (dlg.ownerWindow) dlg.ownerWindow.setMachineShowStock(checked)
            }
            CheckBox {
                id: showWorkpieceCheck
                text: "显示工件模型"
                checked: true
                font.pixelSize: 12
                font.family: Theme.fontFamily
                onToggled: if (dlg.ownerWindow) dlg.ownerWindow.setMachineShowWorkpiece(checked)
            }
        }

        Item { Layout.fillHeight: true }

        Text {
            Layout.fillWidth: true
            visible: !dlg.machineLoaded()
            text: Lang.t("请先加载机床，再开始仿真。")
            color: dlg.mutedColor
            font.pixelSize: 11
            font.family: Theme.fontFamily
        }

        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            CheckBox {
                text: "碰撞检查"
                checked: dlg.ownerWindow ? dlg.ownerWindow.collisionEnabled : true
                onToggled: if (dlg.ownerWindow) dlg.ownerWindow.collisionEnabled = checked
                ToolTip.visible: hovered
                ToolTip.text: "需要毛坯。夹具使用项目树中的 STL，杆柄按刀号匹配。"
            }
            Item { Layout.fillWidth: true }
            DialogButton {
                text: Lang.t("关闭")
                onClicked: dlg.close()
            }
            DialogButton {
                text: Lang.t("开始仿真")
                primary: true
                opacity: dlg.ready() ? 1.0 : 0.45
                onClicked: dlg.startSimulation()
            }
        }
    }

    FileDialog {
        id: machineFileDialog
        parentWindow: dlg
        title: Lang.t("选择机床文件")
        fileMode: FileDialog.OpenFile
        nameFilters: [Lang.t("qmch 机床 (*.qmch)")]
        onAccepted: {
            dlg.qmchUrl = selectedFile
            dlg.refreshMachines()
        }
    }

    FileDialog {
        id: ncFileDialog
        parentWindow: dlg
        title: Lang.t("选择 NC 程序")
        fileMode: FileDialog.OpenFile
        nameFilters: [
            "NC 程序 (*.h *.H *.i *.I *.hc *.nc *.NC *.tap *.TAP *.gcode *.ngc *.txt)",
            "海德汉 (*.h *.H *.i *.I *.hc)",
            "标准 G 代码 (*.nc *.NC *.tap *.TAP *.gcode *.ngc *.txt)",
            "所有文件 (*)"
        ]
        onAccepted: dlg.ncUrl = selectedFile
    }

    FileDialog {
        id: blankFileDialog
        parentWindow: dlg
        title: Lang.t("选择毛坯 STL")
        fileMode: FileDialog.OpenFile
        nameFilters: [Lang.t("STL 模型 (*.stl *.STL)")]
        onAccepted: dlg.blankUrl = selectedFile
    }

    FileDialog {
        id: workpieceFileDialog
        parentWindow: dlg
        title: "选择工件模型 STL"
        fileMode: FileDialog.OpenFile
        nameFilters: ["STL 模型 (*.stl *.STL)"]
        onAccepted: {
            dlg.workpieceUrl = selectedFile
            if (dlg.ownerWindow)
                dlg.ownerWindow.setMachineWorkpiece(selectedFile)
        }
    }
}
