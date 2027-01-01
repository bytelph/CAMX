import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtQuick.Dialogs
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// NC 文件仿真对话框：手动选择 NC 程序与毛坯 STL，然后启动材料去除仿真。
// 默认 Φ33×50 平底刀，可设置 D（直径）、L（长度）、R（底部圆角）；NC 不限制行数（全文件解析）。
// 由 CamxWindow 以 ownerWindow 绑定主窗口，首次打开时在主窗口中央弹出。
Window {
    id: dlg
    title: Lang.t("NC 文件仿真")
    flags: Qt.Dialog | Qt.WindowTitleHint | Qt.WindowCloseButtonHint
    modality: Qt.WindowModal
    transientParent: ownerWindow
    color: "#f2f3f5"
    visible: false

    width: 720
    height: 700
    minimumWidth: 640
    minimumHeight: 660

    property var ownerWindow: null
    property url ncUrl: ""
    property url blankUrl: ""
    // 毛坯设定：0 = 导入 STL，1 = 参数生成方块（长/宽/高，顶面中心在原点、Z 轴朝上）
    property int blankMode: 0
    property string blankError: ""
    // 选中 NC 文件后的自动解析结果(多方言解析模块:标准 G 代码 / 海德汉等)
    property bool ncParseOk: false
    property bool ncHasRotary: false
    property string ncParseInfo: ""
    property string ncParseError: ""

    readonly property color textColor: "#2b3038"
    readonly property color mutedColor: "#6b7280"
    readonly property color lineColor: "#c8ccd2"
    readonly property color accentBlue: "#2f6fd0"

    function displayPath(u) {
        if (!u || u.toString() === "") return ""
        var s = u.toString()
        if (s.indexOf("file:///") === 0) s = s.substring(8)
        try { s = decodeURIComponent(s) } catch (e) { }
        return s
    }

    function toolSpecValid(dText, lText, rText) {
        var d = parseFloat(dText)
        var l = parseFloat(lText)
        var r = parseFloat(rText)
        return isFinite(d) && d > 0 && isFinite(l) && l > 0
               && isFinite(r) && r >= 0 && r <= d * 0.5 + 1e-6
    }

    function toolValid() {
        return toolSpecValid(diameterField.text, lengthField.text, cornerField.text)
               && toolSpecValid(diameter2Field.text, length2Field.text, corner2Field.text)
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

    // 选中 NC 文件后立即用 src/Nc 多方言解析模块自动识别并解析。
    function parseSelectedNc() {
        ncParseOk = false
        ncHasRotary = false
        ncParseInfo = ""
        ncParseError = ""
        if (ncUrl.toString() === "") return
        if (typeof NcParser === "undefined" || !NcParser) {
            ncParseError = "NC 解析模块不可用"
            return
        }
        var res = NcParser.parseFile(ncUrl.toString())
        if (!res || res.ok !== true) {
            ncParseError = (res && res.error) ? res.error : "NC 解析失败"
            return
        }
        ncParseOk = true
        ncHasRotary = res.hasRotaryMotion === true
        var s = res.dialectName || res.dialect || "NC"
        if (res.blockCount > 0) s += " · " + res.blockCount + " 段"
        if (res.unsupported > 0) s += " · 未支持 " + res.unsupported
        if (ncHasRotary) s += " · 含旋转轴（将使用机床仿真）"
        ncParseInfo = s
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
        return ncUrl.toString() !== "" && blankValid()
               && toolValid() && ncParseOk
    }

    function open() {
        if (ncUrl.toString() !== "")
            parseSelectedNc()
        if (ownerWindow) {
            x = ownerWindow.x + Math.round((ownerWindow.width - width) / 2)
            y = ownerWindow.y + Math.round((ownerWindow.height - height) / 2)
        }
        visible = true
        raise()
        requestActivate()
    }

    function startSimulation() {
        if (!ready()) return
        var blank = effectiveBlankUrl()
        if (blank === "")
            return
        if (ncHasRotary && ownerWindow && ownerWindow.openMachineSimulationForProgram) {
            // 多轴程序(如海德汉 A/C)走机床仿真对话框(预填 NC/毛坯/当前机床)。
            var nc = ncUrl.toString()
            close()
            ownerWindow.openMachineSimulationForProgram(nc, blank)
            return
        }
        ownerWindow.runNcMillingDemo(ncUrl, blank,
                                     parseFloat(diameterField.text),
                                     parseFloat(lengthField.text),
                                     parseFloat(cornerField.text),
                                     parseFloat(diameter2Field.text),
                                     parseFloat(length2Field.text),
                                     parseFloat(corner2Field.text))
        close()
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
        spacing: 12

        Text {
            text: Lang.t("NC 程序")
            color: dlg.textColor
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            TextField {
                id: ncField
                Layout.fillWidth: true
                height: 30
                text: dlg.displayPath(dlg.ncUrl)
                readOnly: true
                selectByMouse: true
                placeholderText: Lang.t("请选择 .nc / .h / .tap / .gcode 程序（标准 G 代码 / 海德汉）")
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
        Text {
            Layout.fillWidth: true
            visible: dlg.ncUrl.toString() !== ""
                     && (dlg.ncParseInfo !== "" || dlg.ncParseError !== "")
            text: dlg.ncParseError !== "" ? "解析失败：" + dlg.ncParseError : dlg.ncParseInfo
            color: dlg.ncParseError !== "" ? "#d9534f"
                   : (dlg.ncHasRotary ? "#b45309" : dlg.mutedColor)
            font.pixelSize: 11
            font.family: Theme.fontFamily
            wrapMode: Text.WordWrap
        }

        Text {
            text: Lang.t("毛坯设定")
            color: dlg.textColor
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 16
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
            visible: dlg.blankMode === 0
            TextField {
                id: blankField
                Layout.fillWidth: true
                height: 30
                text: dlg.displayPath(dlg.blankUrl)
                readOnly: true
                selectByMouse: true
                placeholderText: Lang.t("请选择毛坯 .stl 文件")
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
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 12
            visible: dlg.blankMode === 1

            ColumnLayout {
                Layout.fillWidth: true
                spacing: 4
                Text {
                    text: "长度 X (mm)"
                    color: dlg.mutedColor
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                }
                TextField {
                    id: boxLengthField
                    Layout.fillWidth: true
                    height: 30
                    text: "100"
                    selectByMouse: true
                    color: dlg.textColor
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    verticalAlignment: TextInput.AlignVCenter
                    leftPadding: 8
                    rightPadding: 8
                    inputMethodHints: Qt.ImhFormattedNumbersOnly
                    onTextChanged: dlg.blankError = ""
                    background: Rectangle {
                        radius: 3
                        color: "#ffffff"
                        border.color: boxLengthField.activeFocus ? dlg.accentBlue : dlg.lineColor
                        border.width: 1
                    }
                }
            }
            ColumnLayout {
                Layout.fillWidth: true
                spacing: 4
                Text {
                    text: "宽度 Y (mm)"
                    color: dlg.mutedColor
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                }
                TextField {
                    id: boxWidthField
                    Layout.fillWidth: true
                    height: 30
                    text: "60"
                    selectByMouse: true
                    color: dlg.textColor
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    verticalAlignment: TextInput.AlignVCenter
                    leftPadding: 8
                    rightPadding: 8
                    inputMethodHints: Qt.ImhFormattedNumbersOnly
                    onTextChanged: dlg.blankError = ""
                    background: Rectangle {
                        radius: 3
                        color: "#ffffff"
                        border.color: boxWidthField.activeFocus ? dlg.accentBlue : dlg.lineColor
                        border.width: 1
                    }
                }
            }
            ColumnLayout {
                Layout.fillWidth: true
                spacing: 4
                Text {
                    text: "高度 Z (mm)"
                    color: dlg.mutedColor
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                }
                TextField {
                    id: boxHeightField
                    Layout.fillWidth: true
                    height: 30
                    text: "20"
                    selectByMouse: true
                    color: dlg.textColor
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    verticalAlignment: TextInput.AlignVCenter
                    leftPadding: 8
                    rightPadding: 8
                    inputMethodHints: Qt.ImhFormattedNumbersOnly
                    onTextChanged: dlg.blankError = ""
                    background: Rectangle {
                        radius: 3
                        color: "#ffffff"
                        border.color: boxHeightField.activeFocus ? dlg.accentBlue : dlg.lineColor
                        border.width: 1
                    }
                }
            }
        }
        Text {
            Layout.fillWidth: true
            visible: dlg.blankMode === 1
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
            color: "#d9534f"
            font.pixelSize: 11
            font.family: Theme.fontFamily
            wrapMode: Text.WordWrap
        }

        Text {
            text: Lang.t("T1 刀具参数（NC 中 T1 / 默认刀具）")
            color: dlg.textColor
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 12

            ColumnLayout {
                Layout.fillWidth: true
                spacing: 4
                Text {
                    text: Lang.t("直径 D (mm)")
                    color: dlg.mutedColor
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                }
                TextField {
                    id: diameterField
                    Layout.fillWidth: true
                    height: 30
                    text: "33.0"
                    selectByMouse: true
                    color: dlg.textColor
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    verticalAlignment: TextInput.AlignVCenter
                    leftPadding: 8
                    rightPadding: 8
                    inputMethodHints: Qt.ImhFormattedNumbersOnly
                    background: Rectangle {
                        radius: 3
                        color: "#ffffff"
                        border.color: diameterField.activeFocus ? dlg.accentBlue : dlg.lineColor
                        border.width: 1
                    }
                }
            }

            ColumnLayout {
                Layout.fillWidth: true
                spacing: 4
                Text {
                    text: Lang.t("长度 L (mm)")
                    color: dlg.mutedColor
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                }
                TextField {
                    id: lengthField
                    Layout.fillWidth: true
                    height: 30
                    text: "50.0"
                    selectByMouse: true
                    color: dlg.textColor
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    verticalAlignment: TextInput.AlignVCenter
                    leftPadding: 8
                    rightPadding: 8
                    inputMethodHints: Qt.ImhFormattedNumbersOnly
                    background: Rectangle {
                        radius: 3
                        color: "#ffffff"
                        border.color: lengthField.activeFocus ? dlg.accentBlue : dlg.lineColor
                        border.width: 1
                    }
                }
            }

            ColumnLayout {
                Layout.fillWidth: true
                spacing: 4
                Text {
                    text: Lang.t("底部圆角 R (mm)")
                    color: dlg.mutedColor
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                }
                TextField {
                    id: cornerField
                    Layout.fillWidth: true
                    height: 30
                    text: "0.0"
                    selectByMouse: true
                    color: dlg.textColor
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    verticalAlignment: TextInput.AlignVCenter
                    leftPadding: 8
                    rightPadding: 8
                    inputMethodHints: Qt.ImhFormattedNumbersOnly
                    background: Rectangle {
                        radius: 3
                        color: "#ffffff"
                        border.color: cornerField.activeFocus ? dlg.accentBlue : dlg.lineColor
                        border.width: 1
                    }
                }
            }

            ColumnLayout {
                Layout.preferredWidth: 86
                spacing: 4
                Text {
                    text: Lang.t("刀具类型")
                    color: dlg.mutedColor
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                }
                Text {
                    Layout.fillWidth: true
                    height: 30
                    verticalAlignment: Text.AlignVCenter
                    text: dlg.toolTypeText()
                    color: dlg.toolValid() ? dlg.textColor : "#d9534f"
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                }
            }
        }
        Text {
            Layout.fillWidth: true
            visible: !dlg.toolValid()
            text: Lang.t("参数无效：需满足 D > 0、L > 0、0 ≤ R ≤ D/2（R=0 平底刀，R=D/2 球头刀）")
            color: "#d9534f"
            font.pixelSize: 11
            font.family: Theme.fontFamily
            wrapMode: Text.WordWrap
        }
        Text {
            Layout.fillWidth: true
            text: Lang.t("R 为圆柱下端的圆角半径：R=0 为平底刀，R=D/2 为球头刀，中间为圆角刀。")
            color: dlg.mutedColor
            font.pixelSize: 11
            font.family: Theme.fontFamily
            wrapMode: Text.WordWrap
        }
        Text {
            text: Lang.t("T2 刀具参数（NC 中出现 T2 / M06 换刀时使用）")
            color: dlg.textColor
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 10

            Text {
                text: Lang.t("直径 D (mm)")
                color: dlg.mutedColor
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }
            TextField {
                id: diameter2Field
                Layout.preferredWidth: 100
                height: 30
                text: "2.0"
                selectByMouse: true
                color: dlg.textColor
                font.pixelSize: 12
                font.family: Theme.fontFamily
                verticalAlignment: TextInput.AlignVCenter
                leftPadding: 8
                rightPadding: 8
                inputMethodHints: Qt.ImhFormattedNumbersOnly
                background: Rectangle {
                    radius: 3
                    color: "#ffffff"
                    border.color: diameter2Field.activeFocus ? dlg.accentBlue : dlg.lineColor
                    border.width: 1
                }
            }
            Text {
                text: Lang.t("长度 L (mm)")
                color: dlg.mutedColor
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }
            TextField {
                id: length2Field
                Layout.preferredWidth: 100
                height: 30
                text: "10.0"
                selectByMouse: true
                color: dlg.textColor
                font.pixelSize: 12
                font.family: Theme.fontFamily
                verticalAlignment: TextInput.AlignVCenter
                leftPadding: 8
                rightPadding: 8
                inputMethodHints: Qt.ImhFormattedNumbersOnly
                background: Rectangle {
                    radius: 3
                    color: "#ffffff"
                    border.color: length2Field.activeFocus ? dlg.accentBlue : dlg.lineColor
                    border.width: 1
                }
            }
            Text {
                text: Lang.t("底部圆角 R (mm)")
                color: dlg.mutedColor
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }
            TextField {
                id: corner2Field
                Layout.preferredWidth: 100
                height: 30
                text: "0.0"
                selectByMouse: true
                color: dlg.textColor
                font.pixelSize: 12
                font.family: Theme.fontFamily
                verticalAlignment: TextInput.AlignVCenter
                leftPadding: 8
                rightPadding: 8
                inputMethodHints: Qt.ImhFormattedNumbersOnly
                background: Rectangle {
                    radius: 3
                    color: "#ffffff"
                    border.color: corner2Field.activeFocus ? dlg.accentBlue : dlg.lineColor
                    border.width: 1
                }
            }
            Text {
                Layout.fillWidth: true
                text: dlg.toolTypeFor(diameter2Field.text, corner2Field.text)
                color: dlg.toolValid() ? dlg.textColor : "#d9534f"
                font.pixelSize: 12
                font.family: Theme.fontFamily
            }
        }
        Text {
            Layout.fillWidth: true
            text: Lang.t("不限制 NC 行数，整个文件都会参与仿真。1 mm 精度下完整 NC 可能运行数十分钟；")
                  + Lang.t("可在「仿真 → 精度」中选择 2 mm 以加快速度。")
            color: dlg.mutedColor
            font.pixelSize: 11
            font.family: Theme.fontFamily
            lineHeight: 1.25
            wrapMode: Text.WordWrap
        }

        Item { Layout.fillHeight: true }

        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            CheckBox {
                id: collisionCheck
                text: "碰撞检查"
                checked: dlg.ownerWindow ? dlg.ownerWindow.collisionEnabled : true
                onToggled: if (dlg.ownerWindow) dlg.ownerWindow.collisionEnabled = checked
                ToolTip.visible: hovered
                ToolTip.text: "按项目刀号读取刀杆、刀柄，夹具使用项目树中的 STL。快移和主轴停转时仅检测。"
            }
            CheckBox {
                text: "碰撞暂停"
                enabled: collisionCheck.checked && dlg.ownerWindow && !dlg.ownerWindow.simulationFinalOnly
                checked: dlg.ownerWindow ? dlg.ownerWindow.pauseOnContact : false
                onToggled: dlg.ownerWindow.pauseOnContact = checked
            }
            CheckBox {
                text: "按进给播放"
                enabled: dlg.ownerWindow && !dlg.ownerWindow.simulationFinalOnly
                checked: dlg.ownerWindow ? dlg.ownerWindow.feedPlayback : false
                onToggled: dlg.ownerWindow.feedPlayback = checked
                ToolTip.visible: hovered
                ToolTip.text: "按 F 值播放，快移按 12000 mm/min，未指定 F 时按 1200 mm/min。未勾选时加速演示。"
            }
            Item { Layout.fillWidth: true }
            DialogButton {
                text: Lang.t("取消")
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
        id: ncFileDialog
        parentWindow: dlg
        title: Lang.t("选择 NC 程序")
        fileMode: FileDialog.OpenFile
        nameFilters: [
            "NC 程序 (*.h *.H *.i *.I *.hc *.HC *.nc *.NC *.tap *.TAP *.gcode *.GCODE *.ngc *.txt *.TXT *.iso *.mpf)",
            "海德汉 (*.h *.H *.i *.I *.hc *.HC)",
            "标准 G 代码 (*.nc *.NC *.tap *.TAP *.gcode *.GCODE *.ngc *.txt *.iso *.mpf)",
            "所有文件 (*)"
        ]
        onAccepted: {
            dlg.ncUrl = selectedFile
            dlg.parseSelectedNc()
        }
    }

    FileDialog {
        id: blankFileDialog
        parentWindow: dlg
        title: Lang.t("选择毛坯 STL")
        fileMode: FileDialog.OpenFile
        nameFilters: [
            Lang.t("STL 文件 (*.stl)"),
            Lang.t("所有文件 (*)")
        ]
        onAccepted: dlg.blankUrl = selectedFile
    }
}
