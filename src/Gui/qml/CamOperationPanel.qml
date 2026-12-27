import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// CAM 工序参数面板：悬浮在 3D 视口右上角，显示当前工序的刀具/切削/工艺参数。
//   底部「生成刀路」把面板中的参数提交给 CamController（内核重新计算 CL 刀路）；
//   「导出 NC」由窗口调用后处理器输出 G 代码。字段按工序类型（铣削 / 钻孔）动态生成。
Rectangle {
    id: panel

    property var cam: null            // CamController（由 CamxWindow 注入）
    property bool dismissed: false    // 用户点「×」关闭后隐藏；切换工序时重新展开
    signal exportNcRequested()        // 「导出 NC」：由窗口弹出保存对话框
    readonly property var op: cam ? cam.currentOperation : ({})
    readonly property bool drilling: op.isDrilling === true

    visible: cam !== null && cam.currentOperationId !== "" && !dismissed
    width: 300
    height: Math.min(contentHeight + 20, parent ? parent.height - 24 : 520)
    radius: 6
    color: "#f7f8fa"
    border.color: Qt.rgba(0, 0, 0, 0.18)
    border.width: 1
    clip: true

    // 字段模型：由 reload() 按当前工序参数生成；字段值在提交时从输入框读回。
    property var fields: []
    property real contentHeight: column.implicitHeight

    function rounded(value, digits) {
        var scale = Math.pow(10, digits)
        return Math.round(value * scale) / scale
    }

    function addField(key, label, value) {
        var list = panel.fields
        list.push({ key: key, label: label, value: rounded(value, 3) })
        panel.fields = list
    }

    // 从 cam.currentOperation 重新载入字段（C++ 保证参数已按刀路生成结果归一化）。
    function reload() {
        if (!cam || cam.currentOperationId === "")
            return
        var o = cam.currentOperation
        var list = []
        panel.fields = list

        addField("toolDiameter", "刀具直径 D (mm)", o.toolDiameter)
        addField("feed", "进给速度 (mm/min)", o.feed)
        addField("spindle", "主轴转速 (rpm)", o.spindle)

        if (o.isDrilling === true) {
            addField("topZ", "孔口顶面 Z (mm)", o.topZ)
            addField("bottomZ", "孔底 Z (mm)", o.bottomZ)
            addField("safeZ", "安全平面 Z (mm)", o.safeZ)
            addField("clearanceZ", "初始/退刀 Z (mm)", o.clearanceZ)
            addField("peckDepth", "啄钻深度 (mm)", o.peckDepth)
            addField("dwell", "孔底暂停 (s)", o.dwell)
        } else {
            addField("stepover", "步距 (mm)", o.stepover)
            addField("stepdown", "层深 (mm)", o.stepdown)
            addField("stockAllowanceXY", "XY 余量 (mm)", o.stockAllowanceXY)
            addField("stockAllowanceZ", "Z 余量 (mm)", o.stockAllowanceZ)
            addField("topZ", "加工顶面 Z (mm)", o.topZ)
            addField("bottomZ", "加工底面 Z (mm)", o.bottomZ)
            addField("safeZ", "安全平面 Z (mm)", o.safeZ)
            addField("clearanceZ", "初始/退刀 Z (mm)", o.clearanceZ)
            addField("leadInLength", "进刀长度 (mm)", o.leadInLength)
            addField("leadOutLength", "退刀长度 (mm)", o.leadOutLength)
            if (o.type >= 0 && o.type <= 2)
                addField("cutAngleDeg", "切削角度 (°)", o.cutAngleDeg)
        }

        cannedBox.checked = o.useCannedCycle === true
    }

    // 读取面板当前值 → CamController.generateWithParameters 的参数表。
    function collect() {
        var values = {}
        for (var i = 0; i < fieldRepeater.count; i++) {
            var item = fieldRepeater.itemAt(i)
            if (!item)
                continue
            var v = item.value()
            if (isFinite(v))
                values[item.fieldKey] = v
        }
        if (panel.drilling)
            values.useCannedCycle = cannedBox.checked
        return values
    }

    function generate() {
        if (!cam)
            return
        cam.generateWithParameters(panel.collect())
    }

    Connections {
        target: panel.cam
        ignoreUnknownSignals: true
        function onCurrentOperationChanged() {
            panel.dismissed = false
            panel.reload()
        }
    }

    Component.onCompleted: reload()

    // 关闭按钮
    Rectangle {
        id: closeButton
        anchors.top: parent.top
        anchors.right: parent.right
        anchors.topMargin: 6
        anchors.rightMargin: 6
        width: 20
        height: 20
        radius: 3
        color: closeMouse.containsMouse ? "#e8ebef" : "transparent"
        z: 2

        Text {
            anchors.centerIn: parent
            text: "×"
            color: "#6b7280"
            font.pixelSize: 15
            font.family: Theme.fontFamily
        }
        MouseArea {
            id: closeMouse
            anchors.fill: parent
            hoverEnabled: true
            cursorShape: Qt.PointingHandCursor
            onClicked: panel.dismissed = true
        }
    }

    Flickable {
        id: flick
        anchors.fill: parent
        anchors.margins: 10
        anchors.topMargin: 8
        contentWidth: width
        contentHeight: column.implicitHeight
        clip: true
        ScrollBar.vertical: ScrollBar { }

        Column {
            id: column
            width: flick.width
            spacing: 6

            // 标题：工序名 + 状态
            Item {
                width: parent.width
                height: 40

                Text {
                    anchors.left: parent.left
                    anchors.right: parent.right
                    anchors.rightMargin: 24
                    anchors.top: parent.top
                    text: panel.op.name ? Lang.td(panel.op.name) : ""
                    color: "#1a1a1a"
                    font.pixelSize: 13
                    font.bold: true
                    font.family: Theme.fontFamily
                    elide: Text.ElideRight
                }
                Text {
                    anchors.left: parent.left
                    anchors.top: parent.top
                    anchors.topMargin: 18
                    text: (panel.op.typeName ? Lang.td(panel.op.typeName) : "") +
                          " · " + (panel.op.stateText ? Lang.td(panel.op.stateText) : "")
                    color: "#6b7280"
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                    elide: Text.ElideRight
                    width: parent.width - 24
                }
            }

            Repeater {
                id: fieldRepeater
                model: panel.fields
                delegate: Item {
                    width: column.width
                    height: 26
                    property string fieldKey: modelData.key
                    function value() { return parseFloat(form.text) }

                    FormRow {
                        id: form
                        anchors.fill: parent
                        label: Lang.t(modelData.label)
                        labelWidth: 128
                        text: modelData.value
                    }
                }
            }

            // 钻孔：固定循环开关
            CheckBox {
                id: cannedBox
                visible: panel.drilling
                text: Lang.t("使用固定循环 (G81/G83)")
                font.pixelSize: 12
                font.family: Theme.fontFamily
                checked: true
            }

            // 操作按钮
            Row {
                width: parent.width
                height: 32
                spacing: 8

                Rectangle {
                    width: (parent.width - 8) * 0.58
                    height: parent.height
                    radius: 4
                    color: generateMouse.pressed ? "#245aa8"
                           : (generateMouse.containsMouse ? "#3579d8" : "#2f6fd0")

                    Text {
                        anchors.centerIn: parent
                        text: Lang.t("生成刀路")
                        color: "#ffffff"
                        font.pixelSize: 12
                        font.bold: true
                        font.family: Theme.fontFamily
                    }
                    MouseArea {
                        id: generateMouse
                        anchors.fill: parent
                        hoverEnabled: true
                        cursorShape: Qt.PointingHandCursor
                        onClicked: panel.generate()
                    }
                }

                Rectangle {
                    width: (parent.width - 8) * 0.42
                    height: parent.height
                    radius: 4
                    color: ncMouse.pressed ? "#e2e6eb" : (ncMouse.containsMouse ? "#f0f2f5" : "#ffffff")
                    border.color: "#c8ccd2"
                    border.width: 1

                    Text {
                        anchors.centerIn: parent
                        text: Lang.t("导出 NC")
                        color: "#2b3038"
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                    }
                    MouseArea {
                        id: ncMouse
                        anchors.fill: parent
                        hoverEnabled: true
                        cursorShape: Qt.PointingHandCursor
                        onClicked: panel.exportNcRequested()
                    }
                }
            }

            // 最近一次操作结果（生成成功/失败原因）
            Text {
                width: parent.width
                text: panel.cam ? Lang.td(panel.cam.status) : ""
                visible: text.length > 0
                color: "#6b7280"
                font.pixelSize: 11
                font.family: Theme.fontFamily
                wrapMode: Text.Wrap
                lineHeight: 1.25
            }

            Item { width: 1; height: 4 }
        }
    }
}
