import QtQuick
import QtQuick.Controls
import QtQuick.Window
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 「加工坐标系」对话框（三面法）：
//   选择创建策略（三面法）→ 依次在 3D 视图拾取 3 个面：
//   第一面法向 → X 轴，第二面法向 → Y 轴，第三面法向 → Z 轴，三面的交点为坐标原点。
//   确定后由主窗口登记树节点（几何体 → 加工坐标系 → MCS1）并在 3D 视图显示坐标系三轴。
// 无边框浮动窗口、始终置顶、非模态（拾取时需要与 3D 视图交互）。
Window {
    id: dlg
    title: Lang.t("加工坐标系")
    flags: Qt.Window | Qt.FramelessWindowHint | Qt.WindowStaysOnTopHint
    color: "#f2f3f5"
    visible: false
    width: 440
    height: 700
    minimumWidth: 400
    minimumHeight: 640

    property var ownerWindow: null   // 主文档窗口（CamxWindow），用于居中与回调
    property var viewport: null      // 主 3D 视口（Viewport 包装），经 gfxViewport 访问 GraphicsViewport
    property bool centered: false

    // 创建策略（目前只有三面法；结构上预留后续策略）
    property var strategies: [
        {
            name: "三面法",
            desc: "依次选择三个两两垂直的平面：第一面法向 → X 轴，第二面法向 → Y 轴，第三面法向 → Z 轴，三面交点为坐标原点"
        }
    ]
    property int strategyIndex: 0

    // 已拾取的面（3 项）：{ picked: bool, normal: [x,y,z], point: [x,y,z] }
    property var faces: [
        { picked: false, normal: [], point: [] },
        { picked: false, normal: [], point: [] },
        { picked: false, normal: [], point: [] }
    ]
    // 当前正在等待拾取的面下标（0..2；-1 = 未在拾取）
    property int activePick: -1
    // 拾取错误提示
    property string errorText: ""

    readonly property color lineColor: "#dde1e6"
    readonly property color textColor: "#2b3038"
    readonly property color accentBlue: "#2f6fd0"

    // 三面都拾取后计算坐标系：{ valid, error, origin, x, y, z, thirdFlipped }
    readonly property var result: dlg.computeMcs()

    // 底层 OCCT 视口（GraphicsViewport）；未就绪时为 null
    function gfxViewport() {
        return (dlg.viewport && dlg.viewport.gfxViewport) ? dlg.viewport.gfxViewport : null
    }

    function emptyFace() {
        return { picked: false, normal: [], point: [] }
    }

    // —— 向量工具（JS 对象 {x,y,z}）——
    function vec(list) { return { x: Number(list[0]), y: Number(list[1]), z: Number(list[2]) } }
    function dot(a, b) { return a.x * b.x + a.y * b.y + a.z * b.z }
    function cross(a, b) {
        return {
            x: a.y * b.z - a.z * b.y,
            y: a.z * b.x - a.x * b.z,
            z: a.x * b.y - a.y * b.x
        }
    }
    function length(a) { return Math.sqrt(dot(a, a)) }
    function normalize(a) {
        var l = length(a)
        if (l < 1e-9) return { x: 0, y: 0, z: 0 }
        return { x: a.x / l, y: a.y / l, z: a.z / l }
    }
    function sub(a, b) { return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z } }
    function scale(a, s) { return { x: a.x * s, y: a.y * s, z: a.z * s } }
    function add(a, b) { return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z } }
    function toList(a) { return [a.x, a.y, a.z] }
    function fmt(a) {
        if (!a) return ""
        return "(" + a.x.toFixed(3) + ", " + a.y.toFixed(3) + ", " + a.z.toFixed(3) + ")"
    }
    function fmtList(list) {
        if (!list || list.length < 3) return ""
        return "(" + Number(list[0]).toFixed(3) + ", " + Number(list[1]).toFixed(3)
                + ", " + Number(list[2]).toFixed(3) + ")"
    }

    // 三面法：X = 第一面法向；Y = 第二面法向（对 X 正交化）；Z = X×Y（右手系）。
    // 原点 = 三个平面的交点（Cramer 法则：n_i · p = d_i）。
    function computeMcs() {
        if (!dlg.faces[0].picked || !dlg.faces[1].picked || !dlg.faces[2].picked)
            return null
        var n1 = normalize(vec(dlg.faces[0].normal))
        var n2 = normalize(vec(dlg.faces[1].normal))
        var n3 = normalize(vec(dlg.faces[2].normal))
        if (length(n1) < 0.5 || length(n2) < 0.5 || length(n3) < 0.5)
            return { valid: false, error: Lang.t("面法向无效") }
        var tol = 0.05   // 允许约 3° 偏差
        if (Math.abs(dot(n1, n2)) > tol)
            return { valid: false, error: Lang.t("第一面与第二面不垂直") }
        if (Math.abs(dot(n1, n3)) > tol || Math.abs(dot(n2, n3)) > tol)
            return { valid: false, error: Lang.t("三个面需两两垂直") }

        var x = n1
        var y = normalize(sub(n2, scale(x, dot(n2, x))))
        if (length(y) < 0.5)
            return { valid: false, error: Lang.t("第一面与第二面不垂直") }
        var z = normalize(cross(x, y))

        var p1 = vec(dlg.faces[0].point)
        var p2 = vec(dlg.faces[1].point)
        var p3 = vec(dlg.faces[2].point)
        var d1 = dot(n1, p1)
        var d2 = dot(n2, p2)
        var d3 = dot(n3, p3)
        var det = dot(n1, cross(n2, n3))
        if (Math.abs(det) < 1e-6)
            return { valid: false, error: Lang.t("三个面没有唯一交点") }
        var o = scale(add(add(scale(cross(n2, n3), d1),
                              scale(cross(n3, n1), d2)),
                          scale(cross(n1, n2), d3)), 1 / det)
        return {
            valid: true,
            error: "",
            origin: o,
            x: x,
            y: y,
            z: z,
            thirdFlipped: dot(n3, z) < 0
        }
    }

    // 系统默认名称：MCS1 / MCS2 …
    function defaultName() {
        var n = 1
        if (dlg.ownerWindow && dlg.ownerWindow.mcsNodes)
            n = dlg.ownerWindow.mcsNodes.length + 1
        return "MCS" + n
    }

    function reset() {
        dlg.faces = [dlg.emptyFace(), dlg.emptyFace(), dlg.emptyFace()]
        dlg.activePick = -1
        dlg.errorText = ""
        dlg.strategyIndex = 0
        nameField.text = dlg.defaultName()
    }

    // 点击某一面的「拾取」：进入一次性平面拾取模式
    function pickFace(index) {
        var g = dlg.gfxViewport()
        if (!g) return
        dlg.errorText = ""
        dlg.activePick = index
        g.startFacePick()
    }

    // 收到渲染线程的平面拾取结果：写入对应面并刷新计算结果
    function handleFacePicked(face) {
        var idx = dlg.activePick
        if (idx < 0)
            return
        dlg.activePick = -1
        if (!face || !face.ok) {
            dlg.errorText = (face && face.error) ? face.error : Lang.t("拾取失败，请重试")
            return
        }
        var arr = dlg.faces.slice()
        arr[idx] = { picked: true, normal: face.normal, point: face.point }
        dlg.faces = arr
        dlg.errorText = ""
    }

    function faceStatus(index) {
        if (dlg.activePick === index)
            return Lang.t("请在 3D 视图点击平面…")
        var f = dlg.faces[index]
        if (f && f.picked)
            return Lang.t("法向") + " " + fmtList(f.normal)
        return Lang.t("未拾取")
    }

    // 确定：创建坐标系（树节点 + 3D 三轴显示）并关闭
    function confirm() {
        var r = dlg.result
        if (!r || !r.valid)
            return
        var name = nameField.text.trim()
        if (name === "")
            name = dlg.defaultName()
        var g = dlg.gfxViewport()
        if (g) g.cancelFacePick()
        if (dlg.ownerWindow && dlg.ownerWindow.createMcsNode) {
            dlg.ownerWindow.createMcsNode({
                name: name,
                origin: toList(r.origin),
                xAxis: toList(r.x),
                yAxis: toList(r.y),
                zAxis: toList(r.z)
            })
        }
        dlg.close()
    }

    // 取消：解除拾取模式并关闭
    function cancel() {
        var g = dlg.gfxViewport()
        if (g) g.cancelFacePick()
        dlg.activePick = -1
        dlg.close()
    }

    // 首次打开相对主窗口居中（并夹在屏幕可用区域内），之后保留用户拖动的位置
    function open() {
        if (!dlg.centered && dlg.ownerWindow) {
            var x = Math.round(dlg.ownerWindow.x + (dlg.ownerWindow.width - dlg.width) / 2)
            var y = Math.round(dlg.ownerWindow.y + (dlg.ownerWindow.height - dlg.height) / 2)
            var avail = dlg.screen ? dlg.screen.availableGeometry : null
            if (avail) {
                x = Math.max(avail.x + 8, Math.min(x, avail.x + avail.width - dlg.width - 8))
                y = Math.max(avail.y + 8, Math.min(y, avail.y + avail.height - dlg.height - 8))
            }
            dlg.x = x
            dlg.y = y
            dlg.centered = true
        }
        dlg.reset()
        dlg.show()
        dlg.raise()
        dlg.requestActivate()
    }

    // 关闭时解除仍处于待命状态的拾取模式，避免视口残留「点击即拾取」
    onVisibleChanged: {
        if (!dlg.visible) {
            var g = dlg.gfxViewport()
            if (g) g.cancelFacePick()
            dlg.activePick = -1
        } else {
            WindowController.applyWindowCorners(dlg)
        }
    }

    // 拾取结果经 facePicked 写回（目标随 gfxViewport 就绪而建立）
    Connections {
        target: dlg.gfxViewport()
        function onFacePicked(face) { dlg.handleFacePicked(face) }
    }

    // Esc 关闭
    Shortcut {
        sequence: StandardKey.Cancel
        context: Qt.WindowShortcut
        onActivated: dlg.cancel()
    }

    // —— 小节标题：蓝色 ▾ + 粗体标题 + 下分隔线 ——
    component SectionHeader: Item {
        property string title: ""
        width: parent ? parent.width : 0
        height: 20

        Text {
            anchors.left: parent.left
            anchors.verticalCenter: parent.verticalCenter
            text: "▾"
            color: dlg.accentBlue
            font.pixelSize: 11
            font.bold: true
            font.family: Theme.fontFamily
        }
        Text {
            anchors.left: parent.left
            anchors.leftMargin: 16
            anchors.verticalCenter: parent.verticalCenter
            text: parent.title
            color: "#1f2329"
            font.pixelSize: 13
            font.bold: true
            font.family: Theme.fontFamily
        }
        Rectangle {
            anchors.left: parent.left
            anchors.right: parent.right
            anchors.bottom: parent.bottom
            height: 1
            color: dlg.lineColor
        }
    }

    Rectangle {
        id: frame
        anchors.fill: parent
        color: "#f2f3f5"
        border.color: "#9aa0a8"
        border.width: 1

        // ================= 标题栏 =================
        Rectangle {
            id: header
            anchors.top: parent.top
            anchors.left: parent.left
            anchors.right: parent.right
            height: 40
            color: "#ffffff"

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
                anchors.leftMargin: 12
                anchors.verticalCenter: parent.verticalCenter
                spacing: 8

                ToolIcon { name: "axis"; size: 18; color: dlg.accentBlue }
                Text {
                    text: Lang.t("加工坐标系")
                    color: "#1f2329"
                    font.pixelSize: 14
                    font.bold: true
                    font.family: Theme.fontFamily
                }
            }

            Row {
                anchors.right: parent.right
                anchors.top: parent.top
                anchors.bottom: parent.bottom

                WindowButton { type: "close"; onClicked: dlg.cancel() }
            }

            Rectangle {
                anchors.bottom: parent.bottom
                anchors.left: parent.left
                anchors.right: parent.right
                height: 1
                color: dlg.lineColor
            }
        }

        // ================= 内容 =================
        Column {
            id: content
            anchors.top: header.bottom
            anchors.left: parent.left
            anchors.right: parent.right
            anchors.bottom: footer.top
            anchors.topMargin: 12
            anchors.leftMargin: 14
            anchors.rightMargin: 14
            spacing: 10

            SectionHeader { title: Lang.t("创建策略") }

            ComboBox {
                id: strategyCombo
                width: parent.width
                model: dlg.strategies.map(function(s) { return Lang.t(s.name) })
                currentIndex: dlg.strategyIndex
                font.pixelSize: 12
                font.family: Theme.fontFamily
                onActivated: (index) => dlg.strategyIndex = index
            }
            Text {
                width: parent.width
                text: Lang.t(dlg.strategies[dlg.strategyIndex].desc)
                color: "#6b7280"
                font.pixelSize: 11
                font.family: Theme.fontFamily
                wrapMode: Text.Wrap
                lineHeight: 1.3
            }

            SectionHeader { title: Lang.t("拾取面") }

            Repeater {
                model: [
                    { axis: "X", label: "第一面（法向 → X 轴）" },
                    { axis: "Y", label: "第二面（法向 → Y 轴）" },
                    { axis: "Z", label: "第三面（法向 → Z 轴）" }
                ]

                Rectangle {
                    id: faceRow
                    readonly property bool picked: dlg.faces[index] && dlg.faces[index].picked
                    width: content.width
                    height: 46
                    radius: 4
                    color: "#ffffff"
                    border.width: 1
                    border.color: dlg.activePick === index ? dlg.accentBlue
                                  : (faceRow.picked ? "#a9c4e8" : dlg.lineColor)

                    Column {
                        anchors.left: parent.left
                        anchors.leftMargin: 10
                        anchors.right: pickBtn.left
                        anchors.rightMargin: 8
                        anchors.verticalCenter: parent.verticalCenter
                        spacing: 2

                        Text {
                            text: Lang.t(modelData.label)
                            color: "#1f2329"
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                        }
                        Text {
                            width: parent.width
                            text: dlg.faceStatus(index)
                            color: dlg.activePick === index ? dlg.accentBlue
                                   : (faceRow.picked ? dlg.textColor : "#9a9a9a")
                            font.pixelSize: 11
                            font.family: Theme.fontFamily
                            elide: Text.ElideRight
                        }
                    }

                    DialogButton {
                        id: pickBtn
                        anchors.right: parent.right
                        anchors.rightMargin: 8
                        anchors.verticalCenter: parent.verticalCenter
                        width: 64
                        height: 26
                        text: dlg.activePick === index ? Lang.t("选取中") : Lang.t("拾取")
                        primary: true
                        onClicked: dlg.pickFace(index)
                    }
                }
            }

            Text {
                width: parent.width
                visible: dlg.errorText !== ""
                text: dlg.errorText
                color: "#c0392b"
                font.pixelSize: 11
                font.family: Theme.fontFamily
                wrapMode: Text.Wrap
            }

            // 计算结果预览（三面拾取完成且互相垂直时显示）
            Rectangle {
                width: parent.width
                visible: dlg.result !== null && dlg.result.valid
                height: resultColumn.height + 16
                radius: 4
                color: "#ffffff"
                border.width: 1
                border.color: dlg.lineColor

                Column {
                    id: resultColumn
                    anchors.left: parent.left
                    anchors.right: parent.right
                    anchors.leftMargin: 10
                    anchors.rightMargin: 10
                    anchors.top: parent.top
                    anchors.topMargin: 8
                    spacing: 3

                    Text {
                        text: Lang.t("坐标系预览")
                        color: "#1f2329"
                        font.pixelSize: 12
                        font.bold: true
                        font.family: Theme.fontFamily
                    }
                    Text {
                        text: Lang.t("原点") + "  " + dlg.fmt(dlg.result ? dlg.result.origin : null)
                        color: dlg.textColor
                        font.pixelSize: 11
                        font.family: Theme.fontFamily
                    }
                    Text {
                        text: "X  " + dlg.fmt(dlg.result ? dlg.result.x : null)
                        color: "#c0392b"
                        font.pixelSize: 11
                        font.family: Theme.fontFamily
                    }
                    Text {
                        text: "Y  " + dlg.fmt(dlg.result ? dlg.result.y : null)
                        color: "#1e8449"
                        font.pixelSize: 11
                        font.family: Theme.fontFamily
                    }
                    Text {
                        text: "Z  " + dlg.fmt(dlg.result ? dlg.result.z : null)
                        color: "#1f5fa8"
                        font.pixelSize: 11
                        font.family: Theme.fontFamily
                    }
                    Text {
                        visible: dlg.result !== null && dlg.result.valid && dlg.result.thirdFlipped
                        width: parent.width
                        text: Lang.t("第三面法向与 Z 轴相反，已按右手系取 Z = X × Y")
                        color: "#8a6d1f"
                        font.pixelSize: 11
                        font.family: Theme.fontFamily
                        wrapMode: Text.Wrap
                    }
                }
            }

            // 三面未拾取完成时的校验错误（如不垂直）
            Text {
                width: parent.width
                visible: dlg.result !== null && !dlg.result.valid
                text: dlg.result ? dlg.result.error : ""
                color: "#c0392b"
                font.pixelSize: 11
                font.family: Theme.fontFamily
                wrapMode: Text.Wrap
            }

            SectionHeader { title: Lang.t("名称") }

            TextField {
                id: nameField
                width: parent.width
                selectByMouse: true
                font.pixelSize: 12
                font.family: Theme.fontFamily
            }
        }

        // ================= 底部按钮 =================
        Rectangle {
            id: footer
            anchors.bottom: parent.bottom
            anchors.left: parent.left
            anchors.right: parent.right
            height: 52
            color: "#ffffff"

            Rectangle {
                anchors.top: parent.top
                anchors.left: parent.left
                anchors.right: parent.right
                height: 1
                color: dlg.lineColor
            }

            Row {
                anchors.right: parent.right
                anchors.rightMargin: 14
                anchors.verticalCenter: parent.verticalCenter
                spacing: 10

                DialogButton {
                    width: 84
                    text: Lang.t("确定")
                    primary: true
                    opacity: (dlg.result !== null && dlg.result.valid) ? 1.0 : 0.45
                    onClicked: dlg.confirm()
                }
                DialogButton {
                    width: 84
                    text: Lang.t("取消")
                    onClicked: dlg.cancel()
                }
            }
        }
    }
}
