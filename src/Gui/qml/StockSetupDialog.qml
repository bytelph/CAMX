import QtQuick
import QtQuick.Controls
import QtQuick.Window
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 「毛坯设置」对话框：选择包围体模式（包围块 / 包围圆柱体），
// 点击「拾取模型」后在 3D 视图点选模型自动生成包围体；尺寸/位置可在弹窗中修改并实时更新 3D。
// 无边框浮动窗口、始终置顶、非模态（拾取时需要与 3D 视图交互）。
Window {
    id: dlg
    title: Lang.t("毛坯设置")
    flags: Qt.Window | Qt.FramelessWindowHint | Qt.WindowStaysOnTopHint
    color: "#f2f3f5"
    visible: false
    width: 380
    height: 540
    minimumWidth: 340
    minimumHeight: 500

    property var ownerWindow: null   // 主文档窗口（CamxWindow），用于居中与回调
    property var viewport: null      // 主 3D 视口（Viewport 包装），经 gfxViewport 访问 GraphicsViewport
    property bool centered: false

    // 包围体模式：0 = 包围块，1 = 包围圆柱体
    property int mode: 0
    // 是否正在等待拾取模型
    property bool picking: false

    readonly property color lineColor: "#dde1e6"
    readonly property color textColor: "#2b3038"
    readonly property color accentBlue: "#2f6fd0"

    // 底层 OCCT 视口（GraphicsViewport）；未就绪时为 null
    function gfxViewport() {
        return (dlg.viewport && dlg.viewport.gfxViewport) ? dlg.viewport.gfxViewport : null
    }

    // 根据当前模式与字段值生成包围体并显示到 3D 视图；showDims=false 时只保留包围体（隐藏尺寸标注）。
    function applyShape(showDims) {
        var g = dlg.gfxViewport()
        if (!g) return
        var params = {
            mode: dlg.mode,
            cx: cxBox.value, cy: cyBox.value, cz: czBox.value
        }
        if (dlg.mode === 1) {
            params.d = dBox.value
            params.h = hBox.value
        } else {
            params.sx = sxBox.value
            params.sy = syBox.value
            params.sz = szBox.value
        }
        g.setStockShape(params, showDims !== false)
    }

    // 切换模式：必要时把另一套尺寸互填（如块→圆柱用 XY 外接圆直径），再重建包围体
    function selectMode(i) {
        if (dlg.mode === i) return
        if (i === 1) {
            if (dBox.value === 0)
                dBox.setValue(Math.ceil(Math.sqrt(sxBox.value * sxBox.value + syBox.value * syBox.value) * 100 - 1e-9) / 100)
            if (hBox.value === 0)
                hBox.setValue(szBox.value)
        } else {
            if (sxBox.value === 0 && dBox.value > 0)
                sxBox.setValue(dBox.value)
            if (syBox.value === 0 && dBox.value > 0)
                syBox.setValue(dBox.value)
            if (szBox.value === 0 && hBox.value > 0)
                szBox.setValue(hBox.value)
        }
        dlg.mode = i
        dlg.applyShape(true)
    }

    // 把区间 [lo, hi] 向外取整到字段精度（0.01mm），返回 { c: 中心, s: 尺寸 }（均为 mm）。
    // 中心与尺寸都能被字段精确表示，且取整后的 [c - s/2, c + s/2] 仍完整包含 [lo, hi]。
    function outwardCenterSize(lo, hi) {
        var loI = Math.floor(lo * 100 + 1e-9)
        var hiI = Math.ceil(hi * 100 - 1e-9)
        var diff = hiI - loI
        var cI, sI
        if (diff % 2 === 0) {
            cI = (loI + hiI) / 2
            sI = diff
        } else {
            sI = diff + 1
            cI = loI + sI / 2
        }
        return { c: cI / 100, s: sI / 100 }
    }

    // 「拾取模型」：进入一次性拾取模式，用户在 3D 视图点击模型后由 stockBounds 写回
    function pickModel() {
        var g = dlg.gfxViewport()
        if (!g) return
        dlg.picking = true
        g.startStockPick()
    }

    // 收到拾取结果：由包围盒算出中心/尺寸并填入字段，再自动生成包围体
    function onBoundsPicked(bounds) {
        if (!bounds || bounds.minX === undefined)
            return
        var x = dlg.outwardCenterSize(bounds.minX, bounds.maxX)
        var y = dlg.outwardCenterSize(bounds.minY, bounds.maxY)
        var z = dlg.outwardCenterSize(bounds.minZ, bounds.maxZ)
        cxBox.setValue(x.c); cyBox.setValue(y.c); czBox.setValue(z.c)
        sxBox.setValue(x.s); syBox.setValue(y.s); szBox.setValue(z.s)
        dBox.setValue(Math.ceil(Math.sqrt(x.s * x.s + y.s * y.s) * 100 - 1e-9) / 100)
        hBox.setValue(z.s)
        dlg.picking = false
        dlg.applyShape(true)
    }

    // 确定 / 应用：确定（closeAfter=true）仅保留包围体（隐藏尺寸标注）并固化为已创建毛坯登记到树；
    // 应用（false）保留尺寸标注继续编辑。
    function apply(closeAfter) {
        if (closeAfter) {
            dlg.applyShape(false)
            var g = dlg.gfxViewport()
            if (g) g.commitStock()
            dlg.close()
        } else {
            dlg.applyShape(true)
        }
    }

    // 取消：清除已生成的包围体并关闭。
    function cancel() {
        var g = dlg.gfxViewport()
        if (g) g.clearStock()
        dlg.close()
    }

    // 首次打开相对主窗口居中，之后保留用户拖动的位置
    function open() {
        if (!dlg.centered && dlg.ownerWindow) {
            dlg.x = Math.round(dlg.ownerWindow.x + (dlg.ownerWindow.width - dlg.width) / 2)
            dlg.y = Math.round(dlg.ownerWindow.y + (dlg.ownerWindow.height - dlg.height) / 2)
            dlg.centered = true
        }
        dlg.picking = false
        dlg.show()
        dlg.raise()
        dlg.requestActivate()
    }

    // 关闭时解除仍处于待命状态的拾取模式，避免视口残留「点击即拾取」
    onVisibleChanged: {
        if (!dlg.visible) {
            var g = dlg.gfxViewport()
            if (g) g.cancelStockPick()
            dlg.picking = false
        } else {
            WindowController.applyWindowCorners(dlg)
        }
    }

    // 拾取结果经 stockBoundsChanged 写回（目标随 gfxViewport 就绪而建立）
    Connections {
        target: dlg.gfxViewport()
        function onStockBoundsChanged() {
            var g = dlg.gfxViewport()
            if (g) dlg.onBoundsPicked(g.stockBounds)
        }
    }

    // Esc 关闭
    Shortcut {
        sequence: StandardKey.Cancel
        context: Qt.WindowShortcut
        onActivated: dlg.close()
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

    // —— 数值字段：标签 + SpinBox（value 为真实 mm 值，setValue 写入，onModified 在用户改动时触发）——
    // QQuickSpinBox 的 value 是 int，直接绑定 real 会截断（121.6 → 121），毛坯比包围盒小、包不住模型。
    // 因此 SpinBox 内部以 0.01mm 为单位存整数（value = mm × 100），显示/输入保留两位小数。
    component NumField: Row {
        id: field
        property string label: ""
        readonly property real value: spin.value / 100
        function setValue(v) { spin.value = Math.round(v * 100) }
        property real from: 0
        signal modified()

        spacing: 10
        height: 30

        Text {
            width: 110
            anchors.verticalCenter: parent.verticalCenter
            text: field.label
            color: dlg.textColor
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
        SpinBox {
            id: spin
            width: 150
            height: 30
            from: Math.round(field.from * 100)
            to: 100000000
            stepSize: 100
            editable: true
            wheelEnabled: true
            validator: DoubleValidator {
                bottom: field.from
                top: 1000000
                decimals: 2
                notation: DoubleValidator.StandardNotation
            }
            textFromValue: function(value, locale) { return (value / 100).toFixed(2) }
            valueFromText: function(text, locale) {
                var v = Number.fromLocaleString(locale, text)
                return isNaN(v) ? spin.value : Math.round(v * 100)
            }
            onValueModified: field.modified()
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

                ToolIcon { name: "stock"; size: 18; color: dlg.accentBlue }
                Text {
                    text: Lang.t("毛坯设置")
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

                WindowButton { type: "close"; onClicked: dlg.close() }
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

            SectionHeader { title: Lang.t("包围体模式") }

            Row {
                spacing: 14

                Repeater {
                    model: [
                        { name: "包围块", icon: "cube", tint: "#5f7f9f" },
                        { name: "包围圆柱体", icon: "cylinder", tint: "#6d7580" }
                    ]

                    Rectangle {
                        id: tile
                        readonly property bool selected: index === dlg.mode
                        width: 130
                        height: 56
                        radius: 5
                        color: selected ? "#e3edf9"
                                        : (tileMouse.containsMouse ? "#f0f3f7" : "transparent")
                        border.width: 1
                        border.color: selected ? "#2f6fd0"
                                               : (tileMouse.containsMouse ? "#d5dbe3" : "transparent")

                        Row {
                            anchors.centerIn: parent
                            spacing: 8
                            ToolIcon { name: modelData.icon; size: 24; color: modelData.tint }
                            Text {
                                anchors.verticalCenter: parent.verticalCenter
                                text: Lang.t(modelData.name)
                                color: dlg.textColor
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                            }
                        }

                        MouseArea {
                            id: tileMouse
                            anchors.fill: parent
                            hoverEnabled: true
                            cursorShape: Qt.PointingHandCursor
                            onClicked: dlg.selectMode(index)
                        }
                    }
                }
            }

            SectionHeader { title: Lang.t("拾取模型") }

            Row {
                width: parent.width
                height: 30
                spacing: 10

                DialogButton {
                    width: 100
                    height: 30
                    text: Lang.t("拾取模型")
                    primary: true
                    onClicked: dlg.pickModel()
                }
                Text {
                    anchors.verticalCenter: parent.verticalCenter
                    text: dlg.picking ? Lang.t("请在 3D 视图点击模型…")
                                      : Lang.t("在 3D 视图点选模型自动生成包围体")
                    color: dlg.picking ? dlg.accentBlue : "#8a9099"
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                    elide: Text.ElideRight
                    width: parent.width - 110
                }
            }

            SectionHeader { title: Lang.t("尺寸") }

            // 包围块：长 X / 宽 Y / 高 Z
            Column {
                visible: dlg.mode === 0
                width: parent.width
                spacing: 8

                NumField { id: sxBox; label: Lang.t("长 X (mm)"); onModified: dlg.applyShape(true) }
                NumField { id: syBox; label: Lang.t("宽 Y (mm)"); onModified: dlg.applyShape(true) }
                NumField { id: szBox; label: Lang.t("高 Z (mm)"); onModified: dlg.applyShape(true) }
            }

            // 包围圆柱体：直径 / 高度
            Column {
                visible: dlg.mode === 1
                width: parent.width
                spacing: 8

                NumField { id: dBox; label: Lang.t("直径 (mm)"); onModified: dlg.applyShape(true) }
                NumField { id: hBox; label: Lang.t("高度 (mm)"); onModified: dlg.applyShape(true) }
            }

            SectionHeader { title: Lang.t("位置（中心）") }

            Column {
                width: parent.width
                spacing: 8

                NumField { id: cxBox; label: "X (mm)"; from: -1000000; onModified: dlg.applyShape(true) }
                NumField { id: cyBox; label: "Y (mm)"; from: -1000000; onModified: dlg.applyShape(true) }
                NumField { id: czBox; label: "Z (mm)"; from: -1000000; onModified: dlg.applyShape(true) }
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
                    onClicked: dlg.apply(true)
                }
                DialogButton {
                    width: 84
                    text: Lang.t("应用")
                    onClicked: dlg.apply(false)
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
