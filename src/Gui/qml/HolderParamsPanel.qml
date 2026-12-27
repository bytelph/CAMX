import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 刀柄参数面板：点击装备树「刀柄」子节点时显示在中间窗口
// 左：参数表单（ID/名称/规格+自定义/描述）与剖切示意图
// 右：深色刀柄轮廓视图（可编辑节点示意）
// 下：段参数表（# / D / L / B / R，可增删级数，编辑后 3D 窗口自动更新）
Item {
    id: root
    property var params: null
    readonly property var p: root.params ? root.params : ({})
    // 可编辑的段列表（Repeater 模型）。增删/改尺寸后写回 params.sections 并发出 sectionsEdited。
    property var sections: []
    readonly property color lineColor: "#d3d7dc"

    // 段参数变化（增删级数 / 编辑尺寸）时发出：驱动 2D 轮廓重绘 + 外部 3D 窗口自动更新。
    signal sectionsEdited()

    // 切换到另一个刀柄节点时，用其参数刷新段列表（不触发 sectionsEdited，避免误刷新 3D）。
    onParamsChanged: {
        root.sections = (root.params && root.params.sections)
                        ? root.params.sections.slice() : []
    }

    // 段参数变化（切换节点 / 增删级数 / 编辑尺寸）→ 两张 2D 图纸自动重绘
    onSectionsChanged: {
        if (schematic)
            schematic.requestPaint()
        if (profileView)
            profileView.requestPaint()
    }

    // 把段列表写回 params.sections（供 C++ 端按段重建刀柄回转体）。
    // 先写回 params、再给 root.sections 赋值：sectionsChanged 的处理器（ToolLibraryDialog
    // 里刷新 3D + 落盘）在赋值瞬间同步执行，必须已经能看到新的段参数。
    function syncToParams(arr) {
        if (root.params)
            root.params.sections = (arr || root.sections).slice()
    }

    // 增加一级（#N+1）：尺寸沿用上一级作初值。
    function addSection() {
        var arr = root.sections.slice()
        var last = arr.length ? arr[arr.length - 1] : { D: 25, L: 20, B: 3, R: 2 }
        arr.push({ D: last.D, L: last.L, B: last.B, R: last.R })
        root.syncToParams(arr)
        root.sections = arr
        root.sectionsEdited()
    }

    // 删除指定级（idx）。
    function removeSection(idx) {
        if (idx < 0 || idx >= root.sections.length)
            return
        var arr = root.sections.slice()
        arr.splice(idx, 1)
        root.syncToParams(arr)
        root.sections = arr
        root.sectionsEdited()
    }

    // 提交某级的某个尺寸（key ∈ D/L/B/R）。
    function commitSection(idx, key, value) {
        if (idx < 0 || idx >= root.sections.length)
            return
        var arr = root.sections.slice()
        arr[idx][key] = value
        root.syncToParams(arr)
        root.sections = arr
        root.sectionsEdited()
    }

    // ================= 2D 图纸几何（两张图共用） =================
    // 按段参数生成下→上堆叠的轮廓（sections[0] 是最底一级 #1）：
    //   每段是一截锥：下圆半径 (D-B)/2、上圆半径 D/2、高 L；
    //   R>0 时下圆棱边（水平端面 ↔ 侧面）做圆角，圆角半径按图纸比例换算成像素。
    // pad = { l, r, t, b } 为绘图内边距（px）。
    function buildGeometry(w, h, pad) {
        var secs = root.sections
        if (!secs || secs.length === 0)
            return null

        var dims = []
        var total = 0
        var maxD = 0
        for (var i = 0; i < secs.length; i++) {
            var D = Math.max(1, Number(secs[i].D) || 0)
            var L = Math.max(1, Number(secs[i].L) || 0)
            var B = Math.max(0, Number(secs[i].B) || 0)
            var R = Math.max(0, Number(secs[i].R) || 0)
            dims.push({ D: D, L: L, B: B, R: R })
            total += L
            maxD = Math.max(maxD, D)
        }

        var scale = Math.min((h - pad.t - pad.b) / total,
                             (w - pad.l - pad.r) / Math.max(1, maxD))
        var cx = pad.l + (w - pad.l - pad.r) / 2
        var bodyH = total * scale
        var y0 = pad.t + (h - pad.t - pad.b - bodyH) / 2 + bodyH   // z=0 处的 y（底部）

        var out = []
        var z = 0
        for (var k = 0; k < dims.length; k++) {
            var d = dims[k]
            var rTop = d.D / 2 * scale
            var rBot = Math.max(0, d.D - d.B) / 2 * scale
            var lPx = d.L * scale
            // 圆角半径（像素）：不超过下圆半径、不超过段高的一半
            var rPx = Math.min(d.R * scale, rBot, lPx * 0.5)
            var yBase = y0 - z * scale
            var yTop = y0 - (z + d.L) * scale

            // 圆角切点距角点的水平距离 t = R / tan(θ/2)，
            // θ 为「下端面(指向轴线) ↔ 侧面(向上外扩)」的夹角（≥90°）。
            var dr = rTop - rBot
            var dz = yTop - yBase
            var len = Math.sqrt(dr * dr + dz * dz)
            var cosT = len > 0 ? (-dr) / len : 0
            var theta = Math.acos(Math.max(-1, Math.min(1, cosT)))
            var t = rPx > 0 ? Math.min(rPx / Math.tan(theta / 2), rBot, lPx * 0.9) : 0
            // 圆角在侧面上的切点（相对轴线，右半边坐标）
            var ux = len > 0 ? dr / len : 0
            var uy = len > 0 ? dz / len : -1

            out.push({
                D: d.D, L: d.L, B: d.B, R: d.R,
                rTop: rTop, rBot: rBot, rPx: rPx, t: t,
                yBase: yBase, yTop: yTop,
                tanBotX: rBot - t,
                tanConX: rBot + t * ux, tanConY: yBase + t * uy,
                label: "Section-" + (k + 1)
            })
            z += d.L
        }

        return { secs: out, cx: cx, scale: scale, y0: y0,
                 topY: y0 - total * scale, total: total }
    }

    // 单段半侧轮廓（side=+1 右 / -1 左）：下端面 → 圆角 → 侧面 → 上端面 → 轴线。
    function traceHalf(ctx, cx, s, side) {
        ctx.moveTo(cx, s.yBase)
        if (s.rPx > 0.5) {
            ctx.lineTo(cx + side * s.tanBotX, s.yBase)
            ctx.arcTo(cx + side * s.rBot, s.yBase,
                      cx + side * s.rTop, s.yTop, s.rPx)
        } else {
            ctx.lineTo(cx + side * s.rBot, s.yBase)
        }
        ctx.lineTo(cx + side * s.rTop, s.yTop)
        ctx.lineTo(cx, s.yTop)
        ctx.closePath()
    }

    // 白色剖切示意图（左）：按真实段参数绘制刀柄外形，含下圆棱边圆角。
    function paintSchematic(ctx, w, h) {
        var g = root.buildGeometry(w, h, { l: 46, r: 62, t: 26, b: 52 })
        if (!g)
            return
        var cx = g.cx

        // 刀柄轮廓（每段独立填充/描边：段间台阶与下圆棱边圆角都清晰可见）
        ctx.fillStyle = "#e9ecef"
        ctx.strokeStyle = "#8b929a"
        ctx.lineWidth = 1
        for (var i = 0; i < g.secs.length; i++) {
            for (var side = -1; side <= 1; side += 2) {
                ctx.beginPath()
                root.traceHalf(ctx, cx, g.secs[i], side)
                ctx.fill()
                ctx.stroke()
            }
        }

        // 中心线（灰虚线）
        ctx.strokeStyle = "#b0b6bd"
        ctx.lineWidth = 1
        ctx.setLineDash([6, 4])
        ctx.beginPath()
        ctx.moveTo(cx, g.topY - 12)
        ctx.lineTo(cx, g.y0 + 26)
        ctx.stroke()
        ctx.setLineDash([])

        // 段间分界（粉色虚线，标在相邻两段的交界处）
        ctx.strokeStyle = "#e0559b"
        ctx.setLineDash([4, 3])
        for (var j = 1; j < g.secs.length; j++) {
            var yy = g.secs[j].yBase
            var wide = Math.max(g.secs[j - 1].rTop, g.secs[j].rBot) + 14
            ctx.beginPath()
            ctx.moveTo(cx - wide, yy)
            ctx.lineTo(cx + wide, yy)
            ctx.stroke()
        }
        ctx.setLineDash([])

        // 段名（段高足够时居中显示；自下而上 Section-1..n）
        ctx.fillStyle = "#6b7280"
        ctx.font = "10px 'Microsoft YaHei'"
        ctx.textAlign = "center"
        for (var k = 0; k < g.secs.length; k++) {
            var s = g.secs[k]
            if (s.yBase - s.yTop > 16)
                ctx.fillText(s.label, cx, (s.yBase + s.yTop) / 2 + 3)
        }

        // 尺寸标注
        ctx.fillStyle = "#4b5563"
        var bottom = g.secs[0]
        var target = g.secs[g.secs.length - 1]

        // 底部 D 尺寸线
        ctx.strokeStyle = "#8a8f96"
        ctx.setLineDash([3, 3])
        ctx.beginPath()
        ctx.moveTo(cx - bottom.rBot, g.y0 + 12); ctx.lineTo(cx - bottom.rBot, g.y0 + 22)
        ctx.moveTo(cx + bottom.rBot, g.y0 + 12); ctx.lineTo(cx + bottom.rBot, g.y0 + 22)
        ctx.moveTo(cx - bottom.rBot, g.y0 + 16); ctx.lineTo(cx + bottom.rBot, g.y0 + 16)
        ctx.stroke()
        ctx.setLineDash([])
        ctx.textAlign = "center"
        ctx.fillText("D", cx, g.y0 + 34)

        // L：最底段右侧
        ctx.textAlign = "left"
        ctx.fillText("L", cx + bottom.rTop + 24, (bottom.yBase + bottom.yTop) / 2 + 3)

        // B：相邻两段交界处的台阶（右）
        if (g.secs.length > 1) {
            var up = g.secs[1]
            ctx.fillText("B", cx + Math.max(up.rBot, bottom.rTop) + 12, up.yBase - 3)
        }

        // R：标在最上方带圆角的段（左侧圆角处）
        for (var r = g.secs.length - 1; r >= 0; r--) {
            if (g.secs[r].rPx > 1) {
                var rs = g.secs[r]
                ctx.textAlign = "right"
                ctx.fillText("R", cx - rs.rBot - 8, rs.yBase - 6)
                break
            }
        }
    }

    // 深色轮廓视图（右）：蓝色轮廓 + 白色顶点节点 + 红色中心线，含下圆棱边圆角。
    function paintProfile(ctx, w, h) {
        var g = root.buildGeometry(w, h, { l: 34, r: 34, t: 16, b: 16 })
        if (!g)
            return
        var cx = g.cx

        ctx.strokeStyle = "#4a6cf7"
        ctx.lineWidth = 1.5
        ctx.lineJoin = "round"
        for (var i = 0; i < g.secs.length; i++) {
            for (var side = -1; side <= 1; side += 2) {
                ctx.beginPath()
                root.traceHalf(ctx, cx, g.secs[i], side)
                ctx.stroke()
            }
        }

        // 中心轴线（红色虚线）
        ctx.strokeStyle = "#e0715a"
        ctx.lineWidth = 1
        ctx.setLineDash([5, 4])
        ctx.beginPath()
        ctx.moveTo(cx, g.topY - 6)
        ctx.lineTo(cx, g.y0 + 6)
        ctx.stroke()
        ctx.setLineDash([])

        // 白色方形节点：每段的端面端点 / 圆角切点 / 侧面端点
        ctx.fillStyle = "#ffffff"
        ctx.strokeStyle = "#4a6cf7"
        ctx.lineWidth = 1
        function node(x, y) {
            ctx.fillRect(x - 3, y - 3, 6, 6)
            ctx.strokeRect(x - 3, y - 3, 6, 6)
        }
        for (var k = 0; k < g.secs.length; k++) {
            var s = g.secs[k]
            node(cx, s.yBase)
            node(cx, s.yTop)
            for (var sd = -1; sd <= 1; sd += 2) {
                if (s.rPx > 0.5) {
                    node(cx + sd * s.tanBotX, s.yBase)
                    node(cx + sd * s.tanConX, s.tanConY)
                } else {
                    node(cx + sd * s.rBot, s.yBase)
                }
                node(cx + sd * s.rTop, s.yTop)
            }
        }
    }

    // ================= 上部：表单 + 示意图 + 轮廓视图 =================
    Row {
        id: topRow
        anchors.top: parent.top
        anchors.left: parent.left
        anchors.right: parent.right
        height: parent.height - tableBox.height - 10
        spacing: 10

        // —— 左列 ——
        Column {
            width: (topRow.width - 10) * 0.44
            height: topRow.height
            spacing: 10

            // 参数表单
            Rectangle {
                width: parent.width
                height: 126
                color: "#ffffff"
                border.color: root.lineColor
                border.width: 1
                radius: 3

                Column {
                    anchors.left: parent.left
                    anchors.leftMargin: 10
                    anchors.right: parent.right
                    anchors.rightMargin: 10
                    anchors.top: parent.top
                    anchors.topMargin: 9
                    spacing: 4

                    FormRow { label: "ID:";   labelWidth: 42; text: root.p.id || "" }
                    FormRow { label: Lang.t("名称:"); labelWidth: 42; text: root.p.name || "" }

                    // 规格 + 自定义
                    Item {
                        width: parent.width
                        height: 26

                        Text {
                            id: specLabel
                            width: 42
                            anchors.verticalCenter: parent.verticalCenter
                            text: Lang.t("规格:")
                            color: "#4b5563"
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                            horizontalAlignment: Text.AlignRight
                        }
                        TextField {
                            id: specField
                            anchors.left: specLabel.right
                            anchors.leftMargin: 8
                            anchors.right: customCheck.left
                            anchors.rightMargin: 6
                            anchors.verticalCenter: parent.verticalCenter
                            height: 26
                            text: root.p.spec || ""
                            color: "#2b3038"
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                            leftPadding: 8
                            rightPadding: 8
                            selectByMouse: true
                            background: Rectangle {
                                radius: 3
                                color: "#ffffff"
                                border.color: specField.activeFocus ? "#2f6fd0" : "#c8ccd2"
                                border.width: 1
                            }
                        }
                        CheckBox {
                            id: customCheck
                            anchors.right: parent.right
                            anchors.verticalCenter: parent.verticalCenter
                            height: 24
                            checked: root.p.custom === true
                            text: Lang.t("自定义")
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                            onCheckedChanged: if (root.params) root.params.custom = checked
                        }
                    }

                    FormRow { label: Lang.t("描述:"); labelWidth: 42; text: root.p.desc || "" }
                }
            }

            // 剖切示意图
            Rectangle {
                width: parent.width
                height: topRow.height - 136
                color: "#ffffff"
                border.color: root.lineColor
                border.width: 1
                radius: 3

                Canvas {
                    id: schematic
                    anchors.fill: parent
                    anchors.margins: 10

                    onPaint: {
                        var ctx = getContext("2d")
                        ctx.clearRect(0, 0, width, height)
                        root.paintSchematic(ctx, width, height)
                    }
                }
            }
        }

        // —— 右列：深色轮廓视图 ——
        Column {
            width: topRow.width - (topRow.width - 10) * 0.44 - 10
            height: topRow.height

            Rectangle {
                width: parent.width
                height: parent.height
                color: "#3a3d42"
                radius: 3
                clip: true

                Canvas {
                    id: profileView
                    anchors.fill: parent
                    anchors.margins: 24

                    onPaint: {
                        var ctx = getContext("2d")
                        ctx.clearRect(0, 0, width, height)
                        root.paintProfile(ctx, width, height)
                    }
                }
            }
        }
    }

    // ================= 底部：段参数表（可编辑，支持增删级数） =================
    Rectangle {
        id: tableBox
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.bottom: parent.bottom
        height: 150
        color: "#ffffff"
        border.color: root.lineColor
        border.width: 1
        radius: 3
        clip: true

        Column {
            anchors.fill: parent
            anchors.margins: 1

            // 表头 + 「＋增加级数」按钮
            Row {
                width: parent.width
                height: 30

                Repeater {
                    model: [{ t: "#", w: 36 }, { t: "D", w: 70 }, { t: "L", w: 70 },
                            { t: "B", w: 70 }, { t: "R", w: 70 }]

                    Item {
                        width: modelData.w
                        height: 30

                        Text {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.verticalCenter: parent.verticalCenter
                            text: modelData.t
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

                DialogButton {
                    height: 24
                    anchors.verticalCenter: parent.verticalCenter
                    anchors.right: parent.right
                    anchors.rightMargin: 8
                    text: Lang.t("＋ 增加级数")
                    onClicked: root.addSection()
                }

                Rectangle {
                    anchors.bottom: parent.bottom
                    width: parent.width
                    height: 1
                    color: root.lineColor
                }
            }

            // 数据行（级数较多时可滚动）
            Flickable {
                width: parent.width
                height: parent.height - 30
                contentWidth: width
                contentHeight: rowsColumn.height
                clip: true

                Column {
                    id: rowsColumn
                    width: parent.width

                    Repeater {
                        model: root.sections

                        Item {
                            width: parent.width
                            height: 30

                            Row {
                                anchors.fill: parent
                                anchors.topMargin: 2

                                Text {
                                    width: 36
                                    height: 26
                                    leftPadding: 10
                                    verticalAlignment: Text.AlignVCenter
                                    text: String(index + 1)
                                    color: "#2b3038"
                                    font.pixelSize: 12
                                    font.family: Theme.fontFamily
                                }

                                TextField {
                                    width: 70
                                    height: 26
                                    anchors.verticalCenter: parent.verticalCenter
                                    text: String(modelData.D)
                                    color: "#2b3038"
                                    font.pixelSize: 12
                                    font.family: Theme.fontFamily
                                    horizontalAlignment: TextInput.AlignHCenter
                                    leftPadding: 4
                                    rightPadding: 4
                                    selectByMouse: true
                                    onEditingFinished: {
                                        var v = parseFloat(text)
                                        if (isNaN(v) || v < 0)
                                            text = String(modelData.D)
                                        else
                                            root.commitSection(index, "D", v)
                                    }
                                    background: Rectangle {
                                        radius: 2
                                        color: "#ffffff"
                                        border.color: parent.activeFocus ? "#2f6fd0" : "#c8ccd2"
                                        border.width: 1
                                    }
                                }

                                TextField {
                                    width: 70
                                    height: 26
                                    anchors.verticalCenter: parent.verticalCenter
                                    text: String(modelData.L)
                                    color: "#2b3038"
                                    font.pixelSize: 12
                                    font.family: Theme.fontFamily
                                    horizontalAlignment: TextInput.AlignHCenter
                                    leftPadding: 4
                                    rightPadding: 4
                                    selectByMouse: true
                                    onEditingFinished: {
                                        var v = parseFloat(text)
                                        if (isNaN(v) || v < 0)
                                            text = String(modelData.L)
                                        else
                                            root.commitSection(index, "L", v)
                                    }
                                    background: Rectangle {
                                        radius: 2
                                        color: "#ffffff"
                                        border.color: parent.activeFocus ? "#2f6fd0" : "#c8ccd2"
                                        border.width: 1
                                    }
                                }

                                TextField {
                                    width: 70
                                    height: 26
                                    anchors.verticalCenter: parent.verticalCenter
                                    text: String(modelData.B)
                                    color: "#2b3038"
                                    font.pixelSize: 12
                                    font.family: Theme.fontFamily
                                    horizontalAlignment: TextInput.AlignHCenter
                                    leftPadding: 4
                                    rightPadding: 4
                                    selectByMouse: true
                                    onEditingFinished: {
                                        var v = parseFloat(text)
                                        if (isNaN(v) || v < 0)
                                            text = String(modelData.B)
                                        else
                                            root.commitSection(index, "B", v)
                                    }
                                    background: Rectangle {
                                        radius: 2
                                        color: "#ffffff"
                                        border.color: parent.activeFocus ? "#2f6fd0" : "#c8ccd2"
                                        border.width: 1
                                    }
                                }

                                TextField {
                                    width: 70
                                    height: 26
                                    anchors.verticalCenter: parent.verticalCenter
                                    text: String(modelData.R)
                                    color: "#2b3038"
                                    font.pixelSize: 12
                                    font.family: Theme.fontFamily
                                    horizontalAlignment: TextInput.AlignHCenter
                                    leftPadding: 4
                                    rightPadding: 4
                                    selectByMouse: true
                                    onEditingFinished: {
                                        var v = parseFloat(text)
                                        if (isNaN(v) || v < 0)
                                            text = String(modelData.R)
                                        else
                                            root.commitSection(index, "R", v)
                                    }
                                    background: Rectangle {
                                        radius: 2
                                        color: "#ffffff"
                                        border.color: parent.activeFocus ? "#2f6fd0" : "#c8ccd2"
                                        border.width: 1
                                    }
                                }

                                // 删除本级
                                Rectangle {
                                    width: 34
                                    height: 22
                                    anchors.verticalCenter: parent.verticalCenter
                                    radius: 3
                                    color: delRow.containsMouse ? "#fdecea" : "transparent"
                                    border.color: "#e0556a"
                                    border.width: 1

                                    Text {
                                        anchors.centerIn: parent
                                        text: "×"
                                        color: "#d6465b"
                                        font.pixelSize: 14
                                        font.family: Theme.fontFamily
                                    }
                                    MouseArea {
                                        id: delRow
                                        anchors.fill: parent
                                        hoverEnabled: true
                                        cursorShape: Qt.PointingHandCursor
                                        onClicked: root.removeSection(index)
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
