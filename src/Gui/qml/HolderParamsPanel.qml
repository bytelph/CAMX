import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0

// 刀柄参数面板：点击装备树「刀柄」子节点时显示在中间窗口
// 左：参数表单（ID/名称/规格+自定义/描述）与剖切示意图
// 右：深色刀柄轮廓视图（可编辑节点示意）+ 更新 / 适应窗口 / 3D视图
// 下：段参数表（# / D / L / B / R）
Item {
    id: root
    property var params: null
    readonly property var p: root.params ? root.params : ({})
    readonly property var sections: root.p.sections ? root.p.sections : []
    readonly property color lineColor: "#d3d7dc"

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
                    FormRow { label: "名称:"; labelWidth: 42; text: root.p.name || "" }

                    // 规格 + 自定义
                    Item {
                        width: parent.width
                        height: 26

                        Text {
                            id: specLabel
                            width: 42
                            anchors.verticalCenter: parent.verticalCenter
                            text: "规格:"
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
                            text: "自定义"
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                            onCheckedChanged: if (root.params) root.params.custom = checked
                        }
                    }

                    FormRow { label: "描述:"; labelWidth: 42; text: root.p.desc || "" }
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
                    anchors.fill: parent
                    anchors.margins: 10

                    onPaint: {
                        var ctx = getContext("2d")
                        ctx.clearRect(0, 0, width, height)

                        var cx = width * 0.55
                        var topY = 20
                        var botY = height - 56
                        var wTop = Math.min(150, width * 0.46)
                        var wMid = wTop * 0.82
                        var wBot = wTop * 0.55
                        var flangeH = (botY - topY) * 0.30
                        var taperH = (botY - topY) * 0.34

                        // 刀柄轮廓（法兰 + 锥柄 + 夹头）
                        ctx.fillStyle = "#e9ecef"
                        ctx.strokeStyle = "#8b929a"
                        ctx.lineWidth = 1
                        ctx.beginPath()
                        ctx.moveTo(cx - wTop / 2, topY)
                        ctx.lineTo(cx + wTop / 2, topY)
                        ctx.lineTo(cx + wTop / 2, topY + flangeH)
                        ctx.lineTo(cx + wMid / 2, topY + flangeH)
                        ctx.lineTo(cx + wBot / 2, topY + flangeH + taperH)
                        ctx.lineTo(cx + wBot / 2, botY)
                        ctx.lineTo(cx - wBot / 2, botY)
                        ctx.lineTo(cx - wBot / 2, topY + flangeH + taperH)
                        ctx.lineTo(cx - wMid / 2, topY + flangeH)
                        ctx.lineTo(cx - wTop / 2, topY + flangeH)
                        ctx.closePath()
                        ctx.fill()
                        ctx.stroke()

                        // 中心线
                        ctx.strokeStyle = "#b0b6bd"
                        ctx.setLineDash([6, 4])
                        ctx.beginPath()
                        ctx.moveTo(cx, topY - 12); ctx.lineTo(cx, botY + 26)
                        ctx.stroke()
                        ctx.setLineDash([])

                        // 分段虚线（粉色）
                        ctx.strokeStyle = "#e0559b"
                        ctx.setLineDash([4, 3])
                        ctx.beginPath()
                        ctx.moveTo(cx - wTop / 2 - 12, topY + flangeH)
                        ctx.lineTo(cx + wTop / 2 + 12, topY + flangeH)
                        ctx.moveTo(cx - wMid / 2 - 12, topY + flangeH + taperH)
                        ctx.lineTo(cx + wMid / 2 + 12, topY + flangeH + taperH)
                        ctx.stroke()
                        ctx.setLineDash([])

                        // 文字
                        ctx.fillStyle = "#6b7280"
                        ctx.font = "10px 'Microsoft YaHei'"
                        ctx.textAlign = "center"
                        ctx.fillText("Section-n", cx, topY + flangeH / 2)
                        ctx.fillText("Section-2", cx, topY + flangeH + taperH / 2)
                        ctx.fillText("Section-1", cx, topY + flangeH + taperH + 14)

                        // 尺寸标注
                        ctx.fillStyle = "#4b5563"
                        ctx.font = "10px 'Microsoft YaHei'"
                        ctx.fillText("D", cx, botY + 30)
                        ctx.textAlign = "left"
                        ctx.fillText("L", cx + wBot / 2 + 26, botY - 24)
                        ctx.fillText("B", cx + wMid / 2 + 8, topY + flangeH - 2)
                        ctx.fillText("R", cx - wMid / 2 - 22, topY + flangeH + taperH)

                        // 底部 D 尺寸线
                        ctx.strokeStyle = "#8a8f96"
                        ctx.setLineDash([3, 3])
                        ctx.beginPath()
                        ctx.moveTo(cx - wBot / 2, botY + 12); ctx.lineTo(cx - wBot / 2, botY + 22)
                        ctx.moveTo(cx + wBot / 2, botY + 12); ctx.lineTo(cx + wBot / 2, botY + 22)
                        ctx.moveTo(cx - wBot / 2, botY + 16); ctx.lineTo(cx + wBot / 2, botY + 16)
                        ctx.stroke()
                        ctx.setLineDash([])
                    }
                }
            }
        }

        // —— 右列：深色轮廓视图 + 按钮 ——
        Column {
            width: topRow.width - (topRow.width - 10) * 0.44 - 10
            height: topRow.height
            spacing: 8

            Rectangle {
                width: parent.width
                height: parent.height - 38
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

                        var secs = root.sections
                        if (!secs || secs.length === 0)
                            return

                        // 总长（mm）与缩放
                        var total = 0
                        for (var i = 0; i < secs.length; i++)
                            total += Math.max(1, Number(secs[i].L) || 0)
                        var maxD = 0
                        for (var j = 0; j < secs.length; j++)
                            maxD = Math.max(maxD, Number(secs[j].D) || 0)

                        var scale = Math.min((height - 20) / total,
                                             (width - 40) / Math.max(1, maxD))
                        var cx = width / 2
                        var topY = 10

                        // 轮廓点（右半边，从上到下）：每段按 D 竖直走 L，段间用水平线过渡
                        var pts = []
                        var y = topY
                        var dTop = (Number(secs[secs.length - 1].D) || 0) * scale / 2
                        pts.push({ x: cx + dTop, y: y })
                        for (var k = secs.length - 1; k >= 0; k--) {
                            var dk = (Number(secs[k].D) || 0) * scale / 2
                            var lk = Math.max(1, Number(secs[k].L) || 0) * scale
                            y += lk
                            pts.push({ x: cx + dk, y: y })
                            if (k > 0) {
                                var dNext = (Number(secs[k - 1].D) || 0) * scale / 2
                                pts.push({ x: cx + dNext, y: y })
                            }
                        }

                        // 左半边镜像 + 右半边 → 闭合轮廓
                        ctx.strokeStyle = "#4a6cf7"
                        ctx.lineWidth = 1.5
                        ctx.lineJoin = "round"
                        ctx.beginPath()
                        ctx.moveTo(cx - (pts[0].x - cx), pts[0].y)
                        for (var a = 0; a < pts.length; a++)
                            ctx.lineTo(cx - (pts[a].x - cx), pts[a].y)
                        for (var b = pts.length - 1; b >= 0; b--)
                            ctx.lineTo(pts[b].x, pts[b].y)
                        ctx.closePath()
                        ctx.stroke()

                        // 中心轴线（红色虚线）
                        ctx.strokeStyle = "#e0715a"
                        ctx.lineWidth = 1
                        ctx.setLineDash([5, 4])
                        ctx.beginPath()
                        ctx.moveTo(cx, topY - 6)
                        ctx.lineTo(cx, y + 6)
                        ctx.stroke()
                        ctx.setLineDash([])

                        // 白色方形节点（轮廓顶点）
                        ctx.fillStyle = "#ffffff"
                        ctx.strokeStyle = "#4a6cf7"
                        ctx.lineWidth = 1
                        for (var c = 0; c < pts.length; c++) {
                            ctx.fillRect(pts[c].x - 3, pts[c].y - 3, 6, 6)
                            ctx.strokeRect(pts[c].x - 3, pts[c].y - 3, 6, 6)
                            ctx.fillRect(cx - (pts[c].x - cx) - 3, pts[c].y - 3, 6, 6)
                            ctx.strokeRect(cx - (pts[c].x - cx) - 3, pts[c].y - 3, 6, 6)
                        }
                    }

                    Connections {
                        target: root
                        function onSectionsChanged() { profileView.requestPaint() }
                    }
                }
            }

            Row {
                width: parent.width
                spacing: 8

                DialogButton {
                    width: (parent.width - 16) / 3
                    text: "更新"
                    onClicked: profileView.requestPaint()
                }
                DialogButton {
                    width: (parent.width - 16) / 3
                    text: "适应窗口"
                    onClicked: profileView.requestPaint()
                }
                DialogButton {
                    width: (parent.width - 16) / 3
                    text: "3D视图"
                    onClicked: console.log("刀柄 3D 视图（待接入）")
                }
            }
        }
    }

    // ================= 底部：段参数表 =================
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

            // 表头
            Row {
                width: parent.width
                height: 30

                Repeater {
                    model: [{ t: "#", w: 44 }, { t: "D", w: 80 }, { t: "L", w: 80 },
                            { t: "B", w: 80 }, { t: "R", w: 80 }]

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

                Rectangle {
                    anchors.bottom: parent.bottom
                    width: parent.width
                    height: 1
                    color: root.lineColor
                }
            }

            // 数据行
            Repeater {
                model: root.sections

                Item {
                    width: parent.width
                    height: 26

                    Row {
                        anchors.fill: parent

                        Text { width: 44;  height: 26; leftPadding: 10; verticalAlignment: Text.AlignVCenter
                               text: String(index + 1); color: "#2b3038"; font.pixelSize: 12; font.family: Theme.fontFamily }
                        Text { width: 80;  height: 26; leftPadding: 10; verticalAlignment: Text.AlignVCenter
                               text: String(modelData.D); color: "#2b3038"; font.pixelSize: 12; font.family: Theme.fontFamily }
                        Text { width: 80;  height: 26; leftPadding: 10; verticalAlignment: Text.AlignVCenter
                               text: String(modelData.L); color: "#2b3038"; font.pixelSize: 12; font.family: Theme.fontFamily }
                        Text { width: 80;  height: 26; leftPadding: 10; verticalAlignment: Text.AlignVCenter
                               text: String(modelData.B); color: "#2b3038"; font.pixelSize: 12; font.family: Theme.fontFamily }
                        Text { width: 80;  height: 26; leftPadding: 10; verticalAlignment: Text.AlignVCenter
                               text: String(modelData.R); color: "#2b3038"; font.pixelSize: 12; font.family: Theme.fontFamily }
                    }
                }
            }
        }
    }
}
