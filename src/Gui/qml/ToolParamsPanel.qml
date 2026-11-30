import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0

// 刀具参数面板：点击装备树「刀具」子节点时显示在中间窗口
// 布局：顶部「参数」表单（ID/名称/规格/描述）+ 左侧刀具示意图（尺寸标注）
//       + 右侧「刃部参数 / 非刃部参数 / 转速进给」三组
Item {
    id: root
    property var params: null
    readonly property var p: root.params ? root.params : ({})
    readonly property color lineColor: "#d3d7dc"

    Flickable {
        anchors.fill: parent
        contentWidth: width
        contentHeight: contentColumn.height
        clip: true

        Column {
            id: contentColumn
            width: parent.width
            spacing: 10

            // ================= 参数（基本信息） =================
            Rectangle {
                width: contentColumn.width
                height: 112
                color: "#ffffff"
                border.color: root.lineColor
                border.width: 1
                radius: 3

                Text {
                    anchors.left: parent.left
                    anchors.leftMargin: 10
                    anchors.top: parent.top
                    anchors.topMargin: 7
                    text: "参数"
                    color: "#2b3038"
                    font.pixelSize: 12
                    font.bold: true
                    font.family: Theme.fontFamily
                }

                Row {
                    anchors.left: parent.left
                    anchors.leftMargin: 10
                    anchors.right: parent.right
                    anchors.rightMargin: 10
                    anchors.top: parent.top
                    anchors.topMargin: 30
                    spacing: 14

                    Column {
                        width: (parent.width - 14) / 2
                        spacing: 6

                        FormRow { label: "ID:";   labelWidth: 46; text: root.p.id || "" }
                        FormRow { label: "名称:"; labelWidth: 46; text: root.p.name || "" }
                    }

                    Column {
                        width: (parent.width - 14) / 2
                        spacing: 6

                        FormRow { label: "规格:"; labelWidth: 46; text: root.p.spec || "" }
                        FormRow { label: "描述:"; labelWidth: 46; text: root.p.desc || "" }
                    }
                }
            }

            // ================= 示意图 + 参数分组 =================
            Row {
                width: contentColumn.width
                spacing: 10
                height: 430

                // —— 左：刀具示意图（尺寸标注 DB / LT / LC / B / D）——
                Rectangle {
                    width: (parent.width - 10) * 0.42
                    height: parent.height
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

                            var cx = width * 0.50
                            var topY = 30
                            var botY = height - 34
                            var shank = Math.min(30, width * 0.18)
                            var cutter = Math.min(26, width * 0.15)
                            var fluteLen = (botY - topY) * 0.45
                            var fluteTop = botY - fluteLen

                            ctx.fillStyle = "#d7dade"
                            ctx.strokeStyle = "#8b929a"
                            ctx.lineWidth = 1

                            // 刀杆
                            ctx.beginPath()
                            ctx.rect(cx - shank / 2, topY, shank, fluteTop - topY)
                            ctx.fill()
                            ctx.stroke()

                            // 刀杆分界线
                            ctx.beginPath()
                            ctx.moveTo(cx - shank / 2, fluteTop - 26)
                            ctx.lineTo(cx + shank / 2, fluteTop - 26)
                            ctx.stroke()

                            // 刃部（球头）
                            var r = cutter / 2
                            ctx.beginPath()
                            ctx.moveTo(cx - r, fluteTop)
                            ctx.lineTo(cx - r, botY - r)
                            ctx.arc(cx, botY - r, r, Math.PI, 0, true)
                            ctx.lineTo(cx + r, fluteTop)
                            ctx.closePath()
                            ctx.fill()
                            ctx.stroke()

                            // 刃部螺旋线示意
                            ctx.strokeStyle = "#a3a9b1"
                            for (var i = 0; i < 3; i++) {
                                var y0 = fluteTop + 8 + i * (fluteLen / 4)
                                ctx.beginPath()
                                ctx.moveTo(cx - r + 2, y0)
                                ctx.quadraticCurveTo(cx, y0 + fluteLen / 8, cx + r - 2, y0 + 2)
                                ctx.stroke()
                            }

                            // 尺寸标注（虚线）
                            ctx.strokeStyle = "#8a8f96"
                            ctx.setLineDash([3, 3])
                            var ext = Math.max(shank, cutter) / 2

                            // LT（右侧，全长）
                            var xLT = cx + ext + 30
                            ctx.beginPath()
                            ctx.moveTo(cx + ext + 4, topY); ctx.lineTo(xLT + 6, topY)
                            ctx.moveTo(cx + ext + 4, botY); ctx.lineTo(xLT + 6, botY)
                            ctx.moveTo(xLT, topY);          ctx.lineTo(xLT, botY)
                            ctx.stroke()
                            ctx.setLineDash([])
                            ctx.beginPath()
                            ctx.moveTo(xLT - 3, topY + 6); ctx.lineTo(xLT, topY); ctx.lineTo(xLT + 3, topY + 6)
                            ctx.moveTo(xLT - 3, botY - 6); ctx.lineTo(xLT, botY); ctx.lineTo(xLT + 3, botY - 6)
                            ctx.stroke()

                            // LC（左侧，刃长）
                            var xLC = cx - ext - 30
                            ctx.setLineDash([3, 3])
                            ctx.beginPath()
                            ctx.moveTo(cx - ext - 4, fluteTop); ctx.lineTo(xLC - 6, fluteTop)
                            ctx.moveTo(cx - ext - 4, botY);     ctx.lineTo(xLC - 6, botY)
                            ctx.moveTo(xLC, fluteTop);          ctx.lineTo(xLC, botY)
                            ctx.stroke()
                            ctx.setLineDash([])

                            // DB（顶部）
                            ctx.setLineDash([3, 3])
                            ctx.beginPath()
                            ctx.moveTo(cx - shank / 2, topY - 14); ctx.lineTo(cx - shank / 2, topY - 2)
                            ctx.moveTo(cx + shank / 2, topY - 14); ctx.lineTo(cx + shank / 2, topY - 2)
                            ctx.moveTo(cx - shank / 2, topY - 12); ctx.lineTo(cx + shank / 2, topY - 12)
                            ctx.stroke()
                            ctx.setLineDash([])

                            // D（底部）
                            ctx.setLineDash([3, 3])
                            ctx.beginPath()
                            ctx.moveTo(cx - r, botY + 14); ctx.lineTo(cx - r, botY + 2)
                            ctx.moveTo(cx + r, botY + 14); ctx.lineTo(cx + r, botY + 2)
                            ctx.moveTo(cx - r, botY + 12); ctx.lineTo(cx + r, botY + 12)
                            ctx.stroke()
                            ctx.setLineDash([])

                            // 文字
                            ctx.fillStyle = "#4b5563"
                            ctx.font = "11px 'Microsoft YaHei'"
                            ctx.textAlign = "center"
                            ctx.fillText("DB", cx, topY - 20)
                            ctx.fillText("D", cx, botY + 30)
                            ctx.fillText("LT", xLT + 20, (topY + botY) / 2)
                            ctx.textAlign = "right"
                            ctx.fillText("LC", xLC - 10, (fluteTop + botY) / 2)
                            ctx.textAlign = "left"
                            ctx.fillText("B", cx + r + 8, botY - r)
                        }
                    }
                }

                // —— 右：刃部参数 / 非刃部参数 / 转速进给 ——
                Column {
                    width: parent.width - (parent.width - 10) * 0.42 - 10
                    spacing: 10

                    // 刃部参数
                    Rectangle {
                        width: parent.width
                        height: 176
                        color: "#ffffff"
                        border.color: root.lineColor
                        border.width: 1
                        radius: 3

                        Text {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 7
                            text: "刃部参数"
                            color: "#2b3038"
                            font.pixelSize: 12
                            font.bold: true
                            font.family: Theme.fontFamily
                        }

                        Column {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.right: parent.right
                            anchors.rightMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 30
                            spacing: 5

                            FormRow { label: "直径(D):";    labelWidth: 78; text: String(root.p.D === undefined ? "" : root.p.D) }
                            FormRow { label: "刃部长度(LC):"; labelWidth: 78; text: String(root.p.LC === undefined ? "" : root.p.LC) }
                            FormRow { label: "锥度(B):";    labelWidth: 78; text: String(root.p.B === undefined ? "" : root.p.B) }
                            FormRow { label: "刀刃数:";     labelWidth: 78; text: String(root.p.flutes === undefined ? "" : root.p.flutes) }
                        }
                    }

                    // 非刃部参数
                    Rectangle {
                        width: parent.width
                        height: 176
                        color: "#ffffff"
                        border.color: root.lineColor
                        border.width: 1
                        radius: 3

                        Text {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 7
                            text: "非刃部参数"
                            color: "#2b3038"
                            font.pixelSize: 12
                            font.bold: true
                            font.family: Theme.fontFamily
                        }

                        Row {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 28
                            spacing: 12

                            Repeater {
                                model: ["笔直", "台阶", "坐标化"]

                                Row {
                                    spacing: 4
                                    height: 24

                                    Rectangle {
                                        width: 13
                                        height: 13
                                        radius: 6.5
                                        anchors.verticalCenter: parent.verticalCenter
                                        color: "transparent"
                                        border.color: index === (root.p.mode || 0) ? "#2f6fd0" : "#9aa0a8"
                                        border.width: 1

                                        Rectangle {
                                            anchors.centerIn: parent
                                            width: 7
                                            height: 7
                                            radius: 3.5
                                            color: "#2f6fd0"
                                            visible: index === (root.p.mode || 0)
                                        }
                                    }
                                    Text {
                                        text: modelData
                                        color: "#2b3038"
                                        font.pixelSize: 12
                                        font.family: Theme.fontFamily
                                        anchors.verticalCenter: parent.verticalCenter
                                    }
                                    MouseArea {
                                        anchors.fill: parent
                                        cursorShape: Qt.PointingHandCursor
                                        onClicked: if (root.params) root.params.mode = index
                                    }
                                }
                            }
                        }

                        Column {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.right: parent.right
                            anchors.rightMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 68
                            spacing: 5

                            FormRow { label: "刀具总长(LT):"; labelWidth: 92; text: String(root.p.LT === undefined ? "" : root.p.LT) }
                            FormRow { label: "刀杆直径(DB):"; labelWidth: 92; text: String(root.p.DB === undefined ? "" : root.p.DB) }
                        }
                    }

                    // 转速/进给
                    Rectangle {
                        width: parent.width
                        height: 118
                        color: "#ffffff"
                        border.color: root.lineColor
                        border.width: 1
                        radius: 3

                        Text {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 7
                            text: "转速/进给"
                            color: "#2b3038"
                            font.pixelSize: 12
                            font.bold: true
                            font.family: Theme.fontFamily
                        }

                        Column {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.right: parent.right
                            anchors.rightMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 32
                            spacing: 6

                            FormRow { label: "进给率:";   labelWidth: 78; text: String(root.p.feed === undefined ? "" : root.p.feed) }
                            FormRow { label: "主轴转速:"; labelWidth: 78; text: String(root.p.speed === undefined ? "" : root.p.speed) }
                        }
                    }
                }
            }
        }
    }
}
