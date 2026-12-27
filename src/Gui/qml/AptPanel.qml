import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// APT 刀路内容面板：悬浮在项目树右侧，显示 APT/CLS 原文；仿真时高亮并自动滚动到当前行。
// 顶部提供播放/暂停/停止、倍速切换，并显示加工时长与当前进给速度。
Rectangle {
    id: panel
    property var cam: null
    // 默认关闭：只有点击树节点右键「仿真」时由 CamxWindow 打开（导入 APT 不自动弹出）。
    property bool closed: true
    // Agent 模式（由 CamxWindow 传入 root.agentMode）：开启时隐藏本面板，退出后恢复显示
    // （closed 仍为 false、aptSourceLines 仍存在时自动重新可见）。
    property bool agentMode: false

    // 可选播放倍速（点击芯片切换）
    property var speeds: [0.5, 1.0, 2.0, 5.0]

    visible: cam && cam.aptSourceLines && cam.aptSourceLines.length > 0 && !closed && !agentMode
    width: 320
    radius: 6
    color: "#ffffff"
    border.color: Qt.rgba(0, 0, 0, 0.14)
    border.width: 1

    // 当前高亮行（0 起，-1 = 无）；仿真推进时跟随刀具位置。
    readonly property int highlightLine:
        cam && cam.aptSimulation ? cam.aptSimulation.lineIndex : -1

    // 上一次自动滚动到的高亮行：只在行号变化时才滚动，避免每帧 positionViewAtIndex
    // 反复定位（仿真时该调用每 33ms 一次，会让列表滚动卡顿）。
    property int lastScrolledLine: -1

    // 秒 → "mm:ss"
    function fmtTime(sec) {
        if (!sec || sec <= 0 || !isFinite(sec))
            return "00:00"
        var s = Math.floor(sec)
        var m = Math.floor(s / 60)
        var r = s % 60
        return (m < 10 ? "0" + m : m) + ":" + (r < 10 ? "0" + r : r)
    }

    // 进给（mm/min）→ 文本；0 = 快速
    function fmtSpeed(feed) {
        if (!feed || feed <= 0)
            return Lang.t("快速")
        return Math.round(feed) + " mm/min"
    }

    Column {
        anchors.fill: parent
        anchors.margins: 6
        spacing: 4

        // 标题栏：标题 + 关闭
        Row {
            id: headerRow
            width: parent.width
            height: 22

            Text {
                id: titleText
                anchors.verticalCenter: parent.verticalCenter
                text: Lang.t("APT 刀路")
                color: "#1a1a1a"
                font.pixelSize: 12
                font.bold: true
                font.family: Theme.fontFamily
            }

            // 关闭（面板下次开始仿真时重新打开）
            Rectangle {
                id: closeButton
                anchors.right: parent.right
                anchors.verticalCenter: parent.verticalCenter
                width: 20
                height: 20
                radius: 3
                color: closeMouse.containsMouse ? "#eef1f5" : "transparent"
                border.color: Qt.rgba(0, 0, 0, 0.16)
                border.width: 1
                Text {
                    anchors.centerIn: parent
                    text: "×"
                    color: "#4b5563"
                    font.pixelSize: 13
                    font.family: Theme.fontFamily
                }
                MouseArea {
                    id: closeMouse
                    anchors.fill: parent
                    hoverEnabled: true
                    cursorShape: Qt.PointingHandCursor
                    onClicked: panel.closed = true
                }
            }
        }

        // 播放控制栏：播放/暂停 + 停止 + 倍速芯片
        Row {
            id: transportRow
            width: parent.width
            height: 22
            spacing: 6

            // 播放 / 暂停（单按钮随状态切换标签）
            Rectangle {
                id: playButton
                anchors.verticalCenter: parent.verticalCenter
                width: 52
                height: 20
                radius: 3
                readonly property bool playing:
                    panel.cam && panel.cam.aptSimulation
                    && panel.cam.aptSimulation.running && !panel.cam.aptSimulation.paused
                color: playMouse.containsMouse
                       ? (playing ? "#2b5fb8" : "#eef1f5")
                       : (playing ? "#2f6fd0" : "#f5f6f8")
                border.color: playing ? "#2f6fd0" : Qt.rgba(0, 0, 0, 0.18)
                border.width: 1
                Text {
                    anchors.centerIn: parent
                    text: parent.playing ? Lang.t("暂停") : Lang.t("播放")
                    color: parent.playing ? "#ffffff" : "#3a3f45"
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                }
                MouseArea {
                    id: playMouse
                    anchors.fill: parent
                    hoverEnabled: true
                    cursorShape: Qt.PointingHandCursor
                    onClicked: {
                        if (!panel.cam)
                            return
                        var s = panel.cam.aptSimulation
                        if (s && s.running && !s.paused)
                            panel.cam.pauseAptSimulation()
                        else
                            panel.cam.playAptSimulation()
                    }
                }
            }

            // 停止（回到起点、恢复完整刀路）
            Rectangle {
                id: stopButton
                anchors.verticalCenter: parent.verticalCenter
                width: 46
                height: 20
                radius: 3
                visible: panel.cam && panel.cam.aptSimulation
                         && (panel.cam.aptSimulation.running || panel.cam.aptSimulation.paused)
                color: stopMouse.containsMouse ? "#f4d7d5" : "#fbeae9"
                border.color: "#d8847f"
                border.width: 1
                Text {
                    anchors.centerIn: parent
                    text: Lang.t("停止")
                    color: "#b0453c"
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                }
                MouseArea {
                    id: stopMouse
                    anchors.fill: parent
                    hoverEnabled: true
                    cursorShape: Qt.PointingHandCursor
                    onClicked: if (panel.cam) panel.cam.stopAptSimulation()
                }
            }

            // 倍速芯片
            Row {
                anchors.verticalCenter: parent.verticalCenter
                spacing: 4
                Repeater {
                    model: [0.5, 1.0, 2.0, 5.0]
                    Rectangle {
                        width: 34
                        height: 18
                        radius: 3
                        readonly property real speed: modelData
                        readonly property bool selected:
                            panel && panel.cam
                            && Math.abs(panel.cam.aptSimulation.speed - speed) < 0.01
                        color: chipMouse.containsMouse
                               ? (selected ? "#2b5fb8" : "#eef1f5")
                               : (selected ? "#2f6fd0" : "transparent")
                        border.color: selected ? "#2f6fd0" : Qt.rgba(0, 0, 0, 0.16)
                        border.width: 1
                        Text {
                            anchors.centerIn: parent
                            text: parent.speed + "×"
                            color: parent.selected ? "#ffffff" : "#4b5563"
                            font.pixelSize: 11
                            font.family: Theme.fontFamily
                        }
                        MouseArea {
                            id: chipMouse
                            anchors.fill: parent
                            hoverEnabled: true
                            cursorShape: Qt.PointingHandCursor
                            onClicked: if (panel && panel.cam) panel.cam.setAptSimulationSpeed(parent.speed)
                        }
                    }
                }
            }
        }

        // 信息栏：加工时长（已用/全程）+ 当前进给速度
        Row {
            id: infoRow
            width: parent.width
            height: 16

            Text {
                anchors.verticalCenter: parent.verticalCenter
                readonly property var s: panel.cam ? panel.cam.aptSimulation : null
                text: Lang.t("加工时长 ") + panel.fmtTime(s ? s.elapsed : 0) + " / " + panel.fmtTime(s ? s.totalTime : 0)
                color: "#6b7280"
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }

            Text {
                anchors.verticalCenter: parent.verticalCenter
                anchors.right: parent.right
                readonly property var s: panel.cam ? panel.cam.aptSimulation : null
                text: Lang.t("速度 ") + panel.fmtSpeed(s ? s.currentFeed : 0)
                color: "#6b7280"
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }
        }

        // APT 原文列表：固定行高 + 当前行高亮
        ListView {
            id: lineList
            width: parent.width
            height: Math.max(0, parent.height - 72)
            clip: true
            model: panel.cam ? panel.cam.aptSourceLines : []
            delegate: Rectangle {
                width: ListView.view.width
                height: 16
                color: index === panel.highlightLine ? "#fff2b0" : "transparent"
                Text {
                    anchors.fill: parent
                    anchors.leftMargin: 4
                    verticalAlignment: Text.AlignVCenter
                    text: modelData
                    color: "#333333"
                    font.family: "Consolas"
                    font.pixelSize: 11
                    elide: Text.ElideRight
                }
            }
            ScrollBar.vertical: ScrollBar { }
        }
    }

    // 仿真推进 → 滚动到当前高亮行
    Connections {
        target: panel.cam
        ignoreUnknownSignals: true
        function onAptSimulationChanged() {
            if (!panel.cam)
                return
            var idx = panel.cam.aptSimulation.lineIndex
            if (idx >= 0 && idx !== panel.lastScrolledLine) {
                panel.lastScrolledLine = idx
                lineList.positionViewAtIndex(idx, ListView.Contain)
            }
        }
    }
}
