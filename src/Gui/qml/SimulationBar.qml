import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0

// 仿真播放控制条：悬浮在视口底部，提供播放/暂停、单步前进/后退、重置与进度拖动。
Rectangle {
    id: bar

    // 由 CamxWindow.qml 注入 SimulationController（CAMX.Simulation 1.0）
    property var controller: null

    visible: controller ? controller.ready : false
    width: 400
    height: 48
    radius: 24
    color: "#eef5f5f5"
    border.color: Theme.borderLight
    border.width: 1

    Row {
        anchors.centerIn: parent
        spacing: 4

        ToolIconButton {
            icon: "step_back"
            tooltip: "上一步"
            onClicked: if (bar.controller) bar.controller.stepBackward()
        }
        ToolIconButton {
            icon: bar.controller ? (bar.controller.playing ? "pause" : "play") : "play"
            tooltip: bar.controller ? (bar.controller.playing ? "暂停" : "播放") : "播放"
            onClicked: {
                if (!bar.controller) return
                if (bar.controller.playing) bar.controller.pause()
                else bar.controller.play()
            }
        }
        ToolIconButton {
            icon: "step_forward"
            tooltip: "下一步"
            onClicked: if (bar.controller) bar.controller.stepForward()
        }
        ToolIconButton {
            icon: "reset"
            tooltip: "重置"
            onClicked: if (bar.controller) bar.controller.reset()
        }
        ToolIconButton {
            icon: "subdivide"
            tooltip: "播放中静态细分（高模）"
            active: bar.controller ? bar.controller.playSubdivide : false
            onClicked: if (bar.controller) bar.controller.playSubdivide = !bar.controller.playSubdivide
        }

        Slider {
            id: progress
            width: 150
            height: 34
            from: 0
            to: Math.max(1, bar.controller ? bar.controller.totalSteps : 1)
            value: bar.controller ? bar.controller.currentStep : 0
            onMoved: if (bar.controller) bar.controller.seekTo(value)
        }

        Text {
            height: 34
            verticalAlignment: Text.AlignVCenter
            text: (bar.controller ? bar.controller.currentStep : 0) + "/"
                  + (bar.controller ? bar.controller.totalSteps : 0)
            color: Theme.text
            font.pixelSize: 12
            font.family: Theme.fontFamily
        }
    }
}
