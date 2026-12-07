import QtQuick
import CAMX.Theme 1.0

// 仿真结果模式开关：
//   开 = 只显示最终结果（运行中不刷新中间帧，结束时一次显示）
//   关 = 逐段动画
// 变更在下次运行仿真时生效；运行中显示“下次运行生效”。
Item {
    id: root

    property var target: null       // CamxWindow（提供 setSimulationFinalOnly / simulationFinalOnly）
    property bool finalOnly: false  // 当前模式
    property bool running: false

    width: col.implicitWidth
    height: col.implicitHeight

    Column {
        id: col
        spacing: 6

        Text {
            text: "结果"
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }

        Row {
            spacing: 8

            // 胶囊开关
            Item {
                width: 44
                height: 22
                anchors.verticalCenter: parent.verticalCenter

                Rectangle {
                    anchors.fill: parent
                    radius: 11
                    color: root.finalOnly ? "#d97706" : Theme.borderLight
                    Behavior on color { ColorAnimation { duration: 120 } }
                }

                Rectangle {
                    width: 18
                    height: 18
                    radius: 9
                    y: 2
                    x: root.finalOnly ? parent.width - 20 : 2
                    color: "#ffffff"
                    Behavior on x {
                        NumberAnimation { duration: 120; easing.type: Easing.OutCubic }
                    }
                }

                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: {
                        if (root.target && root.target.setSimulationFinalOnly)
                            root.target.setSimulationFinalOnly(!root.finalOnly)
                    }
                }
            }

            Text {
                anchors.verticalCenter: parent.verticalCenter
                text: root.finalOnly ? "只显示最终结果" : "逐段动画"
                color: Theme.text
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }
        }

        Text {
            visible: root.running
            text: "下次运行生效"
            color: "#b45309"
            font.pixelSize: 9
            font.family: Theme.fontFamily
        }
    }
}
