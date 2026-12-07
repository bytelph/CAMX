import QtQuick
import CAMX.Theme 1.0

// 扫掠体显示开关：
//   开 = 以半透明“透视”方式显示刀具沿 S 刀路的扫掠包络（可透过毛坯看到）
//   关 = 隐藏
// 已有缓存时立即显示/隐藏；否则在下一次运行开始时构建。
Item {
    id: root

    property var target: null       // CamxWindow（提供 setSimulationSweptVolume / simulationSweptVolume）
    property bool showSwept: false
    property bool running: false

    width: col.implicitWidth
    height: col.implicitHeight

    Column {
        id: col
        spacing: 6

        Text {
            text: "扫掠体"
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }

        Row {
            spacing: 8

            Item {
                width: 44
                height: 22
                anchors.verticalCenter: parent.verticalCenter

                Rectangle {
                    anchors.fill: parent
                    radius: 11
                    color: root.showSwept ? "#0e87c9" : Theme.borderLight
                    Behavior on color { ColorAnimation { duration: 120 } }
                }

                Rectangle {
                    width: 18
                    height: 18
                    radius: 9
                    y: 2
                    x: root.showSwept ? parent.width - 20 : 2
                    color: "#ffffff"
                    Behavior on x {
                        NumberAnimation { duration: 120; easing.type: Easing.OutCubic }
                    }
                }

                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: {
                        if (root.target && root.target.setSimulationSweptVolume)
                            root.target.setSimulationSweptVolume(!root.showSwept)
                    }
                }
            }

            Text {
                anchors.verticalCenter: parent.verticalCenter
                text: root.showSwept ? "显示扫掠体" : "隐藏扫掠体"
                color: Theme.text
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }
        }

        Text {
            visible: root.running && !root.showSwept
            text: "下次运行生效"
            color: "#b45309"
            font.pixelSize: 9
            font.family: Theme.fontFamily
        }
    }
}
