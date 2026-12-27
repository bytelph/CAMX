import QtQuick
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 仿真刀具显示开关：开 = 视口显示运动刀具，关 = 隐藏（不影响仿真）。
Item {
    id: root

    property var target: null       // CamxWindow（提供 setSimulationToolVisible / simulationToolVisible）
    property bool toolVisible: true

    width: col.implicitWidth
    height: col.implicitHeight

    Column {
        id: col
        spacing: 2

        Text {
            text: Lang.t("刀具")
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
                    color: root.toolVisible ? "#0e87c9" : Theme.borderLight
                    Behavior on color { ColorAnimation { duration: 120 } }
                }

                Rectangle {
                    width: 18
                    height: 18
                    radius: 9
                    y: 2
                    x: root.toolVisible ? parent.width - 20 : 2
                    color: "#ffffff"
                    Behavior on x {
                        NumberAnimation { duration: 120; easing.type: Easing.OutCubic }
                    }
                }

                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: {
                        if (root.target && root.target.setSimulationToolVisible)
                            root.target.setSimulationToolVisible(!root.toolVisible)
                    }
                }
            }

            Text {
                anchors.verticalCenter: parent.verticalCenter
                text: root.toolVisible ? Lang.t("显示刀具") : Lang.t("隐藏刀具")
                color: Theme.text
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }
        }
    }
}
