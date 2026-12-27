import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 机床门开关按钮（机床仿真模式工具栏）：一次点击打开/关闭双开门。
Item {
    id: root
    property var target: null
    property bool open: target ? target.machineDoorOpen : false

    width: 70
    height: 46

    Column {
        id: col
        spacing: 4
        anchors.horizontalCenter: parent.horizontalCenter

        Text {
            text: Lang.t("机床门")
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }

        Rectangle {
            id: btn
            width: 70
            height: 28
            radius: 4
            color: root.open ? Theme.accent : Theme.bg
            border.color: Theme.accent
            border.width: 1

            Text {
                anchors.centerIn: parent
                text: root.open ? Lang.t("关门") : Lang.t("开门")
                color: root.open ? "#ffffff" : Theme.text
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }

            MouseArea {
                anchors.fill: parent
                cursorShape: Qt.PointingHandCursor
                hoverEnabled: true
                onClicked: {
                    if (root.target && root.target.toggleMachineDoor)
                        root.target.toggleMachineDoor()
                }
            }
            ToolTip.visible: hover.hovered
            ToolTip.text: Lang.t("打开 / 关闭机床防护门")
            ToolTip.delay: 400
            HoverHandler { id: hover }
        }
    }
}
