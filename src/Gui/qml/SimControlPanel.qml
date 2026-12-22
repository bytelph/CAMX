import QtQuick
import CAMX.Theme 1.0

// 仿真控制（暂停/重置）+ 动画速度滑块，上下两行组合。
Item {
    id: root
    property var host: null       // Ribbon（提供 iconForAction / triggerAction）
    property var target: null     // CamxWindow
    property var actions: []

    width: col.implicitWidth
    height: col.implicitHeight

    Column {
        id: col
        spacing: 2

        Row {
            anchors.horizontalCenter: parent.horizontalCenter
            spacing: 2

            Repeater {
                model: root.actions
                RibbonButton {
                    text: modelData
                    icon: root.host ? root.host.iconForAction(modelData) : ""
                    onClicked: if (root.host) root.host.triggerAction(modelData)
                }
            }
        }

        PlaybackSpeedSlider {
            anchors.horizontalCenter: parent.horizontalCenter
            target: root.target
            speed: root.target ? root.target.simulationPlaybackSpeed : 1.0
        }
    }
}
