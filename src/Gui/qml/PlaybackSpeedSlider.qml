import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 动画/面片更新播放速度滑块（0.02×..1.0×，1.0 = 最大速度）。
// 只控制显示节奏（实时动画刷新/回放帧率），不修改仿真计算与 Z-MAP/Tri-Dexel 数据。
Item {
    id: root

    property var target: null       // CamxWindow（提供 setSimulationPlaybackSpeed）
    property real speed: 1.0        // 0.02..1.0，1.0 = 最大速度
    readonly property real minSpeed: 0.02
    readonly property real frac: Math.max(0, Math.min(1,
        (Math.max(minSpeed, speed) - minSpeed) / (1.0 - minSpeed)))

    width: col.implicitWidth
    height: col.implicitHeight

    function setFromX(px) {
        var w = Math.max(1, slider.width - sliderHandle.width)
        var f = Math.max(0, Math.min(1, (px - sliderHandle.width * 0.5) / w))
        var v = minSpeed + f * (1.0 - minSpeed)
        if (root.target && root.target.setSimulationPlaybackSpeed)
            root.target.setSimulationPlaybackSpeed(v)
    }

    Column {
        id: col
        spacing: 4

        Text {
            text: Lang.t("动画速度")
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }

        Row {
            spacing: 8

            Item {
                id: slider
                width: 112
                height: 20
                anchors.verticalCenter: parent.verticalCenter

                Rectangle {
                    anchors.verticalCenter: parent.verticalCenter
                    width: parent.width
                    height: 4
                    radius: 2
                    color: Theme.borderLight
                }

                Rectangle {
                    anchors.verticalCenter: parent.verticalCenter
                    width: root.frac * (parent.width - sliderHandle.width) + sliderHandle.width * 0.5
                    height: 4
                    radius: 2
                    color: Theme.accent
                }

                Rectangle {
                    id: sliderHandle
                    width: 12
                    height: 12
                    radius: 6
                    anchors.verticalCenter: parent.verticalCenter
                    x: root.frac * (parent.width - width)
                    color: sliderMouse.pressed ? Theme.accent : Theme.bg
                    border.color: Theme.accent
                    border.width: 1.5
                }

                MouseArea {
                    id: sliderMouse
                    anchors.fill: parent
                    anchors.topMargin: -4
                    anchors.bottomMargin: -4
                    hoverEnabled: true
                    cursorShape: Qt.PointingHandCursor
                    onPressed: function(m) { root.setFromX(m.x) }
                    onPositionChanged: function(m) { if (pressed) root.setFromX(m.x) }
                }

                ToolTip.visible: sliderMouse.containsMouse
                ToolTip.text: Lang.t("只调节动画/面片刷新速度，不改变底层仿真计算（Tri-Dexel / Z-MAP）")
                ToolTip.delay: 400
            }

            Text {
                anchors.verticalCenter: parent.verticalCenter
                width: 38
                text: root.speed >= 0.999 ? Lang.t("最大") : Math.round(root.speed * 100) + "%"
                color: Theme.text
                font.pixelSize: 10
                font.family: Theme.fontFamily
            }
        }
    }
}
