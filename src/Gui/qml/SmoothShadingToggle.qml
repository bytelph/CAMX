import QtQuick
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 仿真毛坯着色模式开关：
//   开 = AIS_Shape 光滑着色（平滑法线 + 默认材质高光，与扫掠体同款）
//   关 = MeshVS_Mesh 哑光着色（默认）
// 只切换显示对象，不改变仿真数据；当前画面立即重绘。
Item {
    id: root

    property var target: null       // CamxWindow（提供 setSimulationSmoothShading / simulationSmoothShading）
    property bool smooth: false

    width: col.implicitWidth
    height: col.implicitHeight

    Column {
        id: col
        spacing: 2

        Text {
            text: Lang.t("毛坯")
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
                    color: root.smooth ? "#0e87c9" : Theme.borderLight
                    Behavior on color { ColorAnimation { duration: 120 } }
                }

                Rectangle {
                    width: 18
                    height: 18
                    radius: 9
                    y: 2
                    x: root.smooth ? parent.width - 20 : 2
                    color: "#ffffff"
                    Behavior on x {
                        NumberAnimation { duration: 120; easing.type: Easing.OutCubic }
                    }
                }

                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: {
                        if (root.target && root.target.setSimulationSmoothShading)
                            root.target.setSimulationSmoothShading(!root.smooth)
                    }
                }
            }

            Text {
                anchors.verticalCenter: parent.verticalCenter
                text: root.smooth ? Lang.t("光滑着色") : Lang.t("哑光着色")
                color: Theme.text
                font.pixelSize: 11
                font.family: Theme.fontFamily
            }
        }
    }
}
