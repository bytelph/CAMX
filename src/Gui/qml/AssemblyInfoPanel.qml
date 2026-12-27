import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 装配信息面板：点击装备树根节点（T+刀号）时显示在中间窗口
// 描述 / 刀具号 / ID + 偏置、寄存、装夹页签 + 装夹点/装夹角度 + 自动装夹/自动对刀
Item {
    id: root
    property var node: null
    property int tab: 2                 // 0=偏置 1=寄存 2=装夹
    readonly property color lineColor: "#dde1e6"

    Rectangle {
        anchors.fill: parent
        color: "#ffffff"
        border.color: "#d3d7dc"
        border.width: 1
        radius: 3

        Column {
            anchors.top: parent.top
            anchors.topMargin: 14
            anchors.left: parent.left
            anchors.leftMargin: 16
            anchors.right: parent.right
            anchors.rightMargin: 16
            spacing: 9

            FormRow { label: Lang.t("描述:"); labelWidth: 66; text: root.node ? root.node.asmDesc : "" }
            FormRow { label: Lang.t("刀具号:"); labelWidth: 66; text: root.node ? String(root.node.number) : "" }
            FormRow { label: "ID:"; labelWidth: 66; text: root.node ? root.node.asmId : "" }

            // 页签：偏置 / 寄存 / 装夹
            Item {
                width: parent.width
                height: 30

                Row {
                    anchors.left: parent.left
                    anchors.bottom: parent.bottom
                    spacing: 2

                    Repeater {
                        model: [Lang.t("偏置"), Lang.t("寄存"), Lang.t("装夹")]

                        Item {
                            width: tabLabel.implicitWidth + 28
                            height: 28

                            Text {
                                id: tabLabel
                                anchors.centerIn: parent
                                text: modelData
                                color: index === root.tab ? "#2f6fd0" : "#6b7280"
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                            }
                            Rectangle {
                                anchors.bottom: parent.bottom
                                anchors.horizontalCenter: parent.horizontalCenter
                                width: parent.width
                                height: 2
                                color: index === root.tab ? "#2f6fd0" : "transparent"
                            }
                            MouseArea {
                                anchors.fill: parent
                                hoverEnabled: true
                                cursorShape: Qt.PointingHandCursor
                                onClicked: root.tab = index
                            }
                        }
                    }
                }

                Rectangle {
                    anchors.bottom: parent.bottom
                    anchors.left: parent.left
                    anchors.right: parent.right
                    height: 1
                    color: root.lineColor
                }
            }

            // —— 偏置 ——
            Column {
                width: parent.width
                spacing: 6
                visible: root.tab === 0

                FormRow { label: Lang.t("偏置号:");   labelWidth: 66; text: "0" }
                FormRow { label: Lang.t("长度偏置:"); labelWidth: 66; text: "0 mm" }
                FormRow { label: Lang.t("半径偏置:"); labelWidth: 66; text: "0 mm" }
            }

            // —— 寄存 ——
            Column {
                width: parent.width
                spacing: 6
                visible: root.tab === 1

                FormRow { label: Lang.t("寄存器:");   labelWidth: 66; text: "0" }
                FormRow { label: Lang.t("刀具寿命:"); labelWidth: 66; text: "0 min" }
                FormRow { label: Lang.t("剩余寿命:"); labelWidth: 66; text: "0 min" }
            }

            // —— 装夹 ——
            Column {
                width: parent.width
                spacing: 6
                visible: root.tab === 2

                FormRow { label: Lang.t("装夹点:");   labelWidth: 66; text: root.node ? root.node.clampPoint : "0, 0, 188.9 mm" }
                FormRow { label: Lang.t("装夹角度:"); labelWidth: 66; text: "0, 0, 0 °" }

                Row {
                    spacing: 8
                    DialogButton {
                        width: 96
                        text: Lang.t("自动装夹")
                        onClicked: console.log("自动装夹（待接入）")
                    }
                    DialogButton {
                        width: 96
                        text: Lang.t("自动对刀")
                        onClicked: console.log("自动对刀（待接入）")
                    }
                }
            }
        }
    }
}
