import QtQuick
import CAMX.Theme 1.0

// 树叶子节点（detail 为右侧附加说明文本，如当前机床/导入文件名）
Item {
    id: row
    property string label: ""
    property string detail: ""
    property int level: 0
    property bool selected: false

    signal clicked()
    signal contextMenuRequested(Item source, real x, real y)

    width: parent.width
    height: 24

    Rectangle {
        anchors.fill: parent
        color: row.selected ? "#cfe0f5"
               : (mouse.containsMouse ? "#d8d8d8" : "transparent")
    }
    Text {
        anchors.left: parent.left
        anchors.leftMargin: 8 + row.level * 14 + 12
        anchors.right: detailText.visible ? detailText.left : parent.right
        anchors.rightMargin: 6
        anchors.verticalCenter: parent.verticalCenter
        text: row.label
        color: "#333333"   // 浅灰面板上的深色正文文字
        font.pixelSize: 12
        font.family: Theme.fontFamily
        elide: Text.ElideRight
    }
    Text {
        id: detailText
        visible: row.detail !== ""
        anchors.right: parent.right
        anchors.rightMargin: 8
        anchors.verticalCenter: parent.verticalCenter
        width: Math.min(implicitWidth, parent.width * 0.5)
        text: row.detail
        color: "#6b7280"
        font.pixelSize: 10
        font.family: Theme.fontFamily
        horizontalAlignment: Text.AlignRight
        elide: Text.ElideMiddle
    }
    MouseArea {
        id: mouse
        anchors.fill: parent
        hoverEnabled: true
        acceptedButtons: Qt.LeftButton | Qt.RightButton
        cursorShape: Qt.PointingHandCursor
        onClicked: function(m) {
            if (m.button === Qt.RightButton)
                row.contextMenuRequested(row, m.x, m.y)
            else
                row.clicked()
        }
    }
}
