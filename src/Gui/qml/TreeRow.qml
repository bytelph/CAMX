import QtQuick
import CAMX.Theme 1.0

// 树叶子节点
Item {
    id: row
    property string label: ""
    property int level: 0
    // 是否为操作树当前焦点节点（选中高亮）
    property bool selected: false
    // 点击信号（供需要选中/高亮的树节点使用）
    signal clicked()

    width: parent.width
    height: 24

    Rectangle {
        anchors.fill: parent
        color: row.selected ? "#d6e4f7"
                             : (mouse.containsMouse ? "#d8d8d8" : "transparent")
    }
    // 树形结构线：水平分支（父节点竖线 → 本行文字），仅二级及以下子项显示
    Rectangle {
        visible: row.level > 0
        x: 8 + (row.level - 1) * 14 + 5
        anchors.verticalCenter: parent.verticalCenter
        width: visible ? 14 * row.level + 5 : 0
        height: 1
        color: "#c9ced6"
    }
    Text {
        anchors.left: parent.left
        anchors.leftMargin: 8 + row.level * 14 + 12
        anchors.right: parent.right
        anchors.rightMargin: 8
        anchors.verticalCenter: parent.verticalCenter
        text: row.label
        color: "#333333"   // 浅灰面板上的深色正文文字
        font.pixelSize: 12
        font.family: Theme.fontFamily
        elide: Text.ElideRight
    }
    MouseArea {
        id: mouse
        anchors.fill: parent
        hoverEnabled: true
        cursorShape: Qt.PointingHandCursor
        onClicked: row.clicked()
    }
}
