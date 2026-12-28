import QtQuick
import CAMX.Theme 1.0

// 可展开的树节点（无子节点时自动隐藏箭头；forceExpandable 可强制显示箭头）
Column {
    id: section
    property string title: ""
    property bool expanded: true
    property int level: 0
    property bool selected: false
    property bool showAddButton: false
    property bool forceExpandable: false
    default property alias content: contentColumn.data

    signal clicked()
    signal contextMenuRequested(Item source, real x, real y)
    signal addRequested(Item source, real x, real y)

    readonly property bool hasChildren: forceExpandable || contentColumn.children.length > 0

    width: parent.width

    // 表头
    Item {
        width: parent.width
        height: 26
        Rectangle {
            anchors.fill: parent
            color: section.selected ? "#cfe0f5"
                   : (headerMouse.containsMouse ? "#d8d8d8" : "transparent")
        }
        Text {
            id: titleText
            anchors.left: parent.left
            anchors.leftMargin: 8 + section.level * 14
            anchors.right: addBtn.visible ? addBtn.left : parent.right
            anchors.rightMargin: 4
            anchors.verticalCenter: parent.verticalCenter
            text: (section.hasChildren
                   ? (section.expanded ? "▾ " : "▸ ")
                   : "") + section.title
            color: "#1a1a1a"   // 浅灰面板上的深色标题文字
            font.pixelSize: 12
            font.bold: true
            font.family: Theme.fontFamily
            elide: Text.ElideRight
        }
        MouseArea {
            id: headerMouse
            anchors.fill: parent
            hoverEnabled: true
            acceptedButtons: Qt.LeftButton | Qt.RightButton
            cursorShape: Qt.PointingHandCursor
            onClicked: function(mouse) {
                if (mouse.button === Qt.RightButton) {
                    section.contextMenuRequested(section, mouse.x, mouse.y)
                } else {
                    section.clicked()
                    section.expanded = !section.expanded
                }
            }
        }
        // 悬停时显示的「+」按钮（程序节点新增入口）
        Rectangle {
            id: addBtn
            visible: section.showAddButton && (headerMouse.containsMouse || addMouse.containsMouse)
            anchors.right: parent.right
            anchors.rightMargin: 6
            anchors.verticalCenter: parent.verticalCenter
            width: 16
            height: 16
            radius: 3
            color: addMouse.containsMouse ? "#c8ccd2" : "transparent"
            Text {
                anchors.centerIn: parent
                text: "+"
                color: "#33383f"
                font.pixelSize: 14
                font.bold: true
                font.family: Theme.fontFamily
            }
            MouseArea {
                id: addMouse
                anchors.fill: parent
                hoverEnabled: true
                cursorShape: Qt.PointingHandCursor
                onClicked: section.addRequested(section, section.width - 140, 24)
            }
        }
    }

    Column {
        id: contentColumn
        width: parent.width
        visible: section.expanded
    }
}
