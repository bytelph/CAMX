import QtQuick
import CAMX.Theme 1.0

// 可展开的树节点（无子节点时自动隐藏箭头）
Column {
    id: section
    property string title: ""
    property bool expanded: true
    property int level: 0
    // 是否为操作树当前焦点节点（表头选中高亮）
    property bool selected: false
    // 点击表头信号（供操作树切换焦点；表头仍同时切换展开/折叠）
    signal headerClicked()
    default property alias content: contentColumn.data
    // 是否有子内容 → 表头前显示 ▾ / ▸ 展开图标。
    // 默认按「可见且有高度」的子项自动判断（隐藏的空态提示与高度为 0 的 Repeater 都不算）；
    // 已知内容归属的调用方可显式绑定（折叠后子项不可见时自动判断会失效）。
    property bool hasContent: {
        for (var i = 0; i < contentColumn.children.length; ++i) {
            var c = contentColumn.children[i]
            if (c.visible && c.height > 0)
                return true
        }
        return false
    }

    // 树形结构线：竖线 x 坐标（位于展开箭头下方），竖线止于最后一个可见子项的垂直中线
    readonly property real branchX: 8 + section.level * 14 + 5
    readonly property real branchEndY: {
        var c = contentColumn.children
        var total = 0
        var lastH = 0
        for (var i = 0; i < c.length; ++i) {
            if (c[i].visible && c[i].height > 0) {
                total += c[i].height
                lastH = c[i].height
            }
        }
        return total - lastH / 2
    }

    width: parent.width

    // 表头
    Item {
        width: parent.width
        height: 26
        Rectangle {
            anchors.fill: parent
            color: section.selected ? "#d6e4f7"
                                     : (headerMouse.containsMouse ? "#d8d8d8" : "transparent")
        }
        Text {
            anchors.left: parent.left
            anchors.leftMargin: 8 + section.level * 14
            anchors.right: parent.right
            anchors.rightMargin: 8
            anchors.verticalCenter: parent.verticalCenter
            text: (section.hasContent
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
            cursorShape: Qt.PointingHandCursor
            onClicked: {
                section.headerClicked()
                section.expanded = !section.expanded
            }
        }
    }

    // 子项容器：承载竖向树形结构线（位于子项之下）与子项本身
    Item {
        id: contentWrap
        width: parent.width
        height: contentColumn.height
        visible: section.expanded

        // 树形结构线：竖向主干
        Rectangle {
            x: section.branchX
            y: 0
            width: 1
            height: section.branchEndY
            color: "#c9ced6"
            visible: section.hasContent
        }

        Column {
            id: contentColumn
            width: parent.width
        }
    }
}
