import QtQuick
import QtQuick.Controls

// ribbon 单个标签页内容：切换时新页从上方下滑入场（无淡入淡出）。
// 通过 groups 数组驱动，新增工具组只需在 tabs 数据里加一项。
// 工具组总宽超过窗口时横向滚动（滚轮 / 拖动 / 滚动条），否则与原来完全一致。
Item {
    id: page
    property bool current: false
    property var groups: []   // [{ name: string, actions: [string], widget?: string }]
    property var viewport: null   // 透传给工具组（如显示模式下拉框）
    property var host: null       // 所属 Ribbon（提供图标映射与动作分发）
    readonly property bool machineMode: (host && host.target) ? !!host.target.machineMode : false

    function groupVisible(g) {
        if (!g.showWhen || g.showWhen === "always") return true
        if (g.showWhen === "machine") return page.machineMode
        if (g.showWhen === "normal") return !page.machineMode
        return true
    }

    width: parent.width
    height: parent.height

    visible: current
    y: current ? 0 : -20
    z: current ? 1 : 0

    Behavior on y { NumberAnimation { duration: 320; easing.type: Easing.OutQuad } }

    Flickable {
        id: flick
        anchors.fill: parent
        anchors.leftMargin: 10
        anchors.rightMargin: 10
        contentWidth: contentRow.width
        contentHeight: height
        clip: true
        boundsBehavior: Flickable.StopAtBounds
        flickableDirection: Flickable.HorizontalFlick
        interactive: contentWidth > width

        Row {
            id: contentRow
            // 内容不足一屏时按一屏宽排布（保持原有居中/左对齐外观）；超出后可横向滚动。
            width: Math.max(flick.width, implicitWidth)
            // 出现横向滚动条时给底部留 10px，避免遮住工具组标题。
            height: flick.height - (flick.contentWidth > flick.width ? 10 : 0)
            spacing: 8

            Repeater {
                model: page.groups.filter(function(g) { return page.groupVisible(g) })
                RibbonGroup {
                    height: contentRow.height
                    title: modelData.name
                    actions: modelData.actions ? modelData.actions : []
                    rows: modelData.rows ? modelData.rows : 1
                    large: modelData.large ? modelData.large : false
                    columns: modelData.columns ? modelData.columns : 1
                    cornerOptions: modelData.cornerOptions ? modelData.cornerOptions : []
                    cornerSelected: modelData.cornerSelected !== undefined ? modelData.cornerSelected : 0
                    widget: modelData.widget ? modelData.widget : ""
                    viewport: page.viewport
                    host: page.host
                    showDivider: index > 0
                }
            }
        }

        ScrollBar.horizontal: ScrollBar {
            policy: ScrollBar.AsNeeded
        }

        // 鼠标滚轮横向滚动（仅在内容溢出时接管）
        WheelHandler {
            onWheel: (event) => {
                if (flick.contentWidth <= flick.width)
                    return
                var delta = event.angleDelta.y !== 0 ? event.angleDelta.y
                                                     : event.angleDelta.x
                flick.contentX = Math.max(0, Math.min(flick.contentWidth - flick.width,
                                                      flick.contentX - delta))
                event.accepted = true
            }
        }
    }
}
