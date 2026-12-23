import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0

// ribbon 工具组：按钮在上、分类标题在下（标题紧贴组的下边框），左侧可选分割线。
// rows = 1 时按钮排成一行；rows = 2 时按两行排布（缩短超长工具组的横向占用）。
// 图标映射与动作分发已上移到 Ribbon（host.iconForAction / host.triggerAction），
// 使展开态按钮与收起态下拉菜单共用同一套命令逻辑。
//
// widget 取值：
//   ""        = 常规按钮组（buttonsGrid）
//   "displayMode" = 显示模式图标按钮组（形状 + 网格，选项来自 host.shapeModes/host.meshModes）
//   "pickMode"  = 拾取模式图标按钮组（PickModeSelector）
//   "display"   = 显示开关组（网格 / 坐标系，DisplayToggles）
Item {
    id: group
    property string title: ""
    property var actions: []
    property int rows: 1           // 常规按钮组的行数（1 或 2）
    // 组右下角的分类切换（如 AICAM 工序分类列表）：cornerOptions 为候选名称，
    // cornerSelected 为当前序号；点击后调用 host.selectStrategyCategory(index)。
    property var cornerOptions: []
    property int cornerSelected: 0
    property bool showDivider: false
    property string widget: ""      // 见上方注释
    property var viewport: null     // 显示模式/拾取控件的目标视口（Viewport）
    property var host: null         // 所属 Ribbon（提供图标映射与动作分发）

    readonly property int buttonColumns: group.rows > 1
                                         ? Math.ceil(group.actions.length / group.rows)
                                         : Math.max(1, group.actions.length)

    implicitWidth: contentArea.width + (group.showDivider ? 13 : 0)

    // 组间分割线
    Rectangle {
        id: divider
        width: group.showDivider ? 1 : 0
        color: Theme.borderLight
        anchors.left: parent.left
        anchors.top: parent.top
        anchors.bottom: parent.bottom
        anchors.topMargin: 8
        anchors.bottomMargin: 8
    }

    // 内容区：位于分割线右侧，撑满组的高度；按钮靠上、分类标题靠下边框
    Item {
        id: contentArea
        width: group.widget === "displayMode" ? displayModeSelector.width
             : (group.widget === "pickMode" ? pickModeSelector.width
             : (group.widget === "display" ? displayToggles.width : buttonsGrid.width))
        anchors.left: divider.right
        anchors.leftMargin: group.showDivider ? 12 : 0
        anchors.top: parent.top
        anchors.bottom: parent.bottom

        // 显示模式图标按钮组（形状 + 网格）
        DisplayModeSelector {
            id: displayModeSelector
            anchors.top: parent.top
            anchors.topMargin: 16
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "displayMode"
            viewport: group.viewport
            displayMode: group.viewport ? group.viewport.displayMode : 0
            shapeModes: group.host ? group.host.shapeModes : []
            meshModes: group.host ? group.host.meshModes : []
        }

        // 拾取模式图标按钮组（无/体/面/边/点）
        PickModeSelector {
            id: pickModeSelector
            anchors.top: parent.top
            anchors.topMargin: 16
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "pickMode"
            viewport: group.viewport
            pickMode: group.viewport ? group.viewport.pickMode : 2
        }

        // 显示开关组（网格 / 坐标系）
        DisplayToggles {
            id: displayToggles
            anchors.top: parent.top
            anchors.topMargin: 16
            anchors.horizontalCenter: parent.horizontalCenter
            visible: group.widget === "display"
            viewport: group.viewport
            gridVisible: group.viewport ? group.viewport.gridVisible : false
            originVisible: group.viewport ? group.viewport.originVisible : true
        }

        // 按钮组（上）—— 常规工具组；rows = 2 时按两行排布
        Grid {
            id: buttonsGrid
            anchors.top: parent.top
            anchors.topMargin: group.rows > 1 ? 6 : 16
            anchors.horizontalCenter: parent.horizontalCenter
            columns: group.buttonColumns
            spacing: 2
            visible: group.widget === ""
            Repeater {
                model: group.actions
                RibbonButton {
                    text: modelData
                    icon: group.host ? group.host.iconForAction(modelData) : ""
                    onClicked: if (group.host) group.host.triggerAction(modelData)
                }
            }
        }

        // 分类标题（下，紧贴组的下边框）
        Text {
            text: group.title
            anchors.bottom: parent.bottom
            anchors.bottomMargin: 6
            anchors.horizontalCenter: parent.horizontalCenter
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }

        // 右下角分类切换标签（仅 cornerOptions 非空时显示）：只有一个 ▾，
        // 无边框/底色/悬停块，看起来就是标题右侧的小箭头；点击后菜单对齐该标签下方弹出。
        Item {
            id: cornerButton
            visible: group.cornerOptions.length > 0
            anchors.right: parent.right
            anchors.bottom: parent.bottom
            anchors.rightMargin: 2
            anchors.bottomMargin: 5
            width: 14
            height: 14
            z: 2

            Text {
                anchors.centerIn: parent
                text: "▾"
                color: (cornerMouse.containsMouse || cornerPopup.visible) ? Theme.textBright
                                                                         : Theme.textMuted
                font.pixelSize: 10
                font.family: Theme.fontFamily
            }

            MouseArea {
                id: cornerMouse
                anchors.fill: parent
                hoverEnabled: true
                cursorShape: Qt.PointingHandCursor
                onClicked: {
                    // Popup 的 x/y 相对其父项（即本 RibbonGroup 根 Item），
                    // 所以映射到 group 而不是场景坐标，否则会偏出组的横向位置。
                    var p = cornerButton.mapToItem(group, cornerButton.width,
                                                   cornerButton.height + 2)
                    var w = cornerPopup.width > 0 ? cornerPopup.width : 136
                    cornerPopup.x = Math.max(4, p.x - w)   // 菜单右缘对齐标签右缘
                    cornerPopup.y = p.y
                    cornerPopup.open()
                }
            }

            ToolTip.visible: cornerMouse.containsMouse
            ToolTip.text: "切换工序分类"
            ToolTip.delay: 400
        }
    }

    // 分类切换菜单（白色弹出菜单，勾选当前分类）
    Popup {
        id: cornerPopup
        padding: 2
        closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutside

        background: Rectangle {
            radius: 6
            color: "#ffffff"
            border.color: "#d0d0d0"
            border.width: 1
        }

        contentItem: Column {
            width: 132
            spacing: 1
            Repeater {
                model: group.cornerOptions
                Item {
                    id: cornerOptionRow
                    width: 132
                    height: 22
                    readonly property bool current: index === group.cornerSelected

                    Rectangle {
                        anchors.fill: parent
                        radius: 3
                        color: cornerOptionMouse.containsMouse ? "#fdf3e3" : "transparent"
                    }

                    Row {
                        anchors.left: parent.left
                        anchors.leftMargin: 4
                        anchors.verticalCenter: parent.verticalCenter
                        spacing: 4
                        Text {
                            width: 14
                            text: cornerOptionRow.current ? "✓" : ""
                            color: "#d97706"
                            font.pixelSize: 11
                            font.family: Theme.fontFamily
                            verticalAlignment: Text.AlignVCenter
                        }
                        Text {
                            text: modelData
                            color: (cornerOptionRow.current
                                    || cornerOptionMouse.containsMouse) ? "#d97706" : "#2a2a2a"
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                            verticalAlignment: Text.AlignVCenter
                        }
                    }

                    MouseArea {
                        id: cornerOptionMouse
                        anchors.fill: parent
                        hoverEnabled: true
                        cursorShape: Qt.PointingHandCursor
                        onClicked: {
                            cornerPopup.close()
                            if (group.host && group.host.selectStrategyCategory)
                                group.host.selectStrategyCategory(index)
                        }
                    }
                }
            }
        }
    }
}
