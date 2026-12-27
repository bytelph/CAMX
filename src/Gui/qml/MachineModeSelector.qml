import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 仿真视图模式选择：普通仿真 / 机床仿真 / 同框对比（左机床、右普通仿真）。
// 三种视图共享同一份仿真状态；切换只改变机床是否显示与视口布局，不重置仿真。
Item {
    id: root
    property var target: null       // CamxWindow（提供 viewMode / setSimulationViewMode）
    property int viewMode: 0

    width: col.implicitWidth
    height: col.implicitHeight

    onViewModeChanged: combo.currentIndex = root.viewMode
    Component.onCompleted: combo.currentIndex = root.viewMode

    Column {
        id: col
        spacing: 4

        Text {
            text: Lang.t("仿真模式")
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }

        ComboBox {
            id: combo
            width: 120
            height: 28
            font.pixelSize: 11
            font.family: Theme.fontFamily
            model: [Lang.t("普通仿真"), Lang.t("机床仿真"), Lang.t("同框对比")]
            onActivated: function(index) {
                if (root.target && root.target.setSimulationViewMode)
                    root.target.setSimulationViewMode(index)
                combo.currentIndex = root.target ? root.target.viewMode : 0
            }

            ToolTip.visible: hover.hovered
            ToolTip.text: Lang.t("普通仿真：仅毛坯与刀具；机床仿真：整机+切削；同框对比：左机床、右普通")
            ToolTip.delay: 400
            HoverHandler { id: hover }
        }
    }
}
