import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 仿真精度选择：Dexel 网格步长（mm）下拉框。
// 值越小精度越高、CPU 采样与 Chunk 重建越慢；变更在下次运行仿真时生效。
Item {
    id: root

    property var target: null       // CamxWindow（提供 setSimulationResolution / simulationResolution）
    property real resolution: 1.0   // 当前步长
    property bool running: false    // 运行中只提示“下次生效”
    readonly property var presets: [0.1, 0.2, 0.5, 1.0, 2.0]

    width: col.implicitWidth
    height: col.implicitHeight

    function indexFor(v) {
        for (var i = 0; i < presets.length; ++i)
            if (Math.abs(presets[i] - v) < 1e-6) return i
        return 3 // 默认 1.0 mm
    }

    Component.onCompleted: combo.currentIndex = indexFor(root.resolution)
    onResolutionChanged: combo.currentIndex = indexFor(root.resolution)

    Column {
        id: col
        spacing: 4

        Text {
            text: Lang.t("Dexel 步长")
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
            model: root.presets.map(function(v) { return v.toFixed(1) + " mm" })
            onActivated: function(index) {
                if (root.target && root.target.setSimulationResolution)
                    root.target.setSimulationResolution(root.presets[index])
            }

            ToolTip.visible: hover.hovered
            ToolTip.text: Lang.t("0.1 / 0.2 mm 精度高但非常慢")
            ToolTip.delay: 400

            HoverHandler { id: hover }
        }

        Text {
            visible: root.running
            text: Lang.t("下次运行生效")
            color: "#b45309"
            font.pixelSize: 9
            font.family: Theme.fontFamily
        }
    }
}
