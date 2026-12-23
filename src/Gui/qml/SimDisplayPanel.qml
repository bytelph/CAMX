import QtQuick
import CAMX.Theme 1.0

// 结果 / 毛坯 / 扫掠体 / 刀具显示开关，2 列两行排布。
Item {
    id: root
    property var target: null

    width: grid.width
    height: grid.height

    Grid {
        id: grid
        columns: 2
        columnSpacing: 10
        rowSpacing: 2

        // 第一行：结果、毛坯
        ResultModeToggle {
            target: root.target
            finalOnly: root.target ? root.target.simulationFinalOnly : false
            running: root.target ? root.target.simulationRunning : false
        }
        SmoothShadingToggle {
            target: root.target
            smooth: root.target ? root.target.simulationSmoothShading : false
        }

        // 第二行：扫掠体、刀具
        SweptVolumeToggle {
            target: root.target
            showSwept: root.target ? root.target.simulationSweptVolume : false
            running: root.target ? root.target.simulationRunning : false
        }
        ToolVisibilityToggle {
            target: root.target
            toolVisible: root.target ? root.target.simulationToolVisible : true
        }
    }
}
