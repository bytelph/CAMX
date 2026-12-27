import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 三轴仿真数据模型选择：2.5D Z-MAP 高度场 / Tri-Dexel 三向 Dexel。
// 仅影响三轴场景；五轴 S 件固定使用 Tri-Dexel。变更在下次运行仿真时生效。
Item {
    id: root

    property var target: null       // CamxWindow（提供 setSimulationThreeAxisModel）
    property int modelKind: 0       // 0 = 2.5D Z-MAP，1 = Tri-Dexel
    property bool running: false

    width: col.implicitWidth
    height: col.implicitHeight

    Component.onCompleted: combo.currentIndex = root.modelKind === 1 ? 1 : 0
    onModelKindChanged: combo.currentIndex = root.modelKind === 1 ? 1 : 0

    Column {
        id: col
        spacing: 4

        Text {
            text: Lang.t("三轴数据模型")
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }

        ComboBox {
            id: combo
            width: 140
            height: 28
            font.pixelSize: 11
            font.family: Theme.fontFamily
            model: ["2.5D Z-MAP", "Tri-Dexel"]
            onActivated: function(index) {
                if (root.target && root.target.setSimulationThreeAxisModel)
                    root.target.setSimulationThreeAxisModel(index)
            }

            ToolTip.visible: hover.hovered
            ToolTip.text: Lang.t("Z-MAP：三轴高度场，速度快；Tri-Dexel：三向 Dexel，与多轴一致")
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
