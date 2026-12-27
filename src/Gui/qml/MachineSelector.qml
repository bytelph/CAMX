import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 机床选择（机床仿真模式工具栏）：列出 library/machine 下的 .qmch，
// 默认哈默五轴 Hermle42；选择后立即加载到机床仿真控制器。
Item {
    id: root
    property var target: null       // CamxWindow（提供 availableMachines / selectedMachinePath / selectMachine）
    property var machines: []
    property string selectedPath: ""

    function fileBasename(p) {
        if (!p) return ""
        var s = p.toString().replace(/\\/g, "/")
        var parts = s.split("/")
        return parts[parts.length - 1]
    }

    function rebuildModel() {
        listModel.clear()
        for (var i = 0; i < root.machines.length; ++i) {
            listModel.append({ name: root.fileBasename(root.machines[i]), path: root.machines[i] })
        }
        combo.currentIndex = root.indexOfSelected()
    }

    function indexOfSelected() {
        for (var i = 0; i < listModel.count; ++i) {
            if (listModel.get(i).path === root.selectedPath) return i
        }
        return listModel.count > 0 ? 0 : -1
    }

    onMachinesChanged: rebuildModel()
    onSelectedPathChanged: combo.currentIndex = indexOfSelected()
    Component.onCompleted: rebuildModel()

    width: col.implicitWidth
    height: col.implicitHeight

    ListModel { id: listModel }

    Column {
        id: col
        spacing: 4

        Text {
            text: Lang.t("机床")
            color: Theme.textMuted
            font.pixelSize: 10
            font.family: Theme.fontFamily
        }

        ComboBox {
            id: combo
            width: 230
            height: 28
            font.pixelSize: 11
            font.family: Theme.fontFamily
            enabled: listModel.count > 0
            model: listModel
            textRole: "name"
            displayText: currentIndex >= 0 && currentIndex < listModel.count
                         ? listModel.get(currentIndex).name
                         : Lang.t("未找到机床库")
            onActivated: function(index) {
                if (index >= 0 && index < listModel.count && root.target
                        && root.target.selectMachine)
                    root.target.selectMachine(listModel.get(index).path)
            }

            ToolTip.visible: hover.hovered
            ToolTip.text: Lang.t("切换机床仿真使用的机床（默认 Mill_5Axis_AC_Hermle42）")
            ToolTip.delay: 400
            HoverHandler { id: hover }
        }
    }
}
