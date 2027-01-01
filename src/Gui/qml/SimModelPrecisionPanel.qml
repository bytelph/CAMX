import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 三轴数据模型 + 仿真精度（Dexel 步长）上下两行组合控件。
Item {
    id: root

    property var target: null
    property int modelKind: 0       // 0 = 2.5D Z-MAP，1 = Tri-Dexel
    property real resolution: 1.0
    property bool running: false

    readonly property real tolerance: target ? target.ncCutTolerance : 0

    Dialog {
        id: settings
        parent: Overlay.overlay
        anchors.centerIn: parent
        title: "Tri-Dexel 仿真精度"
        modal: true
        standardButtons: Dialog.Ok | Dialog.Cancel
        onOpened: {
            autoMode.checked = root.tolerance > 0
            valueInput.text = String(root.tolerance || 0.05)
            manual.currentIndex = root.precisionIndex(root.resolution)
        }
        onAccepted: {
            root.target.ncCutTolerance = autoMode.checked ? Number(valueInput.text) : 0
            root.target.setSimulationResolution(root.presets[manual.currentIndex])
        }
        Binding {
            target: settings.standardButton(Dialog.Ok)
            property: "enabled"
            value: !autoMode.checked || valueInput.acceptableInput
            when: settings.visible
        }
        contentItem: Column {
            spacing: 10
            CheckBox {
                id: autoMode
                text: "三轴 NC 文件按切削公差自动计算步长"
            }
            Row {
                spacing: 8
                enabled: autoMode.checked
                Label { text: "目标公差 (mm)"; anchors.verticalCenter: parent.verticalCenter }
                TextField {
                    id: valueInput
                    width: 110
                    validator: DoubleValidator {
                        bottom: 0.000001
                        top: 1
                        decimals: 6
                        locale: "C"
                        notation: DoubleValidator.StandardNotation
                    }
                }
            }
            Row {
                spacing: 5
                enabled: autoMode.checked
                Repeater {
                    model: [0.1, 0.05, 0.025, 0.01]
                    Button {
                        required property real modelData
                        width: 71
                        text: String(modelData)
                        onClicked: valueInput.text = text
                    }
                }
            }
            Label { text: "手动步长（演示与机床仿真始终使用）" }
            ComboBox {
                id: manual
                model: root.presets.map(function(v) { return v.toFixed(1) + " mm" })
            }
            Label {
                width: 310
                wrapMode: Text.Wrap
                text: "下次运行生效。载入毛坯与 NC 后显示实际网格间距和单区间网格内存估算（预算 2048 MiB）。目标公差未经实测验证。"
            }
        }
    }

    readonly property var presets: [0.1, 0.2, 0.5, 1.0, 2.0]

    function precisionIndex(v) {
        for (var i = 0; i < presets.length; ++i)
            if (Math.abs(presets[i] - v) < 1e-6) return i
        return 3
    }

    onModelKindChanged: modelCombo.currentIndex = root.modelKind === 1 ? 1 : 0
    onResolutionChanged: precisionCombo.currentIndex = root.precisionIndex(root.resolution)
    Component.onCompleted: {
        modelCombo.currentIndex = root.modelKind === 1 ? 1 : 0
        precisionCombo.currentIndex = root.precisionIndex(root.resolution)
    }

    width: col.implicitWidth
    height: col.implicitHeight

    Column {
        id: col
        spacing: 3

        Row {
            spacing: 6
            height: 24

            Text {
                text: Lang.t("模型")
                width: 28
                anchors.verticalCenter: parent.verticalCenter
                color: Theme.textMuted
                font.pixelSize: 10
                font.family: Theme.fontFamily
            }

            ComboBox {
                id: modelCombo
                width: 130
                height: 24
                font.pixelSize: 11
                font.family: Theme.fontFamily
                model: ["2.5D Z-MAP", "Tri-Dexel"]
                onActivated: function(index) {
                    if (root.target && root.target.setSimulationThreeAxisModel)
                        root.target.setSimulationThreeAxisModel(index)
                }
                ToolTip.visible: hoverModel.hovered
                ToolTip.text: Lang.t("Z-MAP：三轴高度场，速度快；Tri-Dexel：三向 Dexel，与多轴一致")
                ToolTip.delay: 400
                HoverHandler { id: hoverModel }
            }
        }

        Row {
            spacing: 6
            height: 24

            Text {
                text: Lang.t("精度")
                width: 28
                anchors.verticalCenter: parent.verticalCenter
                color: Theme.textMuted
                font.pixelSize: 10
                font.family: Theme.fontFamily
            }

            Button {
                visible: root.modelKind === 1
                width: 130
                height: 24
                font.pixelSize: 11
                text: root.tolerance > 0 ? "NC 公差 " + root.tolerance + " mm" :
                                          "步长 " + root.resolution + " mm"
                onClicked: settings.open()
            }
            ComboBox {
                id: precisionCombo
                visible: root.modelKind !== 1
                width: 130
                height: 24
                font.pixelSize: 11
                font.family: Theme.fontFamily
                model: root.presets.map(function(v) { return v.toFixed(1) + " mm" })
                onActivated: function(index) {
                    if (root.target && root.target.setSimulationResolution)
                        root.target.setSimulationResolution(root.presets[index])
                }
                ToolTip.visible: hoverPrecision.hovered
                ToolTip.text: Lang.t("Dexel 步长：0.1 / 0.2 mm 精度高但非常慢") +
                              (root.running ? Lang.t("（下次运行生效）") : "")
                ToolTip.delay: 400
                HoverHandler { id: hoverPrecision }
            }
        }
    }
}
