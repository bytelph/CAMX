import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 探针参数面板：点击装备树中「探针」子节点时显示在中间窗口。
// 布局（对齐参考设计）：左「探针示意图」，右「型号 / 刃部参数 / 非刃部参数 / 测量速度」。
//
// 探针与铣刀共用 ToolParams（D / LT / DB / D1 / L1 / D2 / L2 / mode），另加
// probeFeed/probeFeed2 两个测量速度字段，以及 probeHead（探头座）/probeHolder（接口刀柄）
// 两个 STEP 模型名。几何语义（自测球最低点向上量）：
//   D  = 测球直径（底部红色球）
//   D1 = 细杆直径，L1 = 台阶（锥面）下端高度
//   D2 = 粗杆直径，L2 = 台阶（锥面）上端高度（粗杆底面）
//   LT = 总长；DB = 笔直模式杆径
Item {
    id: root
    property var params: null
    // 非刃部类型（0=笔直 1=台阶 2=坐标化）的本地可观察镜像：
    // 直接改 params.mode（JS 对象属性）QML 引擎不会通知绑定重算，单选高亮/字段显隐不刷新。
    property int modeIndex: 1
    // 型号下拉的模型重建计数器：params 是 JS 对象，改 params.spec 不会通知 QML 绑定，
    // 需一个真实 QML 属性作为依赖，型号列表才会按新的当前型号重建（见 model 绑定）。
    property int modelRev: 0
    readonly property var p: root.params ? root.params : ({})
    readonly property color lineColor: "#d3d7dc"

    // 探头座可选模型（library/probe_head_lib/probe_head/*.stp 的文件名，由 C++ 桥扫描目录给出）。
    property var probeHeadNames: []
    // 探头接口刀柄可选模型（library/probe_head_lib/holder_interface/*.stp 的文件名）。
    property var probeHolderNames: []

    // 任意尺寸/模式提交后发出，通知刀具库按新参数重建 3D 模型并落盘。
    signal committed()

    // 型号下拉：内置标准探针型号（命名规则 D{测球}_L{总长}_S{杆径}_EWL{有效工作长}）。
    // 选择后按型号回填尺寸；“当前型号不在预设内”时也会作为首项显示。
    property var modelPresets: [
        { name: "D3_L41.5_S2_EWL33.7", D: 3.0, LT: 41.5, D1: 2.0, L1: 33.5, D2: 4.0, L2: 38.0 },
        { name: "D2_L20_S1_EWL14",     D: 2.0, LT: 20.0, D1: 1.0, L1: 14.0, D2: 2.0, L2: 17.0 },
        { name: "D4_L50_S3_EWL38",     D: 4.0, LT: 50.0, D1: 3.0, L1: 38.0, D2: 6.0, L2: 45.0 },
        { name: "D5_L60_S3_EWL45",     D: 5.0, LT: 60.0, D1: 3.0, L1: 45.0, D2: 6.0, L2: 53.0 },
        { name: "D5_L60_S4_EWL45",     D: 5.0, LT: 60.0, D1: 4.0, L1: 45.0, D2: 8.0, L2: 53.0 }
    ]

    // params 被整体替换（切换到另一个探针节点）时，把可编辑字段刷新为新值。
    // 与 ToolParamsPanel 相同：直接读 root.params，避免派生属性 p 在通知处理期间
    // 可能仍是旧值（QML 不保证依赖绑定的重算顺序）。
    onParamsChanged: {
        refreshEditable()
        modeIndex = (root.params && root.params.mode !== undefined) ? root.params.mode : 0
        modelRev++
        schematic.requestPaint()
    }

    function fmt(key) {
        var v = root.params ? root.params[key] : undefined
        return String(v === undefined ? "" : v)
    }

    function refreshEditable() {
        dField.text = fmt("D")
        ltField.text = fmt("LT")
        ltStepField.text = fmt("LT")
        dbField.text = fmt("DB")
        d1Field.text = fmt("D1")
        l1Field.text = fmt("L1")
        d2Field.text = fmt("D2")
        l2Field.text = fmt("L2")
        feedField.text = fmt("probeFeed")
        feed2Field.text = fmt("probeFeed2")
        // 型号下拉：model 总是把「当前型号」放在首位（见下方 model 绑定），故回显第 0 项。
        modelBox.currentIndex = 0
        // 探头座下拉：回显当前模型名（不在列表时落到第一项）。
        var head = root.params ? (root.params.probeHead || "") : ""
        var hi = probeHeadNames.indexOf(head)
        probeHeadBox.currentIndex = hi >= 0 ? hi : 0
        // 接口刀柄下拉：回显当前模型名。
        var holder = root.params ? (root.params.probeHolder || "") : ""
        var hli = probeHolderNames.indexOf(holder)
        probeHolderBox.currentIndex = hli >= 0 ? hli : 0
    }

    // 尺寸提交：allowZero=true 允许 0（如长度可暂缺省），否则要求正值。
    function commitNumber(key, rawText, allowZero) {
        if (!root.params)
            return
        var v = parseFloat(rawText)
        if (isNaN(v) || (allowZero ? v < 0 : v <= 0)) {
            refreshEditable()
            return
        }
        root.params[key] = v
        root.committed()
        schematic.requestPaint()
    }

    // 非刃部类型切换：0=笔直 1=台阶 2=坐标化
    function commitMode(index) {
        modeIndex = index
        if (!root.params)
            return
        root.params.mode = index
        root.committed()
        schematic.requestPaint()
    }

    // 选择型号：按预设回填尺寸，并把型号名写回 spec。
    function applyModel(name) {
        if (!root.params)
            return
        root.params.spec = name
        for (var i = 0; i < modelPresets.length; ++i) {
            if (modelPresets[i].name === name) {
                var m = modelPresets[i]
                root.params.D = m.D
                root.params.LT = m.LT
                root.params.D1 = m.D1
                root.params.L1 = m.L1
                root.params.D2 = m.D2
                root.params.L2 = m.L2
                break
            }
        }
        refreshEditable()
        modelRev++
        root.committed()
        schematic.requestPaint()
    }

    // 选择探头座：把模型名写回 probeHead（3D 预览据此加载 STEP 并接到测杆顶部）。
    function commitProbeHead(name) {
        if (!root.params)
            return
        root.params.probeHead = name
        root.committed()
    }

    // 选择探头接口刀柄：把模型名写回 probeHolder（3D 预览据此加载 STEP 并接到探头座顶部）。
    function commitProbeHolder(name) {
        if (!root.params)
            return
        root.params.probeHolder = name
        root.committed()
    }

    Component.onCompleted: {
        var list = ToolLib.listProbeHeads()
        var names = []
        for (var i = 0; i < list.length; ++i)
            names.push(list[i].name)
        probeHeadNames = names

        var holders = ToolLib.listProbeHolders()
        var hnames = []
        for (var j = 0; j < holders.length; ++j)
            hnames.push(holders[j].name)
        probeHolderNames = hnames
    }

    // 内容层：不再用 Flickable 滚轮滑页（体验差），改为紧凑布局直接填满中间区域，
    // 高度不足时由中间容器的 clip 裁切，而不是滚轮滚动。
    Item {
        anchors.fill: parent

        Column {
            id: contentColumn
            width: parent.width
            spacing: 8

            // ================= 参数（基本信息） =================
            Rectangle {
                width: contentColumn.width
                height: 92
                color: "#ffffff"
                border.color: root.lineColor
                border.width: 1
                radius: 3

                Text {
                    anchors.left: parent.left
                    anchors.leftMargin: 10
                    anchors.top: parent.top
                    anchors.topMargin: 7
                    text: Lang.t("参数")
                    color: "#2b3038"
                    font.pixelSize: 12
                    font.bold: true
                    font.family: Theme.fontFamily
                }

                Row {
                    anchors.left: parent.left
                    anchors.leftMargin: 10
                    anchors.right: parent.right
                    anchors.rightMargin: 10
                    anchors.top: parent.top
                    anchors.topMargin: 26
                    spacing: 14

                    Column {
                        width: (parent.width - 14) / 2
                        spacing: 6

                        FormRow { label: "ID:";   labelWidth: 46; text: root.p.id || "" }
                        FormRow { label: Lang.t("名称:"); labelWidth: 46; text: root.p.name || "" }
                    }

                    Column {
                        width: (parent.width - 14) / 2
                        spacing: 6

                        FormRow { label: Lang.t("规格:"); labelWidth: 46; text: root.p.spec || "" }
                        FormRow { label: Lang.t("描述:"); labelWidth: 46; text: root.p.desc || "" }
                    }
                }
            }

            Row {
                width: contentColumn.width
                spacing: 8
                height: root.height - 100   // 填满剩余高度（参数块 92 + 间距 8）

                // —— 左：探针示意图（红测球 + 银测杆，尺寸标注 D / D1 / D2 / LT / L1 / L2）——
                Rectangle {
                    width: (parent.width - 8) * 0.42
                    height: parent.height
                    color: "#ffffff"
                    border.color: root.lineColor
                    border.width: 1
                    radius: 3

                    Canvas {
                        id: schematic
                        anchors.fill: parent
                        anchors.margins: 10

                        // 水平尺寸线：edgeY 为被测棱边，y 为尺寸线位置，标签居中线上方。
                        function hDim(ctx, x0, x1, edgeY, y, label) {
                            ctx.strokeStyle = "#8a8f96"
                            ctx.setLineDash([3, 3])
                            ctx.beginPath()
                            ctx.moveTo(x0, edgeY); ctx.lineTo(x0, y)
                            ctx.moveTo(x1, edgeY); ctx.lineTo(x1, y)
                            ctx.moveTo(x0, y); ctx.lineTo(x1, y)
                            ctx.stroke()
                            ctx.setLineDash([])
                            ctx.fillStyle = "#4b5563"
                            ctx.textAlign = "center"
                            ctx.textBaseline = "bottom"
                            ctx.fillText(label, (x0 + x1) / 2, y - 3)
                        }

                        // 竖直尺寸线：edgeX 为被测棱边，x 为尺寸线位置，标签居中右侧。
                        function vDim(ctx, y0, y1, edgeX, x, label) {
                            ctx.strokeStyle = "#8a8f96"
                            ctx.setLineDash([3, 3])
                            ctx.beginPath()
                            ctx.moveTo(edgeX, y0); ctx.lineTo(x, y0)
                            ctx.moveTo(edgeX, y1); ctx.lineTo(x, y1)
                            ctx.moveTo(x, y0); ctx.lineTo(x, y1)
                            ctx.stroke()
                            ctx.setLineDash([])
                            ctx.fillStyle = "#4b5563"
                            ctx.textAlign = "center"
                            ctx.textBaseline = "middle"
                            ctx.fillText(label, x, (y0 + y1) / 2)
                        }

                        // 示意比例（参考设计图，非严格按数值缩放）：粗杆 48%、锥面 14%、
                        // 细杆剩余、测球约 9%。数值以尺寸标签为准。
                        onPaint: {
                            var ctx = getContext("2d")
                            ctx.clearRect(0, 0, width, height)

                            var cx = width * 0.42
                            var topY = 50
                            var botY = height - 70
                            var total = botY - topY

                            var ballD  = Math.max(12, Math.min(26, total * 0.09))
                            var bodyW  = Math.max(14, ballD * 1.15)          // 粗杆宽（D2）
                            var stemW  = Math.max(5, ballD * 0.32)           // 细杆宽（D1）
                            var taperH = Math.max(12, total * 0.14)
                            var bodyH  = total * 0.48
                            var stemH  = total - ballD - taperH - bodyH

                            var ballCY  = botY - ballD / 2
                            var stemBot = botY - ballD                       // 测球顶部
                            var stemTop = stemBot - stemH                    // 锥面下端（台阶下端）
                            var bodyBot = stemTop - taperH                   // 锥面上端（粗杆底面）
                            var bodyTop = topY

                            ctx.lineWidth = 1
                            ctx.font = "11px 'Microsoft YaHei'"

                            // 测杆（银色）
                            ctx.fillStyle = "#e6e8eb"
                            ctx.strokeStyle = "#8b929a"
                            ctx.beginPath()
                            if (root.modeIndex === 1) {
                                // 台阶：粗杆 + 锥面 + 细杆（单条轮廓）
                                ctx.moveTo(cx - bodyW / 2, bodyTop)
                                ctx.lineTo(cx + bodyW / 2, bodyTop)
                                ctx.lineTo(cx + bodyW / 2, bodyBot)
                                ctx.lineTo(cx + stemW / 2, stemTop)
                                ctx.lineTo(cx + stemW / 2, stemBot)
                                ctx.lineTo(cx - stemW / 2, stemBot)
                                ctx.lineTo(cx - stemW / 2, stemTop)
                                ctx.lineTo(cx - bodyW / 2, bodyBot)
                                ctx.closePath()
                            } else {
                                // 笔直 / 坐标化：单径测杆（示意宽取细杆）
                                ctx.rect(cx - stemW / 2, bodyTop, stemW, stemBot - bodyTop)
                            }
                            ctx.fill()
                            ctx.stroke()

                            // 测球（红色）
                            ctx.fillStyle = "#c62828"
                            ctx.strokeStyle = "#8e1c1c"
                            ctx.beginPath()
                            ctx.arc(cx, ballCY, ballD / 2, 0, Math.PI * 2)
                            ctx.fill()
                            ctx.stroke()

                            // —— 尺寸标注 ——
                            // D2：粗杆顶部水平尺寸
                            if (root.modeIndex === 1)
                                hDim(ctx, cx - bodyW / 2, cx + bodyW / 2, bodyTop, bodyTop - 12, "D2")
                            // D：测球下方水平尺寸
                            hDim(ctx, cx - ballD / 2, cx + ballD / 2, botY, botY + 14, "D")
                            // D1：细杆左侧引出标注（参考图中位于杆侧）
                            if (root.modeIndex === 1) {
                                var d1y = stemTop + (stemBot - stemTop) * 0.4
                                ctx.strokeStyle = "#8a8f96"
                                ctx.setLineDash([3, 3])
                                ctx.beginPath()
                                ctx.moveTo(cx - stemW / 2, d1y)
                                ctx.lineTo(cx - bodyW / 2 - 20, d1y)
                                ctx.stroke()
                                ctx.setLineDash([])
                                ctx.fillStyle = "#4b5563"
                                ctx.textAlign = "right"
                                ctx.textBaseline = "middle"
                                ctx.fillText("D1", cx - bodyW / 2 - 24, d1y)
                            }

                            // 右侧竖直尺寸：L1（底面→台阶下端）、L2（底面→台阶上端）、LT（全高）
                            var baseX = cx + bodyW / 2
                            if (root.modeIndex === 1) {
                                vDim(ctx, stemTop, botY, baseX, baseX + 20, "L1")
                                vDim(ctx, bodyBot, botY, baseX, baseX + 48, "L2")
                            }
                            vDim(ctx, topY, botY, baseX, baseX + 76, "LT")
                        }
                    }
                }

                // —— 右：型号 / 刃部参数 / 非刃部参数 / 测量速度 ——
                Column {
                    width: parent.width - (parent.width - 8) * 0.42 - 8
                    spacing: 8

                    // 型号
                    Rectangle {
                        width: parent.width
                        height: 60
                        color: "#ffffff"
                        border.color: root.lineColor
                        border.width: 1
                        radius: 3

                        Text {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 7
                            text: Lang.t("型号")
                            color: "#2b3038"
                            font.pixelSize: 12
                            font.bold: true
                            font.family: Theme.fontFamily
                        }

                        Row {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.right: parent.right
                            anchors.rightMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 26
                            spacing: 8

                            Text {
                                width: 44
                                height: 28
                                text: Lang.t("型号：")
                                color: "#4b5563"
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                                horizontalAlignment: Text.AlignRight
                                verticalAlignment: Text.AlignVCenter
                            }

                            ComboBox {
                                id: modelBox
                                width: parent.width - 52
                                height: 28
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                                // 当前型号在首位，其余预设去重追加。
                                model: {
                                    root.modelRev   // 依赖计数器，params.spec 变化后强制重建
                                    var list = []
                                    var cur = root.p.spec || ""
                                    if (cur !== "")
                                        list.push(cur)
                                    for (var i = 0; i < root.modelPresets.length; ++i) {
                                        var n = root.modelPresets[i].name
                                        if (list.indexOf(n) < 0)
                                            list.push(n)
                                    }
                                    return list
                                }
                                onActivated: function(index) { root.applyModel(modelBox.model[index]) }
                            }
                        }
                    }

                    // 刃部参数
                    Rectangle {
                        width: parent.width
                        height: 60
                        color: "#ffffff"
                        border.color: root.lineColor
                        border.width: 1
                        radius: 3

                        Text {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 7
                            text: Lang.t("刃部参数")
                            color: "#2b3038"
                            font.pixelSize: 12
                            font.bold: true
                            font.family: Theme.fontFamily
                        }

                        Column {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.right: parent.right
                            anchors.rightMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 26
                            spacing: 5

                            FormRow {
                                id: dField
                                label: Lang.t("直径(D):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("D", dField.text, false)
                            }
                        }
                    }

                    // 非刃部参数（笔直 / 台阶 / 坐标化）
                    Rectangle {
                        width: parent.width
                        height: root.modeIndex === 1 ? 228 : (root.modeIndex === 2 ? 130 : 124)
                        color: "#ffffff"
                        border.color: root.lineColor
                        border.width: 1
                        radius: 3

                        Text {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 7
                            text: Lang.t("非刃部参数")
                            color: "#2b3038"
                            font.pixelSize: 12
                            font.bold: true
                            font.family: Theme.fontFamily
                        }

                        Row {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 26
                            spacing: 12

                            Repeater {
                                model: [Lang.t("笔直"), Lang.t("台阶"), Lang.t("坐标化")]

                                Item {
                                    id: radioItem
                                    width: radioRow.width
                                    height: 24

                                    Row {
                                        id: radioRow
                                        anchors.verticalCenter: parent.verticalCenter
                                        spacing: 4

                                        Rectangle {
                                            width: 13
                                            height: 13
                                            radius: 6.5
                                            color: "transparent"
                                            border.color: index === root.modeIndex ? "#2f6fd0" : "#9aa0a8"
                                            border.width: 1

                                            Rectangle {
                                                anchors.centerIn: parent
                                                width: 7
                                                height: 7
                                                radius: 3.5
                                                color: "#2f6fd0"
                                                visible: index === root.modeIndex
                                            }
                                        }
                                        Text {
                                            text: modelData
                                            color: "#2b3038"
                                            font.pixelSize: 12
                                            font.family: Theme.fontFamily
                                        }
                                    }

                                    MouseArea {
                                        anchors.fill: parent
                                        cursorShape: Qt.PointingHandCursor
                                        onClicked: root.commitMode(index)
                                    }
                                }
                            }
                        }

                        // 笔直：总长 + 杆径
                        Column {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.right: parent.right
                            anchors.rightMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 54
                            spacing: 5
                            visible: root.modeIndex === 0

                            FormRow {
                                id: ltField
                                label: Lang.t("刀具总长(LT):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("LT", ltField.text, false)
                            }
                            FormRow {
                                id: dbField
                                label: Lang.t("杆径(DB):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("DB", dbField.text, false)
                            }
                        }

                        // 台阶：总长 + 直径1 + 长度1 + 直径2 + 长度2
                        Column {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.right: parent.right
                            anchors.rightMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 54
                            spacing: 5
                            visible: root.modeIndex === 1

                            FormRow {
                                id: ltStepField
                                label: Lang.t("刀具总长(LT):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("LT", ltStepField.text, false)
                            }
                            FormRow {
                                id: d1Field
                                label: Lang.t("直径1(D1):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("D1", d1Field.text, false)
                            }
                            FormRow {
                                id: l1Field
                                label: Lang.t("长度1(L1):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("L1", l1Field.text, false)
                            }
                            FormRow {
                                id: d2Field
                                label: Lang.t("直径2(D2):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("D2", d2Field.text, false)
                            }
                            FormRow {
                                id: l2Field
                                label: Lang.t("长度2(L2):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("L2", l2Field.text, false)
                            }
                        }

                        // 坐标化：占位框（暂不开发）
                        Rectangle {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.right: parent.right
                            anchors.rightMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 54
                            height: 72
                            visible: root.modeIndex === 2
                            color: "#fafbfc"
                            border.color: "#c8ccd2"
                            border.width: 1
                            radius: 3

                            Text {
                                anchors.centerIn: parent
                                text: Lang.t("坐标化（暂未开发）")
                                color: "#9aa0a8"
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                            }
                        }
                    }

                    // 探头座（探头 + 接口刀柄，均接在测杆顶部）
                    Rectangle {
                        width: parent.width
                        height: 88
                        color: "#ffffff"
                        border.color: root.lineColor
                        border.width: 1
                        radius: 3

                        Text {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 7
                            text: Lang.t("探头座")
                            color: "#2b3038"
                            font.pixelSize: 12
                            font.bold: true
                            font.family: Theme.fontFamily
                        }

                        Column {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.right: parent.right
                            anchors.rightMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 26
                            spacing: 6

                            Row {
                                width: parent.width
                                spacing: 8

                                Text {
                                    width: 62
                                    height: 28
                                    text: Lang.t("探头：")
                                    color: "#4b5563"
                                    font.pixelSize: 12
                                    font.family: Theme.fontFamily
                                    horizontalAlignment: Text.AlignRight
                                    verticalAlignment: Text.AlignVCenter
                                }

                                ComboBox {
                                    id: probeHeadBox
                                    width: parent.width - 70
                                    height: 28
                                    font.pixelSize: 12
                                    font.family: Theme.fontFamily
                                    model: root.probeHeadNames
                                    onActivated: function(index) {
                                        root.commitProbeHead(root.probeHeadNames[index])
                                    }
                                }
                            }

                            Row {
                                width: parent.width
                                spacing: 8

                                Text {
                                    width: 62
                                    height: 28
                                    text: Lang.t("接口刀柄：")
                                    color: "#4b5563"
                                    font.pixelSize: 12
                                    font.family: Theme.fontFamily
                                    horizontalAlignment: Text.AlignRight
                                    verticalAlignment: Text.AlignVCenter
                                }

                                ComboBox {
                                    id: probeHolderBox
                                    width: parent.width - 70
                                    height: 28
                                    font.pixelSize: 12
                                    font.family: Theme.fontFamily
                                    model: root.probeHolderNames
                                    onActivated: function(index) {
                                        root.commitProbeHolder(root.probeHolderNames[index])
                                    }
                                }
                            }
                        }
                    }

                    // 测量速度
                    Rectangle {
                        width: parent.width
                        height: 92
                        color: "#ffffff"
                        border.color: root.lineColor
                        border.width: 1
                        radius: 3

                        Text {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 7
                            text: Lang.t("测量速度")
                            color: "#2b3038"
                            font.pixelSize: 12
                            font.bold: true
                            font.family: Theme.fontFamily
                        }

                        Column {
                            anchors.left: parent.left
                            anchors.leftMargin: 10
                            anchors.right: parent.right
                            anchors.rightMargin: 10
                            anchors.top: parent.top
                            anchors.topMargin: 26
                            spacing: 6

                            Row {
                                width: parent.width
                                spacing: 6

                                FormRow {
                                    id: feedField
                                    width: parent.width - 62
                                    label: Lang.t("探测进给:")
                                    labelWidth: 78
                                    onEditingFinished: root.commitNumber("probeFeed", feedField.text, true)
                                }
                                Text {
                                    width: 56
                                    height: 26
                                    text: "mm/min"
                                    color: "#6b7280"
                                    font.pixelSize: 11
                                    font.family: Theme.fontFamily
                                    verticalAlignment: Text.AlignVCenter
                                }
                            }

                            Row {
                                width: parent.width
                                spacing: 6

                                FormRow {
                                    id: feed2Field
                                    width: parent.width - 62
                                    label: Lang.t("二次探测进给:")
                                    labelWidth: 78
                                    onEditingFinished: root.commitNumber("probeFeed2", feed2Field.text, true)
                                }
                                Text {
                                    width: 56
                                    height: 26
                                    text: "mm/min"
                                    color: "#6b7280"
                                    font.pixelSize: 11
                                    font.family: Theme.fontFamily
                                    verticalAlignment: Text.AlignVCenter
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
