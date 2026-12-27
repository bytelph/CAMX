import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 刀具参数面板：点击装备树「刀具」子节点时显示在中间窗口
// 布局：顶部「参数」表单（ID/名称/规格/描述）+ 左侧刀具示意图（尺寸标注）
//       + 右侧「刃部参数 / 非刃部参数 / 转速进给」三组
// 平底刀 / 牛鼻刀 / 球头刀共享同一套参数（D/R/LC/LT/DB/D1/L1/D2/L2/…），区别是刀尖几何：
// 由圆角半径 R 决定 —— R=0 平底、0<R<D/2 牛鼻（平底 + 底棱圆角）、R>=D/2 球头（半球）。
Item {
    id: root
    property var params: null
    // 刀具轮廓类型（"ball"/"flat"/"bull"/…）。刀尖画法不再看 toolKind，改由圆角半径 R 决定
    //（R<=0 平底、R>=D/2 球头、0<R<D/2 牛鼻），与 3D 预览一致。
    property string toolKind: ""
    // 非刃部类型（0=笔直 1=台阶 2=坐标化）的本地可观察镜像。
    // 直接改 params.mode（JS 对象属性）QML 引擎不会通知绑定重算，
    // 单选按钮选中态与字段显隐都不会刷新；必须落到一个 QML 属性上。
    property int modeIndex: 0
    readonly property var p: root.params ? root.params : ({})
    readonly property color lineColor: "#d3d7dc"

    // 可编辑尺寸（D/LC/LT/DB/D1/L1/L2）提交后发出，通知外部（刀具库）按新参数重建 3D 模型。
    signal committed()

    // params 被整体替换（切换到另一个刀具节点）时，把可编辑字段刷新为新值。
    // 注意：这里必须直接读 root.params，不能走派生属性 root.p —— 在 onParamsChanged
    // 处理函数执行时，依赖 params 的 p 绑定未必已重算（QML 不保证通知顺序），
    // 读 p 会拿到旧值（null → {}），导致字段被刷成空串、模式回落到 0。
    onParamsChanged: {
        refreshEditable()
        modeIndex = (root.params && root.params.mode !== undefined) ? root.params.mode : 0
        schematic.requestPaint()
    }

    function fmt(key) {
        var v = root.params ? root.params[key] : undefined
        return String(v === undefined ? "" : v)
    }

    function refreshEditable() {
        dField.text = fmt("D")
        rField.text = fmt("R")
        lcField.text = fmt("LC")
        ltField.text = fmt("LT")
        bField.text = fmt("B")
        dbField.text = fmt("DB")
        d1Field.text = fmt("D1")
        l1Field.text = fmt("L1")
        d2Field.text = fmt("D2")
        l2Field.text = fmt("L2")
    }

    function commitNumber(key, rawText) {
        if (!root.params)
            return
        var v = parseFloat(rawText)
        if (isNaN(v) || v <= 0) {   // 非法或非正值：回退显示原值，不提交
            refreshEditable()
            return
        }
        root.params[key] = v
        root.committed()
        schematic.requestPaint()
    }

    // 锥度 B 允许 0（B=0 表示刃部为圆柱，B>0 为锥面），故单独提交、只拒绝负数。
    function commitB(rawText) {
        if (!root.params)
            return
        var v = parseFloat(rawText)
        if (isNaN(v) || v < 0) {   // 非法或负值：回退显示原值，不提交
            refreshEditable()
            return
        }
        root.params.B = v
        root.committed()
        schematic.requestPaint()
    }

    // 圆角半径 R 允许 0（R=0 平底刀），上限 D/2（R=D/2 即球头刀），超过则夹到 D/2。
    function commitR(rawText) {
        if (!root.params)
            return
        var v = parseFloat(rawText)
        if (isNaN(v) || v < 0) {   // 非法或负值：回退显示原值，不提交
            refreshEditable()
            return
        }
        var D = Number(root.params.D)
        if (!isNaN(D) && D > 0 && v > D / 2)
            v = D / 2
        root.params.R = v
        rField.text = String(v)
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

            // ================= 示意图 + 参数分组 =================
            Row {
                width: contentColumn.width
                spacing: 8
                height: root.height - 100   // 填满剩余高度（参数块 92 + 间距 8）

                // —— 左：刀具示意图（尺寸标注 DB / LT / LC / B / D）——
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

                        function num(key, def) {
                            var v = parseFloat(root.p[key])
                            return isNaN(v) ? def : v
                        }

                        // 刀尖类型（由圆角半径 R 与直径 D 决定）：0=平底(R<=0) 1=牛鼻(0<R<D/2) 2=球头(R>=D/2)
                        function tipMode() {
                            var R = num("R", 0)
                            if (R <= 0) return 0
                            var D = num("D", 10)
                            if (D > 0 && R >= D / 2 - 1e-9) return 2
                            return 1
                        }

                        // 圆角半径 R 对应的像素长度（half 为底半径 D/2 的像素半宽）
                        function cornerPx(half) {
                            var R = num("R", 0)
                            var D = num("D", 10)
                            if (D <= 0) return 0
                            return R * half / (D / 2)
                        }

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

                        onPaint: {
                            var ctx = getContext("2d")
                            ctx.clearRect(0, 0, width, height)

                            var cx = width * 0.50
                            var topY = 34
                            var botY = height - 44
                            var total = botY - topY

                            var D  = num("D", 10)
                            var LC = num("LC", 30)
                            var B  = num("B", 0)
                            var fw = Math.min(26, width * 0.15)   // 刃部半宽（对应 D）

                            ctx.fillStyle = "#d7dade"
                            ctx.strokeStyle = "#8b929a"
                            ctx.lineWidth = 1
                            ctx.font = "11px 'Microsoft YaHei'"

                            if (root.modeIndex === 1) {
                                // ============ 台阶：刃部(D/LC) → D1 连接圆 → 主杆段(D2) 连续 ============
                                // 参数语义（自刀尖向上量，均为绝对高度，非段长）：
                                //   L1 = D1 圆离刀尖高度；L2 = 主杆段(D2)下端面离刀尖高度。
                                //   中间连接面为锥面/圆柱面，端面连续不断开。
                                var D1 = num("D1", 0), L1 = num("L1", 0)
                                var D2 = num("D2", 0), L2 = num("L2", 0)
                                var LTn = num("LT", 100)
                                LTn = Math.max(LTn, LC + 1)
                                // 未填时用比例默认值；填了按真实值。
                                var eD1 = D1 > 0 ? D1 : D * 0.7
                                var eD2 = D2 > 0 ? D2 : D
                                var eL1 = Math.max(L1 > 0 ? L1 : LC + (LTn - LC) * 0.4, LC + 0.5)
                                var eL2 = Math.max(L2 > 0 ? L2 : eL1, eL1)
                                var w1 = Math.max(fw * eD1 / D, 1.5)
                                var w2 = Math.max(fw * eD2 / D, 1.5)

                                // 像素映射：刀尖 botY（下），刀顶 topY（上），总长 LTn。
                                var mm2px = total / LTn
                                var fluteTop = botY - LC * mm2px
                                var stepTop = botY - eL1 * mm2px
                                var shankBot = botY - eL2 * mm2px
                                // 刃部：B>0 时锥面（底 D → 顶 D+B），B=0 时圆柱。
                                // 刀尖：平底(R<=0)、球头(R>=D/2)半球、牛鼻(0<R<D/2)平底+底棱圆角。
                                var r = fw                                   // 底半宽（底径 D/2）
                                var fwTop = Math.max(fw * (D + B) / D, 1.5)  // 顶半宽（顶径 D+B）
                                var tm = tipMode()
                                var rr = cornerPx(r)                         // 底棱圆角（像素）
                                ctx.beginPath()
                                ctx.moveTo(cx - fwTop, fluteTop)
                                if (tm === 0) {
                                    // 平底
                                    ctx.lineTo(cx - r, botY)
                                    ctx.lineTo(cx + r, botY)
                                } else if (tm === 2) {
                                    // 球头（半球）
                                    ctx.lineTo(cx - r, botY - r)
                                    ctx.arc(cx, botY - r, r, Math.PI, 0, true)
                                    ctx.lineTo(cx + r, botY - r)
                                } else {
                                    // 牛鼻：侧刃下沿 + 左圆角 + 平底 + 右圆角
                                    ctx.lineTo(cx - r, botY - rr)
                                    ctx.arc(cx - (r - rr), botY - rr, rr, Math.PI, Math.PI / 2, true)
                                    ctx.lineTo(cx + (r - rr), botY)
                                    ctx.arc(cx + (r - rr), botY - rr, rr, Math.PI / 2, 0, true)
                                    ctx.lineTo(cx + r, botY - rr)
                                }
                                ctx.lineTo(cx + fwTop, fluteTop)
                                ctx.closePath()
                                ctx.fill()
                                ctx.stroke()

                                // 连接段 + 主杆段：单条连续轮廓（锥面/圆柱面），
                                // 刃部顶 fluteTop → D1 圆 stepTop → 主杆段底 shankBot → 刀顶 topY
                                ctx.beginPath()
                                ctx.moveTo(cx - fwTop, fluteTop)
                                ctx.lineTo(cx - w1, stepTop)
                                ctx.lineTo(cx - w2, shankBot)
                                ctx.lineTo(cx - w2, topY)
                                ctx.lineTo(cx + w2, topY)
                                ctx.lineTo(cx + w2, shankBot)
                                ctx.lineTo(cx + w1, stepTop)
                                ctx.lineTo(cx + fwTop, fluteTop)
                                ctx.closePath()
                                ctx.fill()
                                ctx.stroke()

                                // 标注
                                hDim(ctx, cx - fw, cx + fw, botY, botY + 14, "D")
                                vDim(ctx, fluteTop, botY, cx - fwTop, cx - fwTop - 20, "LC")
                                vDim(ctx, topY, botY, cx + w2, cx + w2 + 24, "LT")
                                hDim(ctx, cx - w1, cx + w1, stepTop, stepTop - 12, "D1")
                                vDim(ctx, stepTop, botY, cx - w1, cx - w1 - 20, "L1")
                                hDim(ctx, cx - w2, cx + w2, shankBot, shankBot - 12, "D2")
                                vDim(ctx, shankBot, botY, cx + w2, cx + w2 + 12, "L2")
                                if (tm === 1) {
                                    ctx.fillStyle = "#4b5563"
                                    ctx.textAlign = "left"
                                    ctx.textBaseline = "alphabetic"
                                    ctx.fillText("R", cx - r + 3, botY - rr - 4)
                                }
                            } else {
                                // ============ 笔直 / 坐标化：球头/平底刀示意 ============
                                var shank = Math.min(30, width * 0.18)
                                var cutter = Math.min(26, width * 0.15)
                                var fluteLen = (botY - topY) * 0.45
                                var fluteTop2 = botY - fluteLen
                                var r2 = cutter / 2
                                var tm2 = tipMode()
                                var rr2 = cornerPx(r2)
                                // 刀尖底边高度（用于锥面底边与标注）：球头为 botY - r2，平底/牛鼻为 botY
                                var tipY = (tm2 === 2) ? botY - r2 : botY

                                // 刀杆
                                ctx.beginPath()
                                ctx.rect(cx - shank / 2, topY, shank, fluteTop2 - topY)
                                ctx.fill()
                                ctx.stroke()
                                // 刀杆分界线
                                ctx.beginPath()
                                ctx.moveTo(cx - shank / 2, fluteTop2 - 26)
                                ctx.lineTo(cx + shank / 2, fluteTop2 - 26)
                                ctx.stroke()
                                // 刃部：B>0 时锥面（底 D → 顶 D+B），刀尖按平底/球头/牛鼻区分
                                var r2Top = Math.max(r2 * (D + B) / D, 1.5)
                                ctx.beginPath()
                                ctx.moveTo(cx - r2Top, fluteTop2)
                                if (tm2 === 0) {
                                    // 平底
                                    ctx.lineTo(cx - r2, botY)
                                    ctx.lineTo(cx + r2, botY)
                                } else if (tm2 === 2) {
                                    // 球头（半球）
                                    ctx.lineTo(cx - r2, botY - r2)
                                    ctx.arc(cx, botY - r2, r2, Math.PI, 0, true)
                                    ctx.lineTo(cx + r2, botY - r2)
                                } else {
                                    // 牛鼻：侧刃下沿 + 左圆角 + 平底 + 右圆角
                                    ctx.lineTo(cx - r2, botY - rr2)
                                    ctx.arc(cx - (r2 - rr2), botY - rr2, rr2, Math.PI, Math.PI / 2, true)
                                    ctx.lineTo(cx + (r2 - rr2), botY)
                                    ctx.arc(cx + (r2 - rr2), botY - rr2, rr2, Math.PI / 2, 0, true)
                                    ctx.lineTo(cx + r2, botY - rr2)
                                }
                                ctx.lineTo(cx + r2Top, fluteTop2)
                                ctx.closePath()
                                ctx.fill()
                                ctx.stroke()
                                // 螺旋线示意
                                ctx.strokeStyle = "#a3a9b1"
                                for (var i = 0; i < 3; i++) {
                                    var y0 = fluteTop2 + 8 + i * (fluteLen / 4)
                                    ctx.beginPath()
                                    ctx.moveTo(cx - r2 + 2, y0)
                                    ctx.quadraticCurveTo(cx, y0 + fluteLen / 8, cx + r2 - 2, y0 + 2)
                                    ctx.stroke()
                                }

                                // 标注
                                var ext = Math.max(shank, cutter) / 2
                                ctx.strokeStyle = "#8a8f96"
                                ctx.setLineDash([3, 3])
                                var xLT = cx + ext + 30
                                ctx.beginPath()
                                ctx.moveTo(cx + ext + 4, topY); ctx.lineTo(xLT + 6, topY)
                                ctx.moveTo(cx + ext + 4, botY); ctx.lineTo(xLT + 6, botY)
                                ctx.moveTo(xLT, topY);          ctx.lineTo(xLT, botY)
                                ctx.stroke()
                                ctx.setLineDash([])
                                ctx.beginPath()
                                ctx.moveTo(xLT - 3, topY + 6); ctx.lineTo(xLT, topY); ctx.lineTo(xLT + 3, topY + 6)
                                ctx.moveTo(xLT - 3, botY - 6); ctx.lineTo(xLT, botY); ctx.lineTo(xLT + 3, botY - 6)
                                ctx.stroke()
                                var xLC = cx - ext - 30
                                ctx.setLineDash([3, 3])
                                ctx.beginPath()
                                ctx.moveTo(cx - ext - 4, fluteTop2); ctx.lineTo(xLC - 6, fluteTop2)
                                ctx.moveTo(cx - ext - 4, botY);     ctx.lineTo(xLC - 6, botY)
                                ctx.moveTo(xLC, fluteTop2);          ctx.lineTo(xLC, botY)
                                ctx.stroke()
                                ctx.setLineDash([])
                                hDim(ctx, cx - shank / 2, cx + shank / 2, topY, topY - 12, "DB")
                                hDim(ctx, cx - r2, cx + r2, botY, botY + 14, "D")

                                ctx.fillStyle = "#4b5563"
                                ctx.textAlign = "center"
                                ctx.textBaseline = "alphabetic"
                                ctx.fillText("LT", xLT + 20, (topY + botY) / 2)
                                ctx.textAlign = "right"
                                ctx.fillText("LC", xLC - 10, (fluteTop2 + botY) / 2)
                                ctx.textAlign = "left"
                                ctx.fillText("B", cx + r2 + 8, tipY)
                                if (tm2 === 1) {
                                    ctx.fillStyle = "#4b5563"
                                    ctx.textAlign = "left"
                                    ctx.fillText("R", cx - r2 + 3, botY - rr2 - 4)
                                }
                            }
                        }
                    }
                }

                // —— 右：刀具总长 / 刃部参数 / 非刃部参数 / 转速进给 ——
                Column {
                    width: parent.width - (parent.width - 8) * 0.42 - 8
                    spacing: 8

                    // 刀具总长（单独一项，位于刃部参数之前）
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
                            text: Lang.t("刀具总长")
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
                                id: ltField
                                label: Lang.t("总长(LT):")
                                labelWidth: 78
                                onEditingFinished: root.commitNumber("LT", ltField.text)
                            }
                        }
                    }

                    // 刃部参数
                    Rectangle {
                        width: parent.width
                        height: root.toolKind === "bull" ? 180 : 150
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
                                labelWidth: 78
                                onEditingFinished: root.commitNumber("D", dField.text)
                            }
                            FormRow {
                                id: rField
                                label: Lang.t("圆角半径(R):")
                                labelWidth: 78
                                visible: root.toolKind === "bull"   // 仅牛鼻刀可编辑；平底/球头的 R 固定为 0 / D/2
                                onEditingFinished: root.commitR(rField.text)
                            }
                            FormRow {
                                id: lcField
                                label: Lang.t("刃部长度(LC):")
                                labelWidth: 78
                                onEditingFinished: root.commitNumber("LC", lcField.text)
                            }
                            FormRow {
                                id: bField
                                label: Lang.t("锥度(B):")
                                labelWidth: 78
                                onEditingFinished: root.commitB(bField.text)
                            }
                            FormRow { label: Lang.t("刀刃数:");     labelWidth: 78; text: String(root.p.flutes === undefined ? "" : root.p.flutes) }
                        }
                    }

                    // 非刃部参数
                    Rectangle {
                        width: parent.width
                        height: root.modeIndex === 1 ? 176 : (root.modeIndex === 2 ? 128 : 88)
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

                        // 笔直：刀杆直径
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
                                id: dbField
                                label: Lang.t("刀杆直径(DB):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("DB", dbField.text)
                            }
                        }

                        // 台阶：直径1 + 长度1 + 直径2 + 长度2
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
                                id: d1Field
                                label: Lang.t("直径1(D1):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("D1", d1Field.text)
                            }
                            FormRow {
                                id: l1Field
                                label: Lang.t("长度1(L1):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("L1", l1Field.text)
                            }
                            FormRow {
                                id: d2Field
                                label: Lang.t("直径2(D2):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("D2", d2Field.text)
                            }
                            FormRow {
                                id: l2Field
                                label: Lang.t("长度2(L2):")
                                labelWidth: 92
                                onEditingFinished: root.commitNumber("L2", l2Field.text)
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

                    // 转速/进给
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
                            text: Lang.t("转速/进给")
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

                            FormRow { label: Lang.t("进给率:");   labelWidth: 78; text: String(root.p.feed === undefined ? "" : root.p.feed) }
                            FormRow { label: Lang.t("主轴转速:"); labelWidth: 78; text: String(root.p.speed === undefined ? "" : root.p.speed) }
                        }
                    }
                }
            }
        }
    }
}
