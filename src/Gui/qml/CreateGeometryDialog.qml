import QtQuick
import QtQuick.Controls
import QtQuick.Window
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// 「创建几何体」对话框（参考 NX 创建几何体）：
//   类型（mill_planar…）→ 几何子类型（MCS / WORKPIECE / MILL_AREA / MILL_BOUNDARY）
//   → 位置（GEOMETRY）→ 名称（系统名称 / 用户定义名称）→ 确定 / 应用 / 取消。
// 对话框只收集参数并回调 ownerWindow.createGeometryNode()；
// 创建出的节点由窗口（项目）持有并在左侧「操作 → 几何体」中列出。
Window {
    id: dlg
    title: Lang.t("创建几何体")
    flags: Qt.Window | Qt.FramelessWindowHint
    color: "#f2f3f5"
    visible: false
    width: 420
    height: 520
    minimumWidth: 380
    minimumHeight: 500

    property var ownerWindow: null
    property bool centered: false

    // 类型：与《加工策略》的五类一致（NX 里该下拉显示的也是 mill_planar 这类内部名）
    property var geometryTypes: [
        "mill_planar", "mill_contour", "hole_making", "mill_multi_axis", "mill_multi_blade"
    ]

    // 几何子类型（mill_planar 的四种）。图标复用 ToolIcon；名称用 NX 内部名。
    property var subtypes: [
        { name: "MCS",           icon: "axis",    tint: "#5f7f9f" },
        { name: "WORKPIECE",     icon: "stock",   tint: "#6d7580" },
        { name: "MILL_AREA",     icon: "face",    tint: "#d98a2b" },
        { name: "MILL_BOUNDARY", icon: "contour", tint: "#d98a2b" }
    ]
    property int subtypeIndex: 0
    // 各子类型已创建的数量（系统名称 MCS 1 / MCS 2 …）
    property var seqByKind: ({})

    readonly property color lineColor: "#dde1e6"
    readonly property color textColor: "#2b3038"
    readonly property color accentBlue: "#2f6fd0"

    function nextName(kind) {
        return kind + " " + ((dlg.seqByKind[kind] || 0) + 1)
    }

    // 按当前子类型刷新「系统名称 / 用户定义名称」默认值
    function refreshNames() {
        var kind = dlg.subtypes[dlg.subtypeIndex].name
        var name = dlg.nextName(kind)
        systemNameField.text = name
        userNameField.text = name
    }

    function selectSubtype(index) {
        dlg.subtypeIndex = index
        dlg.refreshNames()
    }

    // 确定 / 应用：生成节点交给主窗口（项目），随后刷新默认名称；
    // closeAfter = true 时关闭对话框（确定），false 时保持打开（应用）。
    function apply(closeAfter) {
        var kind = dlg.subtypes[dlg.subtypeIndex].name
        var sys = systemNameField.text
        var user = userNameField.text.trim()
        if (user === "")
            user = sys
        dlg.seqByKind[kind] = (dlg.seqByKind[kind] || 0) + 1
        if (dlg.ownerWindow && dlg.ownerWindow.createGeometryNode) {
            dlg.ownerWindow.createGeometryNode({
                type: dlg.geometryTypes[typeCombo.currentIndex],
                subtype: kind,
                systemName: sys,
                userName: user,
                position: "GEOMETRY"
            })
        }
        dlg.refreshNames()
        if (closeAfter)
            dlg.close()
    }

    // 首次打开相对主窗口居中，之后保留用户拖动的位置
    function open() {
        if (!dlg.centered && dlg.ownerWindow) {
            dlg.x = Math.round(dlg.ownerWindow.x + (dlg.ownerWindow.width - dlg.width) / 2)
            dlg.y = Math.round(dlg.ownerWindow.y + (dlg.ownerWindow.height - dlg.height) / 2)
            dlg.centered = true
        }
        dlg.refreshNames()
        dlg.show()
        dlg.raise()
        dlg.requestActivate()
    }

    // Windows 11 圆角（与主窗口一致）
    onVisibleChanged: if (visible) WindowController.applyWindowCorners(dlg)

    // Esc 关闭
    Shortcut {
        sequence: StandardKey.Cancel
        context: Qt.WindowShortcut
        onActivated: dlg.close()
    }

    // —— 小节标题：蓝色 ▾ + 粗体标题 + 下分隔线 ——
    component SectionHeader: Item {
        property string title: ""
        width: parent ? parent.width : 0
        height: 20

        Text {
            anchors.left: parent.left
            anchors.verticalCenter: parent.verticalCenter
            text: "▾"
            color: dlg.accentBlue
            font.pixelSize: 11
            font.bold: true
            font.family: Theme.fontFamily
        }
        Text {
            anchors.left: parent.left
            anchors.leftMargin: 16
            anchors.verticalCenter: parent.verticalCenter
            text: parent.title
            color: "#1f2329"
            font.pixelSize: 13
            font.bold: true
            font.family: Theme.fontFamily
        }
        Rectangle {
            anchors.left: parent.left
            anchors.right: parent.right
            anchors.bottom: parent.bottom
            height: 1
            color: dlg.lineColor
        }
    }

    Rectangle {
        id: frame
        anchors.fill: parent
        color: "#f2f3f5"
        border.color: "#9aa0a8"
        border.width: 1

        // ================= 标题栏 =================
        Rectangle {
            id: header
            anchors.top: parent.top
            anchors.left: parent.left
            anchors.right: parent.right
            height: 40
            color: "#ffffff"

            // 整行可拖动窗口
            MouseArea {
                id: titleDrag
                anchors.fill: parent
                acceptedButtons: Qt.LeftButton

                property bool dragging: false
                property real pressX: 0
                property real pressY: 0

                onPressed: (mouse) => {
                    dragging = false
                    pressX = mouse.x
                    pressY = mouse.y
                }
                onPositionChanged: (mouse) => {
                    if (dragging) return
                    if (Math.abs(mouse.x - pressX) + Math.abs(mouse.y - pressY) > 6) {
                        dragging = true
                        WindowController.startSystemMove(dlg)
                    }
                }
                onReleased: dragging = false
                onCanceled: dragging = false
            }

            Row {
                anchors.left: parent.left
                anchors.leftMargin: 12
                anchors.verticalCenter: parent.verticalCenter
                spacing: 8

                ToolIcon {
                    name: "cube"
                    size: 18
                    color: dlg.accentBlue
                }
                Text {
                    text: Lang.t("创建几何体")
                    color: "#1f2329"
                    font.pixelSize: 14
                    font.bold: true
                    font.family: Theme.fontFamily
                }
            }

            Row {
                anchors.right: parent.right
                anchors.top: parent.top
                anchors.bottom: parent.bottom

                // 帮助「?」
                Item {
                    width: 32
                    height: parent.height

                    Text {
                        anchors.centerIn: parent
                        text: "?"
                        color: helpMouse.containsMouse ? "#1f2329" : "#6b7280"
                        font.pixelSize: 14
                        font.family: Theme.fontFamily
                    }
                    MouseArea {
                        id: helpMouse
                        anchors.fill: parent
                        hoverEnabled: true
                        cursorShape: Qt.PointingHandCursor
                    }
                    ToolTip.visible: helpMouse.containsMouse
                    ToolTip.text: Lang.t("选择类型与几何子类型，输入名称后点「确定」创建")
                    ToolTip.delay: 300
                }

                WindowButton {
                    type: "close"
                    onClicked: dlg.close()
                }
            }

            Rectangle {
                anchors.bottom: parent.bottom
                anchors.left: parent.left
                anchors.right: parent.right
                height: 1
                color: dlg.lineColor
            }
        }

        // ================= 内容 =================
        Column {
            id: content
            anchors.top: header.bottom
            anchors.left: parent.left
            anchors.right: parent.right
            anchors.topMargin: 12
            anchors.leftMargin: 14
            anchors.rightMargin: 14
            spacing: 10

            SectionHeader { title: Lang.t("类型") }

            ComboBox {
                id: typeCombo
                width: parent.width
                model: dlg.geometryTypes
                currentIndex: 0
                font.pixelSize: 12
                font.family: Theme.fontFamily
            }

            SectionHeader { title: Lang.t("几何子类型") }

            Row {
                spacing: 14

                Repeater {
                    model: dlg.subtypes

                    Rectangle {
                        id: tile
                        readonly property bool selected: index === dlg.subtypeIndex
                        width: 68
                        height: 68
                        radius: 5
                        color: selected ? "#e3edf9"
                                        : (tileMouse.containsMouse ? "#f0f3f7" : "transparent")
                        border.width: 1
                        border.color: selected ? "#2f6fd0"
                                               : (tileMouse.containsMouse ? "#d5dbe3" : "transparent")
                        Behavior on color { ColorAnimation { duration: 100 } }

                        ToolIcon {
                            anchors.centerIn: parent
                            name: modelData.icon
                            size: 32
                            color: modelData.tint
                        }

                        MouseArea {
                            id: tileMouse
                            anchors.fill: parent
                            hoverEnabled: true
                            cursorShape: Qt.PointingHandCursor
                            onClicked: dlg.selectSubtype(index)
                        }

                        ToolTip.visible: tileMouse.containsMouse
                        ToolTip.text: modelData.name
                        ToolTip.delay: 300
                    }
                }
            }

            SectionHeader { title: Lang.t("位置") }

            Row {
                width: parent.width
                height: 30
                spacing: 10

                Text {
                    width: 56
                    anchors.verticalCenter: parent.verticalCenter
                    text: Lang.t("几何体")
                    color: dlg.textColor
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                }
                ComboBox {
                    id: positionCombo
                    width: parent.width - 66
                    model: ["GEOMETRY"]
                    currentIndex: 0
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                }
            }

            SectionHeader { title: Lang.t("名称") }

            Text {
                text: Lang.t("系统名称")
                color: dlg.textColor
                font.pixelSize: 12
                font.family: Theme.fontFamily
            }
            TextField {
                id: systemNameField
                width: parent.width
                readOnly: true
                selectByMouse: true
                font.pixelSize: 12
                font.family: Theme.fontFamily
            }

            Text {
                text: Lang.t("用户定义名称")
                color: dlg.textColor
                font.pixelSize: 12
                font.family: Theme.fontFamily
            }
            TextField {
                id: userNameField
                width: parent.width
                selectByMouse: true
                font.pixelSize: 12
                font.family: Theme.fontFamily
            }
        }

        // ================= 底部按钮 =================
        Rectangle {
            id: footer
            anchors.bottom: parent.bottom
            anchors.left: parent.left
            anchors.right: parent.right
            height: 52
            color: "#ffffff"

            Rectangle {
                anchors.top: parent.top
                anchors.left: parent.left
                anchors.right: parent.right
                height: 1
                color: dlg.lineColor
            }

            Row {
                anchors.right: parent.right
                anchors.rightMargin: 14
                anchors.verticalCenter: parent.verticalCenter
                spacing: 10

                DialogButton {
                    width: 84
                    text: Lang.t("确定")
                    primary: true
                    onClicked: dlg.apply(true)
                }
                DialogButton {
                    width: 84
                    text: Lang.t("应用")
                    onClicked: dlg.apply(false)
                }
                DialogButton {
                    width: 84
                    text: Lang.t("取消")
                    onClicked: dlg.close()
                }
            }
        }
    }
}
