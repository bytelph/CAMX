import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Agent 1.0
import CAMX.Lang 1.0

// Agent 聊天窗（布局参考 Codex）：左侧会话侧栏（项目 / 最近会话）+ 右侧聊天区
// （标题栏、消息列表、底部输入卡片）。
// 后端：AgentController 驱动本地 Claude Code CLI（stream-json 常驻进程），
// 消息模型来自 backend.messages（role = user / assistant / tool / system / error）。
// 宽度由外部（CamxWindow.viewportArea）控制：默认与 3D 视口 1:1，自动位于 3D 视口左侧，右边界可拖拽。
Item {
    id: chatPanel

    // —— Claude Code 会话后端 ——
    AgentController { id: backend }

    // 提交输入框内容（Enter 或点击发送键）
    function submit() {
        var text = composerInput.text.trim()
        if (text.length === 0 || backend.busy)
            return
        backend.send(text)
        composerInput.text = ""
        composerInput.forceActiveFocus()
    }

    // —— Codex 风格固定浅色配色（不随系统深色主题变化，与截图一致）——
    readonly property color sidebarBg: "#f7f4ed"
    readonly property color sidebarHover: "#efebe2"
    readonly property color sidebarSelected: "#e9e5db"
    readonly property color textMain: "#2b2b2b"
    readonly property color textMuted: "#8a8a8a"
    readonly property color textDim: "#b0aca4"
    readonly property color bubbleColor: "#e8f0fe"
    readonly property color accentBlue: "#8aa9e8"

    // 会话标题：取当前会话第一条用户消息（由后端维护；没有消息时显示占位标题）
    readonly property string conversationTitle: backend.currentChatTitle

    Rectangle {
        anchors.fill: parent
        color: "#ffffff"

        // ================= 左侧会话侧栏 =================
        Rectangle {
            id: sidebar
            anchors.left: parent.left
            anchors.top: parent.top
            anchors.bottom: parent.bottom
            width: Math.max(170, Math.min(220, Math.round(chatPanel.width * 0.36)))
            color: chatPanel.sidebarBg

            // 右缘细分隔线
            Rectangle {
                anchors.right: parent.right
                anchors.top: parent.top
                anchors.bottom: parent.bottom
                width: 1
                color: Qt.rgba(0, 0, 0, 0.05)
            }

            // —— 顶部：品牌 + 通知/搜索 ——
            Item {
                id: sideHeader
                anchors.left: parent.left
                anchors.right: parent.right
                anchors.top: parent.top
                height: 52

                Text {
                    anchors.left: parent.left
                    anchors.leftMargin: 16
                    anchors.verticalCenter: parent.verticalCenter
                    text: "Agent"
                    color: chatPanel.textMain
                    font.pixelSize: 16
                    font.bold: true
                    font.family: Theme.fontFamily
                }
                ToolIcon {
                    anchors.left: parent.left
                    anchors.leftMargin: 16 + 48
                    anchors.verticalCenter: parent.verticalCenter
                    name: "chevron_down"
                    size: 12
                    color: chatPanel.textMuted
                }

                Row {
                    anchors.right: parent.right
                    anchors.rightMargin: 10
                    anchors.verticalCenter: parent.verticalCenter
                    spacing: 2

                    Item {
                        width: 28; height: 28
                        ToolIcon {
                            anchors.centerIn: parent
                            name: "bell"
                            size: 16
                            color: chatPanel.textMuted
                        }
                    }
                    Item {
                        width: 28; height: 28
                        ToolIcon {
                            anchors.centerIn: parent
                            name: "search"
                            size: 16
                            color: chatPanel.textMuted
                        }
                    }
                }
            }

            // —— 新聊天 ——
            Rectangle {
                id: newChatRow
                anchors.left: parent.left
                anchors.right: parent.right
                anchors.top: sideHeader.bottom
                anchors.leftMargin: 10
                anchors.rightMargin: 10
                height: 36
                radius: 8
                color: newChatMouse.containsMouse ? chatPanel.sidebarHover : "transparent"

                Row {
                    anchors.left: parent.left
                    anchors.leftMargin: 10
                    anchors.verticalCenter: parent.verticalCenter
                    spacing: 8
                    ToolIcon { name: "newchat"; size: 15; color: chatPanel.textMain; anchors.verticalCenter: parent.verticalCenter }
                    Text {
                        text: Lang.t("新聊天")
                        color: chatPanel.textMain
                        font.pixelSize: 13
                        font.family: Theme.fontFamily
                        anchors.verticalCenter: parent.verticalCenter
                    }
                }
                MouseArea {
                    id: newChatMouse
                    anchors.fill: parent
                    hoverEnabled: true
                    cursorShape: Qt.PointingHandCursor
                    onClicked: {
                        backend.newChat()
                        composerInput.text = ""
                    }
                }
            }

            // —— 项目 / 最近 会话列表 ——
            Flickable {
                anchors.left: parent.left
                anchors.right: parent.right
                anchors.top: newChatRow.bottom
                anchors.bottom: bottomPill.top
                anchors.topMargin: 8
                anchors.bottomMargin: 8
                clip: true
                contentHeight: sideList.height
                boundsBehavior: Flickable.StopAtBounds

                Column {
                    id: sideList
                    width: parent.width
                    spacing: 0

                    Text {
                        width: parent.width
                        height: 30
                        leftPadding: 20
                        verticalAlignment: Text.AlignVCenter
                        text: Lang.t("项目")
                        color: chatPanel.textMuted
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                    }
                    Text {
                        width: parent.width
                        height: 26
                        leftPadding: 20
                        verticalAlignment: Text.AlignVCenter
                        text: Lang.t("没有项目")
                        color: chatPanel.textDim
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                    }
                    Text {
                        width: parent.width
                        height: 34
                        leftPadding: 20
                        verticalAlignment: Text.AlignBottom
                        text: Lang.t("最近")
                        color: chatPanel.textMuted
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                    }

                    Text {
                        width: parent.width
                        height: 26
                        leftPadding: 20
                        verticalAlignment: Text.AlignVCenter
                        visible: backend.chats.length === 0
                        text: Lang.t("暂无历史会话")
                        color: chatPanel.textDim
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                    }

                    Repeater {
                        model: backend.chats
                        Rectangle {
                            width: sideList.width - 20
                            x: 10
                            height: 34
                            radius: 8
                            color: backend.currentChatId === modelData.id
                                   ? chatPanel.sidebarSelected
                                   : (recentMouse.containsMouse ? chatPanel.sidebarHover : "transparent")

                            Text {
                                anchors.left: parent.left
                                anchors.leftMargin: 10
                                anchors.right: parent.right
                                anchors.rightMargin: 8
                                anchors.verticalCenter: parent.verticalCenter
                                text: modelData.title
                                color: chatPanel.textMain
                                font.pixelSize: 13
                                font.family: Theme.fontFamily
                                elide: Text.ElideRight
                            }
                            MouseArea {
                                id: recentMouse
                                anchors.fill: parent
                                hoverEnabled: true
                                cursorShape: Qt.PointingHandCursor
                                onClicked: backend.switchChat(modelData.id)
                            }
                        }
                    }
                }
            }

            // —— 底部「开始使用」进度胶囊 ——
            Rectangle {
                id: bottomPill
                anchors.left: parent.left
                anchors.right: parent.right
                anchors.bottom: parent.bottom
                anchors.leftMargin: 10
                anchors.rightMargin: 10
                anchors.bottomMargin: 10
                height: 34
                radius: 17
                color: "#ffffff"
                border.color: Qt.rgba(0, 0, 0, 0.08)
                border.width: 1

                Rectangle {
                    anchors.left: parent.left
                    anchors.leftMargin: 8
                    anchors.verticalCenter: parent.verticalCenter
                    width: 20; height: 20; radius: 10
                    color: "transparent"
                    border.color: Qt.rgba(0, 0, 0, 0.25)
                    border.width: 1.4
                }
                Text {
                    anchors.left: parent.left
                    anchors.leftMargin: 36
                    anchors.verticalCenter: parent.verticalCenter
                    text: Lang.t("开始使用")
                    color: chatPanel.textMain
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                }
                Text {
                    anchors.right: parent.right
                    anchors.rightMargin: 14
                    anchors.verticalCenter: parent.verticalCenter
                    text: "0/4"
                    color: chatPanel.textMuted
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                }
            }
        }

        // ================= 右侧聊天区 =================
        Rectangle {
            id: chatArea
            anchors.left: sidebar.right
            anchors.right: parent.right
            anchors.top: parent.top
            anchors.bottom: parent.bottom
            color: "#ffffff"

            // —— 聊天区标题栏：会话标题 + 右侧操作图标 ——
            Item {
                id: chatHeader
                anchors.left: parent.left
                anchors.right: parent.right
                anchors.top: parent.top
                height: 52

                Text {
                    anchors.left: parent.left
                    anchors.leftMargin: 22
                    anchors.verticalCenter: parent.verticalCenter
                    text: chatPanel.conversationTitle
                    color: chatPanel.textMain
                    font.pixelSize: 13
                    font.bold: true
                    font.family: Theme.fontFamily
                }

                Row {
                    anchors.right: parent.right
                    anchors.rightMargin: 14
                    anchors.verticalCenter: parent.verticalCenter
                    spacing: 4

                    Repeater {
                        model: ["dots", "share", "sidebar"]
                        Item {
                            width: 30; height: 30
                            ToolIcon {
                                anchors.centerIn: parent
                                name: modelData
                                size: 16
                                color: "#4b4b4b"
                            }
                        }
                    }
                }
            }

            // —— 消息列表（由 backend.messages 驱动）——
            ListView {
                id: messageList
                anchors.left: parent.left
                anchors.right: parent.right
                anchors.top: chatHeader.bottom
                anchors.bottom: composer.top
                anchors.bottomMargin: 8
                clip: true
                model: backend.messages
                spacing: 18
                topMargin: 24
                bottomMargin: 24
                boundsBehavior: Flickable.StopAtBounds
                onCountChanged: Qt.callLater(messageList.positionViewAtEnd)

                // 发送/回复状态变化后滚到底部；流式增量时若停在底部附近则跟随
                Connections {
                    target: backend
                    function onBusyChanged() { Qt.callLater(messageList.positionViewAtEnd) }
                    function onStreamingDelta() {
                        var distance = messageList.contentHeight - (messageList.contentY + messageList.height)
                        if (distance < 140)
                            Qt.callLater(messageList.positionViewAtEnd)
                    }
                }

                delegate: Item {
                    id: msgItem
                    width: ListView.view.width
                    height: msgColumn.height
                    readonly property string msgRole: model.msgRole || "assistant"
                    readonly property string msgText: model.msgText || ""

                    Column {
                        id: msgColumn
                        width: parent.width
                        spacing: 0

                        // —— 用户消息：右对齐气泡 ——
                        Item {
                            width: parent.width
                            height: msgRole === "user" ? userText.height + 18 : 0
                            visible: msgRole === "user"

                            TextMetrics {
                                id: userMetrics
                                font: userText.font
                                text: msgItem.msgText
                            }

                            Rectangle {
                                anchors.right: parent.right
                                anchors.rightMargin: 24
                                width: userText.width + 34
                                height: userText.height + 18
                                radius: 17
                                color: chatPanel.bubbleColor

                                Text {
                                    id: userText
                                    x: 17
                                    y: 9
                                    width: Math.min(userMetrics.width, msgItem.width - 140)
                                    text: msgItem.msgText
                                    color: chatPanel.textMain
                                    font.pixelSize: 13
                                    font.family: Theme.fontFamily
                                    wrapMode: Text.Wrap
                                    lineHeight: 1.3
                                    textFormat: Text.PlainText
                                }
                            }
                        }

                        // —— 助手回复：左对齐 + 操作图标行 ——
                        Item {
                            width: parent.width
                            height: msgRole === "assistant" ? assistantCol.height : 0
                            visible: msgRole === "assistant"

                            Column {
                                id: assistantCol
                                anchors.left: parent.left
                                anchors.leftMargin: 24
                                anchors.right: parent.right
                                anchors.rightMargin: 40
                                spacing: 10

                                Text {
                                    width: parent.width
                                    text: msgItem.msgText
                                    color: chatPanel.textMain
                                    font.pixelSize: 13
                                    font.family: Theme.fontFamily
                                    wrapMode: Text.Wrap
                                    lineHeight: 1.3
                                    textFormat: Text.PlainText
                                }

                                Row {
                                    spacing: 12
                                    Repeater {
                                        model: ["copy", "thumbdown", "speaker", "dots"]
                                        ToolIcon {
                                            name: modelData
                                            size: 15
                                            color: "#8a8a8a"
                                            anchors.verticalCenter: parent.verticalCenter
                                        }
                                    }
                                }
                            }
                        }

                        // —— 工具调用：弱化的一行 ——
                        Item {
                            width: parent.width
                            height: msgRole === "tool" ? toolText.height : 0
                            visible: msgRole === "tool"

                            Text {
                                id: toolText
                                anchors.left: parent.left
                                anchors.leftMargin: 24
                                text: "· " + msgItem.msgText
                                color: chatPanel.textMuted
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                            }
                        }

                        // —— 系统提示：弱化的一行 ——
                        Item {
                            width: parent.width
                            height: msgRole === "system" ? systemText.height : 0
                            visible: msgRole === "system"

                            Text {
                                id: systemText
                                anchors.left: parent.left
                                anchors.leftMargin: 24
                                anchors.right: parent.right
                                anchors.rightMargin: 40
                                text: msgItem.msgText
                                color: chatPanel.textMuted
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                                wrapMode: Text.Wrap
                                textFormat: Text.PlainText
                            }
                        }

                        // —— 错误提示 ——
                        Item {
                            width: parent.width
                            height: msgRole === "error" ? errorText.height : 0
                            visible: msgRole === "error"

                            Text {
                                id: errorText
                                anchors.left: parent.left
                                anchors.leftMargin: 24
                                anchors.right: parent.right
                                anchors.rightMargin: 24
                                text: msgItem.msgText
                                color: "#c0392b"
                                font.pixelSize: 12
                                font.family: Theme.fontFamily
                                wrapMode: Text.Wrap
                                textFormat: Text.PlainText
                            }
                        }
                    }
                }

                // 正在回复：底部状态行（呼吸圆点）
                footer: Item {
                    width: messageList.width
                    height: backend.busy ? busyRow.height + 18 : 0
                    visible: backend.busy   // 高度为 0 的子项仍会绘制，必须显式隐藏

                    Row {
                        id: busyRow
                        anchors.left: parent.left
                        anchors.leftMargin: 24
                        anchors.top: parent.top
                        anchors.topMargin: 18
                        spacing: 8

                        Rectangle {
                            width: 8
                            height: 8
                            radius: 4
                            color: chatPanel.accentBlue
                            anchors.verticalCenter: parent.verticalCenter

                            SequentialAnimation on opacity {
                                running: backend.busy
                                loops: Animation.Infinite
                                NumberAnimation { from: 1; to: 0.25; duration: 600 }
                                NumberAnimation { from: 0.25; to: 1; duration: 600 }
                            }
                        }
                        Text {
                            text: Lang.t("Agent 正在回复…")
                            color: chatPanel.textMuted
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                            anchors.verticalCenter: parent.verticalCenter
                        }
                    }
                }
            }

            // 空会话提示
            Text {
                anchors.centerIn: messageList
                visible: backend.messages.count === 0 && !backend.busy
                text: Lang.t("有什么可以帮你？")
                color: chatPanel.textDim
                font.pixelSize: 14
                font.family: Theme.fontFamily
            }

            // —— 底部输入卡片 ——
            Item {
                id: composer
                anchors.left: parent.left
                anchors.right: parent.right
                anchors.bottom: parent.bottom
                anchors.leftMargin: 16
                anchors.rightMargin: 16
                anchors.bottomMargin: 16
                height: 108

                Rectangle {
                    anchors.fill: parent
                    radius: 14
                    color: "#ffffff"
                    border.color: Qt.rgba(0, 0, 0, 0.12)
                    border.width: 1
                }

                TextArea {
                    id: composerInput
                    anchors.left: parent.left
                    anchors.right: parent.right
                    anchors.top: parent.top
                    anchors.leftMargin: 16
                    anchors.rightMargin: 16
                    anchors.topMargin: 12
                    height: 48
                    padding: 0
                    placeholderText: Lang.t("和 Agent 一起工作")
                    placeholderTextColor: "#b0b0b0"
                    color: chatPanel.textMain
                    font.pixelSize: 13
                    font.family: Theme.fontFamily
                    wrapMode: TextArea.Wrap
                    background: Item { }

                    // Enter 发送，Shift+Enter 换行
                    Keys.onPressed: function(event) {
                        if (event.key === Qt.Key_Return || event.key === Qt.Key_Enter) {
                            if (event.modifiers & Qt.ShiftModifier) {
                                event.accepted = false
                            } else {
                                event.accepted = true
                                chatPanel.submit()
                            }
                        }
                    }
                }

                // 卡片底行：左「+ 请求批准」，右 模型名 + 麦克风 + 发送
                Row {
                    anchors.left: parent.left
                    anchors.leftMargin: 14
                    anchors.bottom: parent.bottom
                    anchors.bottomMargin: 12
                    spacing: 8

                    ToolIcon { name: "plus"; size: 16; color: "#4b4b4b"; anchors.verticalCenter: parent.verticalCenter }
                    Text {
                        text: Lang.t("请求批准")
                        color: chatPanel.textMuted
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                        anchors.verticalCenter: parent.verticalCenter
                    }
                }

                Row {
                    anchors.right: parent.right
                    anchors.rightMargin: 12
                    anchors.bottom: parent.bottom
                    anchors.bottomMargin: 9
                    spacing: 10

                    Text {
                        text: "Agent"
                        color: chatPanel.textMuted
                        font.pixelSize: 12
                        font.family: Theme.fontFamily
                        anchors.verticalCenter: parent.verticalCenter
                    }
                    ToolIcon { name: "mic"; size: 16; color: "#4b4b4b"; anchors.verticalCenter: parent.verticalCenter }

                    // 发送 / 停止：回复中点击 = 停止本轮
                    Rectangle {
                        id: sendButton
                        width: 32; height: 32; radius: 16
                        readonly property bool canSend: composerInput.text.trim().length > 0
                        color: (backend.busy || sendButton.canSend) ? chatPanel.accentBlue : "#c9d4ea"

                        ToolIcon {
                            anchors.centerIn: parent
                            name: "arrow_up"
                            size: 14
                            color: "#ffffff"
                            visible: !backend.busy
                        }
                        Rectangle {
                            anchors.centerIn: parent
                            width: 10; height: 10; radius: 2
                            color: "#ffffff"
                            visible: backend.busy
                        }
                        MouseArea {
                            anchors.fill: parent
                            cursorShape: (backend.busy || sendButton.canSend) ? Qt.PointingHandCursor : Qt.ArrowCursor
                            onClicked: backend.busy ? backend.stop() : chatPanel.submit()
                        }
                    }
                }
            }
        }
    }
}
