import QtQuick
import QtQuick.Controls
import CAMX.Theme 1.0
import CAMX.Lang 1.0

// ribbon 工具按钮：仅图标（悬停高亮 + 气泡提示文字）；
// large = true 时用更大的图标（用于「插入」等需要大图标的工具栏），同样不显示文字标签。
Rectangle {
    id: btn
    property string text: ""
    property string icon: ""
    property bool large: false
    signal clicked()

    width: large ? 48 : 40
    height: large ? 48 : 40
    radius: 4
    color: mouse.containsMouse ? Theme.bgElevated : "transparent"
    Behavior on color { ColorAnimation { duration: 120 } }

    ToolIcon {
        anchors.centerIn: parent
        name: btn.icon
        size: btn.large ? 32 : 22
        color: mouse.containsMouse ? Theme.textBright : Theme.textDim
    }

    ToolTip.visible: mouse.containsMouse && btn.text !== ""
    ToolTip.text: Lang.t(btn.text)
    ToolTip.delay: 400

    MouseArea {
        id: mouse
        anchors.fill: parent
        hoverEnabled: true
        cursorShape: Qt.PointingHandCursor
        onClicked: btn.clicked()
    }
}
