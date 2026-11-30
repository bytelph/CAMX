import QtQuick
import QtQuick.Controls
import QtQuick.Window
import CAMX.Theme 1.0
import CAMX.NotificationManager 1.0
import CAMX.Simulation 1.0

// 单个 CAMX 文档窗口：由 WindowManager 在同一进程内动态创建（「新建项目」即再开一个）。
// 每个窗口拥有独立的 ribbon / 3D 视口 / 状态栏 / 项目树与无边框窗口控制。
ApplicationWindow {
    id: root
    // 默认窗口大小为当前屏幕的 75%（每次新建窗口均按此尺寸打开）。
    // Qt 6 中 Screen.width/height 已是逻辑像素（DIP），与 Window.width/height 同一坐标系，
    // 无需再除以 devicePixelRatio（否则高 DPI 缩放下窗口会缩成屏幕的 50%）。
    width: Math.round(Screen.width * 0.75)
    height: Math.round(Screen.height * 0.75)

    // 初始位置只在窗口创建时算一次。不能用 x/y 绑定：它们依赖 width/height，最大化
    // 时 width/height 被改变会触发绑定重算、把窗口重新居中，导致窗口整体下移、底部
    // 状态栏被挤出工作区（实测下移 24 逻辑像素，正是 (Screen.height-工作区高)/2）。
    Component.onCompleted: {
        x = Math.round((Screen.width - width) / 2)
        y = Math.round((Screen.height - height) / 2)
    }
    title: "CAMX — 计算机辅助制造"
    color: Theme.bg

    // 无边框窗口
    flags: Qt.Window | Qt.FramelessWindowHint

    // Windows 11 圆角：普通状态圆角，最大化/全屏不圆角（Win10 无此 API 自动回退）
    onVisibleChanged: if (visible) WindowController.applyWindowCorners(root)
    onVisibilityChanged: WindowController.applyWindowCorners(root)

    // 「导入模型」：把选中的文件转发给中央 3D 视口（Viewport 再转发到 GraphicsViewport）
    function importFile(url) {
        mainViewport.importFile(url)
    }

    // 「导出模型」：把保存路径转发给中央 3D 视口写文件
    function exportFile(url) {
        mainViewport.exportFile(url)
    }

    // 「刀具库」：打开模态刀具库对话框（Ribbon 的「文件/配置」或「配置」页按钮调用）
    function openToolLibrary() {
        toolLibraryDialog.open()
    }

    // 仿真控制器：每个文档窗口一个，绑定到本窗口的原生 OCCT 视口，
    // 由「仿真/几何仿真」与视口底部播放条驱动（播放/暂停/单步/重置）。
    SimulationController {
        id: simController
        viewport: mainViewport.gfxViewport
    }

    // 主内容区：用显式锚点纵向堆叠（而非 ColumnLayout）。中央视口区直接锚在 ribbon 底部，
    // ribbon 收起/展开的高度动画会同步带动 3D 视口与项目树平滑向上填满 / 向下回缩，
    // 避免 ColumnLayout 重新布局时逐帧跳变（那会导致过渡时出现空隙）。
    Ribbon {
        id: mainRibbon
        anchors.top: parent.top
        anchors.left: parent.left
        anchors.right: parent.right
        target: root
        viewport: mainViewport
        simController: simController
    }

    StatusBar {
        id: statusBar
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.bottom: parent.bottom
        cursorCoordinates: mainViewport.cursorCoordinates
        importStatus: mainViewport.importStatus
        exportStatus: mainViewport.exportStatus
        importProgress: mainViewport.importProgress
    }

    Item {
        id: viewportArea
        anchors.top: mainRibbon.bottom
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.bottom: statusBar.top

        // 3D 视口铺满中央区域（左右通铺，右侧属性面板已移除）
        Viewport {
            id: mainViewport
            anchors.fill: parent
        }

        // 仿真播放控制条：悬浮在视口底部中央（就绪后自动显示）
        SimulationBar {
            id: simulationBar
            controller: simController
            anchors.horizontalCenter: parent.horizontalCenter
            anchors.bottom: parent.bottom
            anchors.bottomMargin: 16
            z: 10
        }

        // 消息通知气泡：悬浮在 3D 视口顶部（ribbon 正下方），像手机推送一样弹出
        ToastLayer {
            id: toastLayer
            anchors.top: parent.top
            anchors.left: parent.left
            anchors.right: parent.right
            height: 0
            z: 200
        }

        // 全局消息通知（NotificationManager.push 广播）→ 本窗口气泡
        Connections {
            target: NotificationManager
            function onNotify(type, title, message) { toastLayer.push(type, title, message) }
        }

        // 模型导入结果 → 按类型弹出气泡（正在导入的中间态不弹，避免刷屏）
        Connections {
            target: mainViewport
            function onImportStatusChanged() {
                var s = mainViewport.importStatus
                if (s.indexOf("失败") >= 0)
                    toastLayer.push("error", "导入失败", s.replace("导入失败：", ""))
                else if (s.indexOf("已导入") === 0)
                    toastLayer.push("success", "导入成功", s.replace("已导入：", ""))
            }
        }

        // 模型导出结果 → 按类型弹出气泡（正在导出的中间态不弹）
        Connections {
            target: mainViewport
            function onExportStatusChanged() {
                var s = mainViewport.exportStatus
                if (s.indexOf("失败") >= 0)
                    toastLayer.push("error", "导出失败", s.replace("导出失败：", ""))
                else if (s.indexOf("已导出") === 0)
                    toastLayer.push("success", "导出成功", s.replace("已导出：", ""))
            }
        }

        // 项目树：半透明悬浮在视口左侧（上下边距一致）
        ProjectPanel {
            anchors.top: parent.top
            anchors.left: parent.left
            anchors.bottom: parent.bottom
            anchors.topMargin: 12
            anchors.leftMargin: 12
            anchors.bottomMargin: 12
            width: 260
        }
    }

    // —— 刀具库弹窗：独立无边框浮动窗口，父窗口为主文档窗口（窗口级模态）——
    ToolLibraryDialog {
        id: toolLibraryDialog
        ownerWindow: root
        transientParent: root
        modality: Qt.WindowModal
    }

    // —— 四周缩放把手（无边框窗口手动提供边缘拖拽缩放）——
    WindowResizeHandle { target: root; edges: 2;  cursorShape: Qt.SizeVerCursor;  anchors.top: parent.top;       anchors.left: parent.left;   anchors.right: parent.right;  height: 5; z: 100 }
    WindowResizeHandle { target: root; edges: 8;  cursorShape: Qt.SizeVerCursor;  anchors.bottom: parent.bottom; anchors.left: parent.left;   anchors.right: parent.right;  height: 5; z: 100 }
    WindowResizeHandle { target: root; edges: 1;  cursorShape: Qt.SizeHorCursor;  anchors.left: parent.left;     anchors.top: parent.top;      anchors.bottom: parent.bottom; width: 5;  z: 100 }
    WindowResizeHandle { target: root; edges: 4;  cursorShape: Qt.SizeHorCursor;  anchors.right: parent.right;   anchors.top: parent.top;      anchors.bottom: parent.bottom; width: 5;  z: 100 }
    WindowResizeHandle { target: root; edges: 3;  cursorShape: Qt.SizeFDiagCursor; anchors.top: parent.top;       anchors.left: parent.left;   width: 8; height: 8; z: 101 }
    WindowResizeHandle { target: root; edges: 6;  cursorShape: Qt.SizeBDiagCursor; anchors.top: parent.top;       anchors.right: parent.right;  width: 8; height: 8; z: 101 }
    WindowResizeHandle { target: root; edges: 9;  cursorShape: Qt.SizeBDiagCursor; anchors.bottom: parent.bottom; anchors.left: parent.left;   width: 8; height: 8; z: 101 }
    WindowResizeHandle { target: root; edges: 12; cursorShape: Qt.SizeFDiagCursor; anchors.bottom: parent.bottom; anchors.right: parent.right;  width: 8; height: 8; z: 101 }
}
