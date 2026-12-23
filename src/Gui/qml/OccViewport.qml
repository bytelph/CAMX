import QtQuick
import CAMX.Graphics 1.0
import CAMX.Cam 1.0

// 原生 OCCT AIS 视口（QQuickFramebufferObject 承载）
// 仅在 CAMX_WITH_OCCT=ON 时由 Viewport.qml 动态加载，避免无 OCCT 构建下解析失败
GraphicsViewport {
    id: occ
    anchors.fill: parent

    // CAM 控制器：每个文档窗口一个（随本视口创建/销毁），供项目树、ribbon 与参数面板使用。
    property var cam: camBackend
    CamController { id: camBackend }

    // 中键（滚轮按键）框选放大时的橡皮筋矩形。坐标由 GraphicsViewport 在 GUI 线程写入，
    // 松开后渲染线程按该矩形执行 WindowFit 放大。
    Rectangle {
        visible: parent.rubberBandVisible
        x: parent.rubberBandX
        y: parent.rubberBandY
        width: parent.rubberBandWidth
        height: parent.rubberBandHeight
        color: "#142f6fd0"      // 半透明蓝填充（#AARRGGBB，约 8% 不透明度）
        border.color: "#2f6fd0" // 实线蓝框
        border.width: 1
    }
}
