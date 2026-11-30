#pragma once

#include <QHash>
#include <QObject>
#include <QRect>

class QWindow;

// 无边框窗口的本地窗口行为桥：QML 通过它调用 startSystemMove / startSystemResize
// 等原生方法，实现 Windows 下的窗口拖动、边缘缩放吸附与最小化/最大化/关闭。
class WindowController : public QObject {
    Q_OBJECT
public:
    explicit WindowController(QObject* parent = nullptr);

    Q_INVOKABLE void startSystemMove(QWindow* window);
    Q_INVOKABLE void startSystemResize(QWindow* window, int edges);
    Q_INVOKABLE void minimize(QWindow* window);
    Q_INVOKABLE void toggleMaximize(QWindow* window);
    Q_INVOKABLE void close(QWindow* window);
    Q_INVOKABLE void applyWindowCorners(QWindow* window);

    // 最大化时向下拖拽：先把窗口恢复到鼠标下，之后持续跟随鼠标移动
    Q_INVOKABLE void restoreUnderCursor(QWindow* window, qreal grabRatioX, int grabLocalY);
    Q_INVOKABLE void followCursor(QWindow* window, qreal grabRatioX, int grabLocalY);

    // 窗口是否处于「手动最大化」状态。
    // 无边框窗口在 Windows 下调用 showMaximized() 会被系统按保留的不可见标题栏
    // 高度做偏移（整体下移、底部状态栏被挤出屏幕），因此改为手动把窗口几何设为
    // 显示器工作区，并用本映射记录「最大化前几何」来判定状态。
    Q_INVOKABLE bool isMaximized(QWindow* window) const;

private:
    // 每个窗口最大化前的几何，供恢复定位与跟随；含键即视为「已手动最大化」。
    QHash<QWindow*, QRect> m_normalGeometries;
};
