#include "Gui/WindowController.h"

#include <QCursor>
#include <QGuiApplication>
#include <QScreen>
#include <QWindow>

#ifdef Q_OS_WIN
#include <windows.h>
#include <dwmapi.h>
#endif

WindowController::WindowController(QObject* parent) : QObject(parent) {
}

void WindowController::startSystemMove(QWindow* window) {
    if (!window) return;
#ifdef Q_OS_WIN
    // 原生标题栏拖动（非最大化状态下使用，含 Aero 吸附）。
    ReleaseCapture();
    SendMessage(reinterpret_cast<HWND>(window->winId()), WM_NCLBUTTONDOWN, HTCAPTION, 0);
#else
    window->startSystemMove();
#endif
}

void WindowController::startSystemResize(QWindow* window, int edges) {
    // edges 为 Qt::Edges 的位组合（Left=1 / Top=2 / Right=4 / Bottom=8）
    if (window) window->startSystemResize(static_cast<Qt::Edges>(edges));
}

void WindowController::minimize(QWindow* window) {
    if (window) window->showMinimized();
}

bool WindowController::isMaximized(QWindow* window) const {
    return window && m_normalGeometries.contains(window);
}

void WindowController::toggleMaximize(QWindow* window) {
    if (!window) return;

    if (isMaximized(window)) {
        // 还原：恢复最大化前的几何（含位置），并解除状态标记。
        const QRect normal = m_normalGeometries.take(window);
        if (normal.isValid())
            window->setGeometry(normal);
        else
            window->showNormal();
    } else {
        // 手动最大化：直接把无边框窗口铺满当前显示器工作区（排除任务栏）。
        // 不用 showMaximized()——它在 Windows 无边框窗口上会被系统按保留的
        // 不可见标题栏高度做偏移，导致窗口下移、底部状态栏被挤出屏幕。
        QScreen* screen = window->screen() ? window->screen() : QGuiApplication::primaryScreen();
        if (!screen) return;
        m_normalGeometries.insert(window, window->geometry());
        window->setGeometry(screen->availableGeometry());
    }

    applyWindowCorners(window);
}

void WindowController::restoreUnderCursor(QWindow* window, qreal grabRatioX, int grabLocalY) {
    if (!window) return;
    if (isMaximized(window)) {
        const QRect normal = m_normalGeometries.take(window);
        if (normal.isValid())
            window->setGeometry(normal);
        else
            window->showNormal();
        applyWindowCorners(window);
    }
    followCursor(window, grabRatioX, grabLocalY);
}

void WindowController::followCursor(QWindow* window, qreal grabRatioX, int grabLocalY) {
    if (!window) return;
    // 用恢复后的窗口宽度计算横向抓取偏移，使标题栏上抓取点始终落在鼠标下方
    const int w = window->width() > 0 ? window->width() : 800;
    const int offsetX = int(grabRatioX * w);
    const QPoint cursor = QCursor::pos();
    window->setPosition(cursor.x() - offsetX, cursor.y() - grabLocalY);
}

void WindowController::close(QWindow* window) {
    if (window) window->close();
}

void WindowController::applyWindowCorners(QWindow* window) {
    if (!window) return;
#ifdef Q_OS_WIN
    // Windows 11（build 22000+）DWM 圆角；最大化/全屏时不圆角。
    // Win10 及更早没有该属性，DwmSetWindowAttribute 返回错误，忽略即可（本身无圆角）。
#ifndef DWMWA_WINDOW_CORNER_PREFERENCE
#define DWMWA_WINDOW_CORNER_PREFERENCE 33
#endif
#ifndef DWMWCP_ROUND
#define DWMWCP_ROUND 2
#endif
#ifndef DWMWCP_DONOTROUND
#define DWMWCP_DONOTROUND 1
#endif
    const auto hwnd = reinterpret_cast<HWND>(window->winId());
    const bool maximized = isMaximized(window) || window->visibility() == QWindow::FullScreen;
    const int pref = maximized ? DWMWCP_DONOTROUND : DWMWCP_ROUND;
    DwmSetWindowAttribute(hwnd, DWMWA_WINDOW_CORNER_PREFERENCE, &pref, sizeof(pref));
#else
    Q_UNUSED(window);
#endif
}
