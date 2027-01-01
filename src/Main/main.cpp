#include <QGuiApplication>
#include <QFont>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QtQml>

// TEMP 诊断（复现「按滚轮框选放大崩溃」）：CAMX_STRESS_MIDDLE=1 时向视口注入中键框选事件。
#include <QDebug>
#include <QDir>
#include <functional>
#include <QMouseEvent>
#include <QQuickItem>
#include <QQuickWindow>
#include <QRandomGenerator>
#include <QTimer>
#include <QWheelEvent>

#include "Gui/AgentController.h"
#include "Gui/NcParserBridge.h"
#include "Gui/SystemTheme.h"
#include "Gui/ToolLibraryController.h"
#include "Gui/WindowController.h"

#ifdef CAMX_HAS_OCCT
#  include "Gui/CamController.h"
#  include "Gui/GraphicsViewport.h"
#  include "Gui/MachineSimulationController.h"
#  include "Gui/SimulationController.h"
#  include "Gui/qtopengl_utils.h"
#  include "WebView/web_bridge.h"
#endif

int main(int argc, char** argv) {
#ifdef CAMX_HAS_OCCT
    // 必须在 QGuiApplication 之前：
    //   * 强制桌面 OpenGL（OCCT TKOpenGl 不支持 ANGLE/GLES）
    //   * 开启 GL 上下文共享，并设置默认 QSurfaceFormat
    Mayo::QtOpenGlUtils::platformSetup(argc, argv);
#endif

    QGuiApplication app(argc, argv);
    app.setApplicationName("CAMX");
    app.setOrganizationName("CAMX");
    app.setApplicationVersion("0.1.0");

    // 全系字体：微软雅黑
    app.setFont(QFont(QStringLiteral("Microsoft YaHei")));

    // 无边框窗口控制桥（拖动 / 缩放 / 最小化 / 最大化 / 关闭）
    auto* windowController = new WindowController(&app);

    // 系统主题（浅色/深色）检测，暴露给 QML
    auto* systemTheme = new SystemTheme(&app);

    // 刀具库桥（全局刀具库读写，内核在 src/ToolLib）
    auto* toolLibrary = new ToolLibraryController(&app);

    // NC 解析桥（标准 G 代码 / 海德汉等，内核在 src/Nc）
    auto* ncParser = new NcParserBridge(&app);

    // 深色主题单例（QML 中以 Theme.xxx 访问）
    qmlRegisterSingletonType(QUrl(QStringLiteral("qrc:/qml/Theme.qml")),
                             "CAMX.Theme", 1, 0, "Theme");

    // 窗口管理器单例（QML 中以 WindowManager.openNewWindow() 再开一个文档窗口）
    qmlRegisterSingletonType(QUrl(QStringLiteral("qrc:/qml/WindowManager.qml")),
                             "CAMX.WindowManager", 1, 0, "WindowManager");

    // 消息通知管理器单例（QML 中以 NotificationManager.push(type, title, message) 弹出通知）
    qmlRegisterSingletonType(QUrl(QStringLiteral("qrc:/qml/NotificationManager.qml")),
                             "CAMX.NotificationManager", 1, 0, "NotificationManager");

    // UI 语言单例（简体中文 / 繁體中文 / English 切换）
    qmlRegisterSingletonType(QUrl(QStringLiteral("qrc:/qml/Lang.qml")),
                             "CAMX.Lang", 1, 0, "Lang");

#ifdef CAMX_HAS_OCCT
    // OCCT AIS 视口（QQuickFramebufferObject）
    qmlRegisterType<GraphicsViewport>("CAMX.Graphics", 1, 0, "GraphicsViewport");
    // CAM 控制器（每个文档窗口一个实例；内核为 src/Cam 的 CamSession）
    qmlRegisterType<CamController>("CAMX.Cam", 1, 0, "CamController");
    // 五轴 S 件加工仿真控制器（每窗口一个）
    qmlRegisterType<SimulationController>("CAMX.Simulation", 1, 0, "SimulationController");
    // 机床仿真控制器（机床部件运动学 + NC/位姿流轨迹回放）
    qmlRegisterType<MachineSimulationController>("CAMX.Simulation", 1, 0,
                                                 "MachineSimulationController");
    // 浏览器 WebGL2 3D 视口数据桥（WebView 模块）
    qmlRegisterType<WebBridge>("CAMX.WebView", 1, 0, "WebBridge");
#endif

    // Agent 聊天后端：每个聊天面板实例化一个（驱动本地 claude CLI，stream-json 双向）
    qmlRegisterType<AgentController>("CAMX.Agent", 1, 0, "AgentController");

    QQmlApplicationEngine engine;
    engine.rootContext()->setContextProperty("WindowController", windowController);
    engine.rootContext()->setContextProperty("SystemTheme", systemTheme);
    engine.rootContext()->setContextProperty("ToolLib", toolLibrary);
    engine.rootContext()->setContextProperty("NcParser", ncParser);
#ifdef CAMX_HAS_OCCT
    engine.rootContext()->setContextProperty("occAvailable", true);
#else
    engine.rootContext()->setContextProperty("occAvailable", false);
#endif

    // qml.qrc 位于 camx_gui 静态库中，需显式初始化资源
    Q_INIT_RESOURCE(qml);
#ifdef CAMX_HAS_OCCT
    // webviewer.qrc 位于 camx_webview 静态库中（浏览器 WebGL2 视口的静态资源）
    Q_INIT_RESOURCE(webviewer);
#endif

    const QUrl url(QStringLiteral("qrc:/qml/Main.qml"));
    QObject::connect(&engine, &QQmlApplicationEngine::objectCreated, &app,
                     [url](QObject* obj, const QUrl& objUrl) {
                         if (!obj && url == objUrl)
                             QCoreApplication::exit(-1);
                     },
                     Qt::QueuedConnection);
    engine.load(url);

#ifdef CAMX_HAS_OCCT
    // TEMP 诊断（复现「按滚轮框选放大崩溃」）：定位后删除。
    //   CAMX_STRESS_MIDDLE=1        —— 自动循环注入「中键按下 → 拖动 → 松开」框选放大事件；
    //   CAMX_STRESS_IMPORT=<dir>    —— 启动后把该目录下的模型文件批量导入第一个窗口（还原用户使用状态）。
    if (qEnvironmentVariableIsSet("CAMX_STRESS_MIDDLE")) {
        auto* stress = new QTimer(&app);
        stress->setInterval(16);
        auto* ctx = new QObject(&app);
        QObject::connect(stress, &QTimer::timeout, ctx, [&app]() {
            QQuickWindow* win = nullptr;
            for (QWindow* w : app.allWindows()) {
                if (auto* qw = qobject_cast<QQuickWindow*>(w); qw && qw->isVisible()) {
                    win = qw;
                    break;
                }
            }
            if (!win)
                return;

            static int phase = 0;
            static int freeWheel = 0;
            static QPointF p0, p1;
            const QSizeF sz = win->size();
            const QPointF center(sz.width() * 0.55, sz.height() * 0.55);
            const auto rnd = [](double a, double b) {
                return a + (b - a) * QRandomGenerator::global()->generateDouble();
            };
            switch (phase) {
            case 0:
                p0 = center + QPointF(rnd(-160.0, 160.0), rnd(-120.0, 120.0));
                p1 = p0 + QPointF(rnd(-280.0, 280.0), rnd(-220.0, 220.0));
                {
                    QMouseEvent ev(QEvent::MouseButtonPress, p0, win->mapToGlobal(p0),
                                   Qt::MiddleButton, Qt::MiddleButton, Qt::NoModifier);
                    QCoreApplication::sendEvent(win, &ev);
                }
                phase = 1;
                break;
            case 1:
            case 2:
            case 3:
            case 4: {
                const double t = phase / 4.0;
                const QPointF p = p0 + (p1 - p0) * t;
                QMouseEvent ev(QEvent::MouseMove, p, win->mapToGlobal(p),
                               Qt::NoButton, Qt::MiddleButton, Qt::NoModifier);
                QCoreApplication::sendEvent(win, &ev);
                ++phase;
                break;
            }
            default: {
                QMouseEvent ev(QEvent::MouseButtonRelease, p1, win->mapToGlobal(p1),
                               Qt::MiddleButton, Qt::NoButton, Qt::NoModifier);
                QCoreApplication::sendEvent(win, &ev);
                phase = 0;
                if ((++freeWheel % 8) == 0) {   // 偶尔混入滚轮缩放
                    QWheelEvent wev(center, win->mapToGlobal(center), QPoint(), QPoint(0, 120),
                                    Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
                    QCoreApplication::sendEvent(win, &wev);
                }
                break;
            }
            }
        });
        stress->start();
    }

    const QString importDir = qEnvironmentVariable("CAMX_STRESS_IMPORT");
    if (!importDir.isEmpty()) {
        auto* importTimer = new QTimer(&app);
        importTimer->setSingleShot(true);
        importTimer->setInterval(1500);
        auto* ctx = new QObject(&app);
        QObject::connect(importTimer, &QTimer::timeout, ctx, [&app, importDir]() {
            QQuickWindow* win = nullptr;
            for (QWindow* w : app.allWindows()) {
                if (auto* qw = qobject_cast<QQuickWindow*>(w); qw && qw->isVisible()) {
                    win = qw;
                    break;
                }
            }
            qDebug("CAMX_STRESS_IMPORT: win=%p class=%s content=%p", static_cast<void*>(win),
                   win ? win->metaObject()->className() : "-",
                   win ? static_cast<void*>(win->contentItem()) : nullptr);
            if (!win)
                return;
            {
                static int dumped = 0;
                if (dumped < 60) {
                    std::function<void(QQuickItem*, int)> dump = [&](QQuickItem* item, int depth) {
                        if (!item || dumped >= 60)
                            return;
                        const QByteArray pad(depth * 2, ' ');
                        qDebug("CAMX_STRESS_IMPORT: %s%s", pad.constData(), item->metaObject()->className());
                        ++dumped;
                        for (QQuickItem* child : item->childItems())
                            dump(child, depth + 1);
                    };
                    dump(win->contentItem(), 0);
                }
            }
            QQuickItem* viewport = nullptr;
            QQuickItem* forwarder = nullptr;
            int total = 0;
            std::function<void(QQuickItem*)> scan = [&](QQuickItem* item) {
                if (!item)
                    return;
                ++total;
                const QByteArray cls = item->metaObject()->className();
                const bool hasImport = item->metaObject()->indexOfMethod("importFile(QUrl)") >= 0
                                    || item->metaObject()->indexOfMethod("importFile(QVariant)") >= 0;
                if (cls.contains("Viewport") || hasImport)
                    qDebug("CAMX_STRESS_IMPORT: cand %p %s import=%d", static_cast<void*>(item),
                           cls.constData(), int(hasImport));
                if (!viewport && cls.contains("GraphicsViewport"))
                    viewport = item;
                if (!forwarder && hasImport)
                    forwarder = item;
                for (QQuickItem* child : item->childItems())
                    scan(child);
            };
            scan(win->contentItem());
            qDebug("CAMX_STRESS_IMPORT: total=%d viewport=%p forwarder=%p", total,
                   static_cast<void*>(viewport), static_cast<void*>(forwarder));
            if (!viewport)
                viewport = forwarder;
            if (!viewport)
                return;
            QDir dir(importDir);
            qDebug("CAMX_STRESS_IMPORT: dir exists=%d", int(dir.exists()));
            const QStringList files = dir.entryList(
                { "*.stl", "*.STL", "*.step", "*.stp", "*.iges", "*.igs", "*.brep", "*.obj", "*.ply" },
                QDir::Files, QDir::Name);
            qDebug("CAMX_STRESS_IMPORT: files=%d", int(files.size()));
            for (int i = 0; i < files.size() && i < 12; ++i) {
                const QUrl fileUrl = QUrl::fromLocalFile(dir.filePath(files.at(i)));
                const bool ok = QMetaObject::invokeMethod(viewport, "importFile",
                                                          Q_ARG(QVariant, QVariant::fromValue(fileUrl)));
                qDebug("CAMX_STRESS_IMPORT: invoke #%d ok=%d", i, int(ok));
            }

            // 持续导入：每 3 秒重复导入一个文件，制造「导入气泡连续到期 + 中键框选动画持续运行」的组合场景
            if (files.isEmpty())
                return;
            auto* loop = new QTimer(&app);
            loop->setInterval(3000);
            auto* loopCtx = new QObject(&app);
            QObject::connect(loop, &QTimer::timeout, loopCtx, [viewport, dir, files]() {
                static int k = 0;
                const QString name = files.at(k++ % files.size());
                QMetaObject::invokeMethod(viewport, "importFile",
                                          Q_ARG(QVariant, QVariant::fromValue(
                                              QUrl::fromLocalFile(dir.filePath(name)))));
            });
            loop->start();
        });
        importTimer->start();
    }
#endif

    return app.exec();
}
