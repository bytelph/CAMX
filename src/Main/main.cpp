#include <QGuiApplication>
#include <QFont>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QtQml>

#include "Gui/SystemTheme.h"
#include "Gui/WindowController.h"

#ifdef CAMX_HAS_OCCT
#  include "Gui/GraphicsViewport.h"
#  include "Gui/SimulationController.h"
#  include "Gui/qtopengl_utils.h"
#  include <QTimer>
#  include <QWindow>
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

    // 深色主题单例（QML 中以 Theme.xxx 访问）
    qmlRegisterSingletonType(QUrl(QStringLiteral("qrc:/qml/Theme.qml")),
                             "CAMX.Theme", 1, 0, "Theme");

    // 窗口管理器单例（QML 中以 WindowManager.openNewWindow() 再开一个文档窗口）
    qmlRegisterSingletonType(QUrl(QStringLiteral("qrc:/qml/WindowManager.qml")),
                             "CAMX.WindowManager", 1, 0, "WindowManager");

    // 消息通知管理器单例（QML 中以 NotificationManager.push(type, title, message) 弹出通知）
    qmlRegisterSingletonType(QUrl(QStringLiteral("qrc:/qml/NotificationManager.qml")),
                             "CAMX.NotificationManager", 1, 0, "NotificationManager");

#ifdef CAMX_HAS_OCCT
    // OCCT AIS 视口（QQuickFramebufferObject）
    qmlRegisterType<GraphicsViewport>("CAMX.Graphics", 1, 0, "GraphicsViewport");
    // 仿真控制器（D4 视口切削动画：播放/暂停/单步/重置）
    qmlRegisterType<SimulationController>("CAMX.Simulation", 1, 0, "SimulationController");
#endif

    QQmlApplicationEngine engine;
    engine.rootContext()->setContextProperty("WindowController", windowController);
    engine.rootContext()->setContextProperty("SystemTheme", systemTheme);
#ifdef CAMX_HAS_OCCT
    engine.rootContext()->setContextProperty("occAvailable", true);
#else
    engine.rootContext()->setContextProperty("occAvailable", false);
#endif

    // qml.qrc 位于 camx_gui 静态库中，需显式初始化资源
    Q_INIT_RESOURCE(qml);

    const QUrl url(QStringLiteral("qrc:/qml/Main.qml"));
    QObject::connect(&engine, &QQmlApplicationEngine::objectCreated, &app,
                     [url](QObject* obj, const QUrl& objUrl) {
                         if (!obj && url == objUrl)
                             QCoreApplication::exit(-1);
                     },
                     Qt::QueuedConnection);
    engine.load(url);

#ifdef CAMX_HAS_OCCT
    // --demo-s:启动后自动运行 S 件案例(测试/演示钩子)。等窗口与 GL 视口就绪后触发
    // setupS + play,便于无交互地跑通「布尔 + 重建」并截图核对 S 形槽。正常启动不加此参数。
    if (QCoreApplication::arguments().contains(QStringLiteral("--demo-s"))) {
        QTimer::singleShot(1500, &app, []() {
            // 主文档窗口由 Main.qml 的 WindowManager.openNewWindow() 动态创建(非 engine
            // 根对象),SimulationController 是 ApplicationWindow 的子对象,故遍历顶层窗口查找。
            for (QWindow* w : QGuiApplication::topLevelWindows()) {
                if (auto* ctrl = w->findChild<SimulationController*>()) {
                    ctrl->setupS();
                    ctrl->play();
                    break;
                }
            }
        });
    }
#endif

    return app.exec();
}
