#include <QGuiApplication>
#include <QFont>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QtQml>

#include "Gui/NcParserBridge.h"
#include "Gui/SystemTheme.h"
#include "Gui/ToolLibraryController.h"
#include "Gui/WindowController.h"

#ifdef CAMX_HAS_OCCT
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

#ifdef CAMX_HAS_OCCT
    // OCCT AIS 视口（QQuickFramebufferObject）
    qmlRegisterType<GraphicsViewport>("CAMX.Graphics", 1, 0, "GraphicsViewport");
    // 五轴 S 件加工仿真控制器（每窗口一个）
    qmlRegisterType<SimulationController>("CAMX.Simulation", 1, 0, "SimulationController");
    // 机床仿真控制器（机床部件运动学 + NC/位姿流轨迹回放）
    qmlRegisterType<MachineSimulationController>("CAMX.Simulation", 1, 0,
                                                 "MachineSimulationController");
    // 浏览器 WebGL2 3D 视口数据桥（WebView 模块）
    qmlRegisterType<WebBridge>("CAMX.WebView", 1, 0, "WebBridge");
#endif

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

    return app.exec();
}
