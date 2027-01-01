set(GUI_HEADERS
    WindowController.h
    SystemTheme.h
    ToolLibraryController.h
    AgentController.h
    NcParserBridge.h
)

set(GUI_SOURCES
    WindowController.cpp
    SystemTheme.cpp
    ToolLibraryController.cpp
    AgentController.cpp
    NcParserBridge.cpp
)

# OCCT AIS 视口（QQuickFramebufferObject 承载）+ CAM Qt 桥（CamSession → QML）
if(CAMX_WITH_OCCT)
    list(APPEND GUI_HEADERS qtopengl_utils.h GraphicsViewport.h CamController.h SimulationController.h MachineSimulationController.h CamSimBridge.h)
    list(APPEND GUI_SOURCES qtopengl_utils.cpp GraphicsViewport.cpp CamController.cpp SimulationController.cpp MachineSimulationController.cpp CamSimBridge.cpp)
    list(APPEND GUI_HEADERS qtopengl_utils.h GraphicsViewport.h ViewportFeed.h SimulationController.h SimulationPlayback.h TriDexelPlayback.h MachineSimulationController.h)
    list(APPEND GUI_SOURCES qtopengl_utils.cpp GraphicsViewport.cpp SimulationController.cpp MachineSimulationController.cpp)
endif()

add_library(camx_gui STATIC ${GUI_SOURCES} ${GUI_HEADERS} qml.qrc)

# 头文件以 src/ 为根，故用 "Gui/xxx.h" 形式 include
target_include_directories(camx_gui PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)

target_link_libraries(camx_gui PUBLIC
    Qt6::Quick
    Qt6::QuickControls2
    Qt6::QuickLayouts
    Qt6::OpenGL
    Qt6::QuickDialogs2
    camx_toollib
    camx_nc
)

# 源码 / 注释为 UTF-8（含中文）；显式 /utf-8，避免 GBK 代码页破坏词法。
if(MSVC)
    target_compile_options(camx_gui PUBLIC /utf-8)
endif()

# OCCT 渲染（camx_graphics 的 PUBLIC 依赖会透传 OCCT include/lib 与链接库）
if(CAMX_WITH_OCCT)
    # camx_sim：仿真内核（Qt-free）；GUI 只通过 SimulationController 调用。
    target_link_libraries(camx_gui PUBLIC camx_graphics camx_cam_geom camx_sim)
    # 供 main.cpp 条件编译（OCCT 视口注册 / platformSetup）
    target_compile_definitions(camx_gui PUBLIC CAMX_HAS_OCCT)
endif()

# DWM 圆角（Windows 11）
if(WIN32)
    target_link_libraries(camx_gui PUBLIC dwmapi)
endif()

# 库资源根目录（library/）：探头座模型（probe_head_lib/probe_head/*.stp）等运行时按此定位。
# M0 下库目录随源码树，用编译期绝对路径注入（正斜杠，Qt/OCCT 均可直接使用）。
target_compile_definitions(camx_gui PRIVATE
    CAMX_LIBRARY_DIR="${CMAKE_SOURCE_DIR}/library")
