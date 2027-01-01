# 浏览器 WebGL2 3D 视口服务端（HTTP 静态资源 + WebSocket 数据桥）。
# 依赖 Qt Core/Network 与 OCCT 构建下的 camx_gui（GraphicsViewport / 仿真控制器）。
add_library(camx_webview STATIC
    web_server.h
    web_server.cpp
    web_protocol.h
    web_protocol.cpp
    web_encoder.h
    web_encoder.cpp
    web_bridge.h
    web_bridge.cpp
    webviewer.qrc
)

target_include_directories(camx_webview PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)

target_link_libraries(camx_webview PUBLIC
    Qt6::Core
    Qt6::Network
    camx_gui
    camx_sim
)

if(MSVC)
    target_compile_options(camx_webview PUBLIC /utf-8)
endif()
