# WebView 模块单元测试（需要 Qt Core/Network 与 camx_webview）。

add_executable(test_web_server test_web_server.cpp)
target_link_libraries(test_web_server PRIVATE camx_webview Qt6::Core Qt6::Network)
add_test(NAME web.server COMMAND test_web_server)

add_executable(test_web_encoder test_web_encoder.cpp)
target_link_libraries(test_web_encoder PRIVATE camx_webview Qt6::Core Qt6::Network)
add_test(NAME web.encoder COMMAND test_web_encoder)

add_executable(test_web_bridge test_web_bridge.cpp)
target_link_libraries(test_web_bridge PRIVATE camx_webview Qt6::Core Qt6::Network)
add_test(NAME web.bridge COMMAND test_web_bridge)
