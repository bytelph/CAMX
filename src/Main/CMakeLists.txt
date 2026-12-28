add_executable(CAMX main.cpp)
target_link_libraries(CAMX PRIVATE camx_gui)
if(TARGET camx_webview)
    target_link_libraries(CAMX PRIVATE camx_webview)
endif()

# Windows GUI 程序（不弹控制台）
set_target_properties(CAMX PROPERTIES WIN32_EXECUTABLE TRUE)
