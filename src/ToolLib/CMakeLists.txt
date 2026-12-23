# 刀具库内核（ToolLib）——纯 C++ 静态库，无 Qt / 无 OCCT 依赖。
# 领域模型 + 默认参数工厂 + 自带 JSON 编解码；GUI / MCP / headless 共用。
add_library(camx_toollib STATIC
    tool_library.cpp
    tool_library.h
)

# 头文件以 src/ 为根：include "ToolLib/tool_library.h"
target_include_directories(camx_toollib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)

# 源码 / 注释为 UTF-8（含中文注释与 ° 符号）；MSVC 需显式 /utf-8 否则 GBK 代码页会破坏词法。
if(MSVC)
    target_compile_options(camx_toollib PUBLIC /utf-8)
endif()
