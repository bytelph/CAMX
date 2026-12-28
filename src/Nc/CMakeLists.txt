# NC 解析模块(Qt-free / OCCT-free):方言接口、注册表与内置方言。
add_library(camx_nc STATIC
    nc_types.h
    nc_dialect.h
    nc_dialect.cpp
    standard_gcode_dialect.h
    standard_gcode_dialect.cpp
    heidenhain_dialect.h
    heidenhain_dialect.cpp
)

# 遵循 src/ 根目录 include 约定:src/ 内部 #include "Nc/xxx.h"
target_include_directories(camx_nc PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)

if(MSVC)
    target_compile_options(camx_nc PUBLIC /utf-8)
endif()
