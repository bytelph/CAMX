# CAM 单元/集成测试（轻量断言，无外部框架）。

add_executable(test_cam_core
    test_cam_core.cpp
)
target_link_libraries(test_cam_core PRIVATE camx_cam_core)
add_test(NAME cam.core COMMAND test_cam_core)

add_executable(test_cam_apt
    test_cam_apt.cpp
)
target_link_libraries(test_cam_apt PRIVATE camx_cam_core)
target_compile_definitions(test_cam_apt PRIVATE CAMX_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME cam.apt COMMAND test_cam_apt)

if(CAMX_WITH_OCCT)
    add_executable(test_cam_geometry
        test_cam_geometry.cpp
    )
    target_link_libraries(test_cam_geometry PRIVATE camx_cam_geom camx_cam_core)
    add_test(NAME cam.geometry COMMAND test_cam_geometry)
endif()

if(MSVC)
    target_compile_options(test_cam_core PRIVATE /utf-8)
    target_compile_options(test_cam_apt PRIVATE /utf-8)
    if(TARGET test_cam_geometry)
        target_compile_options(test_cam_geometry PRIVATE /utf-8)
    endif()
endif()
