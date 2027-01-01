# NC 解析模块单元测试(轻量断言,无外部测试框架)。

add_executable(test_nc_parser
    test_nc_parser.cpp
)
target_link_libraries(test_nc_parser PRIVATE camx_nc)
target_compile_definitions(test_nc_parser PRIVATE
    CAMX_NC_DOC_PATH="${CMAKE_SOURCE_DIR}/docs/C2_Rough_1.h")

add_executable(test_nc_adapter
    test_nc_adapter.cpp
)
target_link_libraries(test_nc_adapter PRIVATE camx_sim camx_nc)
target_compile_definitions(test_nc_adapter PRIVATE
    CAMX_NC_DOC_PATH="${CMAKE_SOURCE_DIR}/docs/C2_Rough_1.h")

