# 单元测试目录(轻量断言,无外部测试框架)。
add_subdirectory(nc)
add_subdirectory(sim)
add_subdirectory(cam)
if(CAMX_WITH_OCCT)
    add_subdirectory(web)
endif()
