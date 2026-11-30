# 仿真内核(Sim)—— Qt-free / 无 OCCT;扫掠体距离场在 CAMX_WITH_OPENVDB=ON 时链接 OpenVDB(论文 §4.3.1),另可选 OpenGL
add_library(camx_sim STATIC
    sim_types.h
    octree_node.h
    tri_dexel.h
    tri_dexel.cpp
    instruction.h
    distance_field.h
    distance_field.cpp
    dexel.h
    dexel.cpp
    octree_stock.h
    octree_stock.cpp
    sim_data_model.h
    sim_data_model.cpp
    stl_reader.h
    stl_reader.cpp
    tool_profile.h
    tool_profile.cpp
    rotary.h
    tool_sdf.h
    tool_sdf.cpp
    bvh.h
    bvh.cpp
    sweep.h
    sweep.cpp
    sdf_grid.h
    sdf_grid.cpp
    marching_cubes.h
    marching_cubes.cpp
    mesh_lod.h
    mesh_lod.cpp
    quad_pillar.h
    quad_pillar.cpp
    static_subdivide.h
    static_subdivide.cpp
    simulation.h
    simulation.cpp
    dexel_boolean.h
    dexel_boolean.cpp
    tri_dexel_sweep.h
    tri_dexel_sweep.cpp
    generatrix_correct.h
    generatrix_correct.cpp
    gpu/sweep_shaders.h
    gpu/sweep_gpu.h
    gpu/sweep_gpu.cpp
    gpu/sdf_compute_shader.h
    gpu/sdf_compute.h
    gpu/sdf_compute.cpp
    gpu/generatrix_shaders.h
    gpu/generatrix_gpu.h
    gpu/generatrix_gpu.cpp
    gpu/swept_refine_shaders.h
    gpu/swept_refine.h
    gpu/swept_refine.cpp
    gpu/marching_cubes_shader.h
    gpu/mc_compute.h
    gpu/mc_compute.cpp
    gpu/swept_build_shader.h
    gpu/swept_build.h
    gpu/swept_build.cpp
)

# 遵循 src/ 根目录 include 约定:src/ 内部 #include "Sim/xxx.h"
target_include_directories(camx_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)

# M1.3:VDB 工件模型(论文 3.3.2.2)—— 仅 CAMX_WITH_OPENVDB=ON 时编译并链接 OpenVDB。
# CAMX_HAS_OPENVDB 通过 PUBLIC 定义传播到 camx_gui / 测试,用于条件编译 SimDataModel 的 VDB 槽位。
if(CAMX_WITH_OPENVDB)
    target_sources(camx_sim PRIVATE
        vdb_library.h
        vdb_model.h
        vdb_model.cpp
        vdb_sweep.h
        vdb_sweep.cpp
    )
    target_link_libraries(camx_sim PUBLIC OpenVDB::openvdb)
    target_compile_definitions(camx_sim PUBLIC CAMX_HAS_OPENVDB)
endif()

# 源文件为 UTF-8(含中文注释),MSVC 默认按系统代码页读取会误解析;强制 UTF-8。
# /bigobj:OpenVDB 头文件体积大,单个 .obj 节数超出默认限制(C1128);PUBLIC 传播给含 VDB 头的消费者。
if(MSVC)
    target_compile_options(camx_sim PUBLIC /utf-8 /bigobj)
endif()

# P7:可选 OpenMP 并行(检测失败则退化为单线程,不影响构建)。
# MSVC 下 /openmp 与 Debug 默认的 /RTC1(含 /RTCs 栈帧运行时检查)不兼容,会产生
# 「Stack around the variable … was corrupted」误报,并在无头测试中弹出模态 MessageBox
# 挂起。已定位:simulation.cpp 的 simulate() 自身并不用 omp,却因 target 级 /openmp
# 与 /RTC1 冲突而在返回时被 _RTC_CheckStackVars 误报。因此 /openmp 只施加于真正使用
# #pragma omp 的源文件(octree_stock/vdb_sweep/static_subdivide/sdf_grid),而非整个
# target——不使用 OpenMP 的文件保持纯 /RTC1、不带 /openmp,从而杜绝误报。vcomp 运行库
# 由 /openmp 自动链接(MSVC 的 /openmp 隐含链接 OpenMP 运行库,无需显式 link)。
find_package(OpenMP COMPONENTS CXX QUIET)
if(TARGET OpenMP::OpenMP_CXX)
    set(_camx_omp_sources
        octree_stock.cpp
        static_subdivide.cpp
        sdf_grid.cpp
    )
    if(CAMX_WITH_OPENVDB)
        list(APPEND _camx_omp_sources vdb_sweep.cpp)
    endif()
    set_property(SOURCE ${_camx_omp_sources} APPEND PROPERTY COMPILE_OPTIONS "/openmp")
endif()

# GPU 精确距离场后端(论文 §3.3.2.1 计算着色器):Windows 经隐藏窗口 + WGL 无头上下文 +
# wglGetProcAddress 加载 GL 4.3 核心函数;无 GL 上下文时优雅回退 CPU BVH(Qt-free)。
# 仅链接系统 OpenGL 1.1(opengl32)+ 窗口/设备上下文(user32/gdi32),不引入 Qt。
if(WIN32)
    target_link_libraries(camx_sim PUBLIC opengl32 user32 gdi32)
endif()
