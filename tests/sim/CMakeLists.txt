# 仿真内核单元测试(轻量断言,无外部测试框架)。

add_executable(test_sim_dexel_interval
    test_dexel_interval.cpp
)
target_link_libraries(test_sim_dexel_interval PRIVATE camx_sim)

add_executable(test_sim_tri_dexel_boolean
    test_tri_dexel_boolean.cpp
)
target_link_libraries(test_sim_tri_dexel_boolean PRIVATE camx_sim)

add_executable(test_sim_tool_profile
    test_tool_profile.cpp
)
target_link_libraries(test_sim_tool_profile PRIVATE camx_sim)

add_executable(test_sim_tool_mesh
    test_tool_mesh.cpp
)
target_link_libraries(test_sim_tool_mesh PRIVATE camx_sim)

add_executable(test_sim_tool_pose
    test_tool_pose.cpp
)
target_link_libraries(test_sim_tool_pose PRIVATE camx_sim)

add_executable(test_sim_sweep_depth_sampler
    test_sweep_depth_sampler.cpp
)
target_link_libraries(test_sim_sweep_depth_sampler PRIVATE camx_sim)

add_executable(test_sim_sweep_depth_multi_interval
    test_sweep_depth_multi_interval.cpp
)
target_link_libraries(test_sim_sweep_depth_multi_interval PRIVATE camx_sim)

add_executable(test_sim_sweep_gpu
    test_sweep_gpu.cpp
)
target_link_libraries(test_sim_sweep_gpu PRIVATE camx_sim)

add_executable(test_sim_analytic_surface
    test_analytic_surface.cpp
)
target_link_libraries(test_sim_analytic_surface PRIVATE camx_sim)

add_executable(test_sim_analytic_sweep_depth
    test_analytic_sweep_depth.cpp
)
target_link_libraries(test_sim_analytic_sweep_depth PRIVATE camx_sim)

add_executable(test_sim_sweep_gpu_corrected
    test_sweep_gpu_corrected.cpp
)
target_link_libraries(test_sim_sweep_gpu_corrected PRIVATE camx_sim)

add_executable(test_sim_surface_reconstruction
    test_surface_reconstruction.cpp
)
target_link_libraries(test_sim_surface_reconstruction PRIVATE camx_sim)

add_executable(test_sim_chunk_manager
    test_chunk_manager.cpp
)
target_link_libraries(test_sim_chunk_manager PRIVATE camx_sim)

add_executable(test_sim_chunk_renderer
    test_chunk_renderer.cpp
)
target_link_libraries(test_sim_chunk_renderer PRIVATE camx_sim)

add_executable(test_sim_mesh_lod
    test_mesh_lod.cpp
)
target_link_libraries(test_sim_mesh_lod PRIVATE camx_sim)

add_executable(test_sim_fbo_pool
    test_fbo_pool.cpp
)
target_link_libraries(test_sim_fbo_pool PRIVATE camx_sim)

add_executable(test_sim_sweep_async
    test_sweep_async.cpp
)
target_link_libraries(test_sim_sweep_async PRIVATE camx_sim)

add_executable(test_sim_sweep_interval_classifier
    test_sweep_interval_classifier.cpp
)
target_link_libraries(test_sim_sweep_interval_classifier PRIVATE camx_sim)

add_executable(test_sim_sweep_result_validation
    test_sweep_result_validation.cpp
)
target_link_libraries(test_sim_sweep_result_validation PRIVATE camx_sim)

if(MSVC)
    foreach(t
        test_sim_dexel_interval
        test_sim_tri_dexel_boolean
        test_sim_tool_profile
        test_sim_tool_mesh
        test_sim_tool_pose
        test_sim_sweep_depth_sampler
        test_sim_sweep_depth_multi_interval
        test_sim_sweep_gpu
        test_sim_analytic_surface
        test_sim_analytic_sweep_depth
        test_sim_sweep_gpu_corrected
        test_sim_surface_reconstruction
        test_sim_chunk_manager
        test_sim_chunk_renderer
        test_sim_mesh_lod
        test_sim_fbo_pool
        test_sim_sweep_async
        test_sim_sweep_interval_classifier
        test_sim_sweep_result_validation)
        target_compile_options(${t} PRIVATE /utf-8)
    endforeach()
endif()

add_test(NAME sim.dexel_interval COMMAND test_sim_dexel_interval)
add_test(NAME sim.tri_dexel_boolean COMMAND test_sim_tri_dexel_boolean)
add_test(NAME sim.tool_profile COMMAND test_sim_tool_profile)
add_test(NAME sim.tool_mesh COMMAND test_sim_tool_mesh)
add_test(NAME sim.tool_pose COMMAND test_sim_tool_pose)
add_test(NAME sim.sweep_depth_sampler COMMAND test_sim_sweep_depth_sampler)
add_test(NAME sim.sweep_depth_multi_interval COMMAND test_sim_sweep_depth_multi_interval)
add_test(NAME sim.sweep_gpu COMMAND test_sim_sweep_gpu)
add_test(NAME sim.analytic_surface COMMAND test_sim_analytic_surface)
add_test(NAME sim.analytic_sweep_depth COMMAND test_sim_analytic_sweep_depth)
add_test(NAME sim.sweep_gpu_corrected COMMAND test_sim_sweep_gpu_corrected)
add_test(NAME sim.surface_reconstruction COMMAND test_sim_surface_reconstruction)
add_test(NAME sim.chunk_manager COMMAND test_sim_chunk_manager)
add_test(NAME sim.chunk_renderer COMMAND test_sim_chunk_renderer)
add_test(NAME sim.mesh_lod COMMAND test_sim_mesh_lod)
add_test(NAME sim.fbo_pool COMMAND test_sim_fbo_pool)
add_test(NAME sim.sweep_async COMMAND test_sim_sweep_async)
add_test(NAME sim.sweep_interval_classifier
         COMMAND test_sim_sweep_interval_classifier)
add_test(NAME sim.sweep_result_validation
         COMMAND test_sim_sweep_result_validation)
