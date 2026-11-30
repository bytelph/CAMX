add_executable(test_sim_octree
    test_octree_sdf.cpp
)
target_link_libraries(test_sim_octree PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_octree PRIVATE /utf-8)
endif()

add_test(NAME sim.octree_sdf COMMAND test_sim_octree)

add_executable(test_sim_tool
    test_tool_sdf.cpp
)
target_link_libraries(test_sim_tool PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_tool PRIVATE /utf-8)
endif()

add_test(NAME sim.tool_sdf COMMAND test_sim_tool)

add_executable(test_sim_sweep
    test_sweep_boolean.cpp
)
target_link_libraries(test_sim_sweep PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_sweep PRIVATE /utf-8)
endif()

add_test(NAME sim.sweep_boolean COMMAND test_sim_sweep)

add_executable(test_sim_mc
    test_marching_cubes.cpp
)
target_link_libraries(test_sim_mc PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_mc PRIVATE /utf-8)
endif()

add_test(NAME sim.marching_cubes COMMAND test_sim_mc)

add_executable(test_sim_quad_pillar
    test_quad_pillar.cpp
)
target_link_libraries(test_sim_quad_pillar PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_quad_pillar PRIVATE /utf-8)
endif()

add_test(NAME sim.quad_pillar COMMAND test_sim_quad_pillar)

add_executable(test_sim_simulate
    test_simulation.cpp
)
target_link_libraries(test_sim_simulate PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_simulate PRIVATE /utf-8)
endif()

add_test(NAME sim.simulation COMMAND test_sim_simulate)

add_executable(test_sim_subdivide
    test_static_subdivide.cpp
)
target_link_libraries(test_sim_subdivide PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_subdivide PRIVATE /utf-8)
endif()

add_test(NAME sim.static_subdivide COMMAND test_sim_subdivide)

add_executable(test_sim_subdiv_dedup
    test_static_subdivide_dedup.cpp
)
target_link_libraries(test_sim_subdiv_dedup PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_subdiv_dedup PRIVATE /utf-8)
endif()

add_test(NAME sim.subdiv_dedup COMMAND test_sim_subdiv_dedup)

add_executable(test_sim_culling
    test_culling.cpp
)
target_link_libraries(test_sim_culling PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_culling PRIVATE /utf-8)
endif()

add_test(NAME sim.culling COMMAND test_sim_culling)

add_executable(test_sim_bvh
    test_bvh.cpp
)
target_link_libraries(test_sim_bvh PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_bvh PRIVATE /utf-8)
endif()

add_test(NAME sim.bvh COMMAND test_sim_bvh)

add_executable(test_sim_octree_boolean
    test_octree_boolean.cpp
)
target_link_libraries(test_sim_octree_boolean PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_octree_boolean PRIVATE /utf-8)
endif()

add_test(NAME sim.octree_boolean COMMAND test_sim_octree_boolean)

add_executable(test_sim_incremental_surface
    test_incremental_surface.cpp
)
target_link_libraries(test_sim_incremental_surface PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_incremental_surface PRIVATE /utf-8)
endif()

add_test(NAME sim.incremental_surface COMMAND test_sim_incremental_surface)

add_executable(test_sim_mesh_lod
    test_mesh_lod.cpp
)
target_link_libraries(test_sim_mesh_lod PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_mesh_lod PRIVATE /utf-8)
endif()

add_test(NAME sim.mesh_lod COMMAND test_sim_mesh_lod)

add_executable(test_sim_octree_move
    test_octree_move.cpp
)
target_link_libraries(test_sim_octree_move PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_octree_move PRIVATE /utf-8)
endif()

add_test(NAME sim.octree_move COMMAND test_sim_octree_move)

add_executable(test_sim_extrema
    test_sweep_extrema.cpp
)
target_link_libraries(test_sim_extrema PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_extrema PRIVATE /utf-8)
endif()

add_test(NAME sim.sweep_extrema COMMAND test_sim_extrema)

add_executable(test_sim_sweep5
    test_sweep_5axis.cpp
)
target_link_libraries(test_sim_sweep5 PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_sweep5 PRIVATE /utf-8)
endif()

add_test(NAME sim.sweep5 COMMAND test_sim_sweep5)

add_executable(test_sim_rotary_arc
    test_rotary_arc.cpp
)
target_link_libraries(test_sim_rotary_arc PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_rotary_arc PRIVATE /utf-8)
endif()

add_test(NAME sim.rotary_arc COMMAND test_sim_rotary_arc)

add_executable(test_sim_paper_case
    bench_paper_case.cpp
)
target_link_libraries(test_sim_paper_case PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_paper_case PRIVATE /utf-8)
endif()

add_test(NAME sim.paper_case COMMAND test_sim_paper_case)

add_executable(test_sim_data_model
    test_data_model.cpp
)
target_link_libraries(test_sim_data_model PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_data_model PRIVATE /utf-8)
endif()

add_test(NAME sim.data_model COMMAND test_sim_data_model)

add_executable(test_sim_thesis_case
    bench_thesis.cpp
)
target_link_libraries(test_sim_thesis_case PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_thesis_case PRIVATE /utf-8)
endif()

add_test(NAME sim.thesis_case COMMAND test_sim_thesis_case)

add_executable(test_sim_gpu_sdf
    test_gpu_sdf.cpp
)
target_link_libraries(test_sim_gpu_sdf PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_gpu_sdf PRIVATE /utf-8)
endif()

add_test(NAME sim.gpu_sdf COMMAND test_sim_gpu_sdf)

add_executable(test_sim_sweep_gpu
    test_sweep_gpu.cpp
)
target_link_libraries(test_sim_sweep_gpu PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_sweep_gpu PRIVATE /utf-8)
endif()

add_test(NAME sim.sweep_gpu COMMAND test_sim_sweep_gpu)

add_executable(test_sim_dexel_boolean
    test_dexel_boolean.cpp
)
target_link_libraries(test_sim_dexel_boolean PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_dexel_boolean PRIVATE /utf-8)
endif()

add_test(NAME sim.dexel_boolean COMMAND test_sim_dexel_boolean)

add_executable(test_sim_tri_dexel_sweep
    test_tri_dexel_sweep.cpp
)
target_link_libraries(test_sim_tri_dexel_sweep PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_tri_dexel_sweep PRIVATE /utf-8)
endif()

add_test(NAME sim.tri_dexel_sweep COMMAND test_sim_tri_dexel_sweep)

add_executable(test_sim_generatrix_correct
    test_generatrix_correct.cpp
)
target_link_libraries(test_sim_generatrix_correct PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_generatrix_correct PRIVATE /utf-8)
endif()

add_test(NAME sim.generatrix_correct COMMAND test_sim_generatrix_correct)

add_executable(test_sim_generatrix_gpu
    test_generatrix_gpu.cpp
)
target_link_libraries(test_sim_generatrix_gpu PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_generatrix_gpu PRIVATE /utf-8)
endif()

add_test(NAME sim.generatrix_gpu COMMAND test_sim_generatrix_gpu)

add_executable(test_sim_gpu_mc
    test_gpu_mc.cpp
)
target_link_libraries(test_sim_gpu_mc PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_gpu_mc PRIVATE /utf-8)
endif()

add_test(NAME sim.gpu_mc COMMAND test_sim_gpu_mc)

add_executable(test_sim_swept_build_gpu
    test_swept_build_gpu.cpp
)
target_link_libraries(test_sim_swept_build_gpu PRIVATE camx_sim)

if(MSVC)
    target_compile_options(test_sim_swept_build_gpu PRIVATE /utf-8)
endif()

add_test(NAME sim.swept_build_gpu COMMAND test_sim_swept_build_gpu)

if(CAMX_WITH_OPENVDB)
    add_executable(test_sim_vdb
        test_vdb_model.cpp
    )
    target_link_libraries(test_sim_vdb PRIVATE camx_sim)

    if(MSVC)
        target_compile_options(test_sim_vdb PRIVATE /utf-8)
    endif()

    add_test(NAME sim.vdb COMMAND test_sim_vdb)

    add_executable(test_sim_vdb_sweep
        test_vdb_sweep.cpp
    )
    target_link_libraries(test_sim_vdb_sweep PRIVATE camx_sim)

    if(MSVC)
        target_compile_options(test_sim_vdb_sweep PRIVATE /utf-8)
    endif()

    add_test(NAME sim.vdb_sweep COMMAND test_sim_vdb_sweep)

    add_executable(test_sim_vdb_subdivide
        test_vdb_subdivide.cpp
    )
    target_link_libraries(test_sim_vdb_subdivide PRIVATE camx_sim)

    if(MSVC)
        target_compile_options(test_sim_vdb_subdivide PRIVATE /utf-8)
    endif()

    add_test(NAME sim.vdb_subdivide COMMAND test_sim_vdb_subdivide)
endif()
