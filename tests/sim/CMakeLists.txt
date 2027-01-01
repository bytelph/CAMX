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

add_executable(test_sim_adaptive_interpolation
    test_adaptive_interpolation.cpp
)
target_link_libraries(test_sim_adaptive_interpolation PRIVATE camx_sim)

add_executable(test_sim_gpu_adapter
    test_gpu_adapter.cpp
)
target_link_libraries(test_sim_gpu_adapter PRIVATE camx_sim)

add_executable(test_sim_sweep_depth_sampler
    test_sweep_depth_sampler.cpp
)
target_link_libraries(test_sim_sweep_depth_sampler PRIVATE camx_sim)

add_executable(test_sim_sweep_depth_sampler_parallel
    test_sweep_depth_sampler_parallel.cpp
)
target_link_libraries(test_sim_sweep_depth_sampler_parallel PRIVATE camx_sim)

add_executable(test_sim_sweep_mask
    test_sweep_mask.cpp
)
target_link_libraries(test_sim_sweep_mask PRIVATE camx_sim)

add_executable(test_sim_batch_sweep_processor
    test_batch_sweep_processor.cpp
)
target_link_libraries(test_sim_batch_sweep_processor PRIVATE camx_sim)

add_executable(test_sim_segment_rebuild_pipeline
    test_segment_rebuild_pipeline.cpp
)
target_link_libraries(test_sim_segment_rebuild_pipeline PRIVATE camx_sim)

add_executable(test_sim_chunk_page_builder
    test_chunk_page_builder.cpp
)
target_link_libraries(test_sim_chunk_page_builder PRIVATE camx_sim)

add_executable(test_sim_stock_display_mesh
    test_stock_display_mesh.cpp
)
target_link_libraries(test_sim_stock_display_mesh PRIVATE camx_sim)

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

add_executable(test_sim_cap_matching
    test_cap_matching.cpp
)
target_link_libraries(test_sim_cap_matching PRIVATE camx_sim)

add_executable(test_sim_unified_boundary_reconstruction
    test_unified_boundary_reconstruction.cpp
)
target_link_libraries(test_sim_unified_boundary_reconstruction PRIVATE camx_sim)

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

add_executable(test_sim_mesh_simplify
    test_mesh_simplify.cpp
)
target_link_libraries(test_sim_mesh_simplify PRIVATE camx_sim)
if(CAMX_CGAL_ENABLED)
    target_compile_definitions(test_sim_mesh_simplify PRIVATE CAMX_HAS_CGAL=1)
endif()

add_executable(test_sim_chunk_simplify
    test_chunk_simplify.cpp
)
target_link_libraries(test_sim_chunk_simplify PRIVATE camx_sim)
if(CAMX_CGAL_ENABLED)
    target_compile_definitions(test_sim_chunk_simplify PRIVATE CAMX_HAS_CGAL=1)
endif()

add_executable(test_sim_view_camera
    test_view_camera.cpp
)
target_link_libraries(test_sim_view_camera PRIVATE camx_sim)

add_executable(test_sim_chunk_page
    test_chunk_page.cpp
)
target_link_libraries(test_sim_chunk_page PRIVATE camx_sim)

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

add_executable(test_sim_changed_region
    test_changed_region.cpp
)
target_link_libraries(test_sim_changed_region PRIVATE camx_sim)

add_executable(test_sim_process_cpu_meter
    test_process_cpu_meter.cpp
)
target_link_libraries(test_sim_process_cpu_meter PRIVATE camx_sim)

add_executable(test_sim_task_pool
    test_task_pool.cpp
)
target_link_libraries(test_sim_task_pool PRIVATE camx_sim)

add_executable(test_sim_motion_segment_processor
    test_motion_segment_processor.cpp
)
target_link_libraries(test_sim_motion_segment_processor PRIVATE camx_sim)

add_executable(test_sim_sweep_axis_xyz
    test_sweep_axis_xyz.cpp
)
target_link_libraries(test_sim_sweep_axis_xyz PRIVATE camx_sim)

add_executable(test_sim_async_chunk_builder
    test_async_chunk_builder.cpp
)
target_link_libraries(test_sim_async_chunk_builder PRIVATE camx_sim)

add_executable(test_sim_sweep_tool_types
    test_sweep_tool_types.cpp
)
target_link_libraries(test_sim_sweep_tool_types PRIVATE camx_sim)

add_executable(test_sim_sweep_five_axis
    test_sweep_five_axis.cpp
)
target_link_libraries(test_sim_sweep_five_axis PRIVATE camx_sim)

add_executable(test_sim_prism_overlap_resolver
    test_prism_overlap_resolver.cpp
)
target_link_libraries(test_sim_prism_overlap_resolver PRIVATE camx_sim)

add_executable(test_sim_sweep_instancing
    test_sweep_instancing.cpp
)
target_link_libraries(test_sim_sweep_instancing PRIVATE camx_sim)

add_executable(test_sim_swept_volume_builder
    test_swept_volume_builder.cpp
)
target_link_libraries(test_sim_swept_volume_builder PRIVATE camx_sim)

add_executable(test_sim_swept_mesh_depth_sampler
    test_swept_mesh_depth_sampler.cpp
)
target_link_libraries(test_sim_swept_mesh_depth_sampler PRIVATE camx_sim)

add_executable(test_sim_swept_mesh_depth_sampler_parallel
    test_swept_mesh_depth_sampler_parallel.cpp
)
target_link_libraries(test_sim_swept_mesh_depth_sampler_parallel PRIVATE camx_sim)

add_executable(test_sim_sweep_batch
    test_sweep_batch.cpp
)
target_link_libraries(test_sim_sweep_batch PRIVATE camx_sim)

add_executable(test_sim_zmap
    test_zmap.cpp
)
target_link_libraries(test_sim_zmap PRIVATE camx_sim)

add_executable(test_sim_three_axis_demo
    test_three_axis_demo.cpp
)
target_link_libraries(test_sim_three_axis_demo PRIVATE camx_sim)

add_executable(test_sim_ball_hole_demo
    test_ball_hole_demo.cpp
)
target_link_libraries(test_sim_ball_hole_demo PRIVATE camx_sim)

add_executable(test_sim_flat_circle_demo
    test_flat_circle_demo.cpp
)
target_link_libraries(test_sim_flat_circle_demo PRIVATE camx_sim)

add_executable(test_sim_square_ring_demo
    test_square_ring_demo.cpp
)
target_link_libraries(test_sim_square_ring_demo PRIVATE camx_sim)

add_executable(test_sim_triangle_ring_demo
    test_triangle_ring_demo.cpp
)
target_link_libraries(test_sim_triangle_ring_demo PRIVATE camx_sim)

add_executable(test_sim_three_axis_combined_demo
    test_three_axis_combined_demo.cpp
)
target_link_libraries(test_sim_three_axis_combined_demo PRIVATE camx_sim)

add_executable(test_sim_nc_parser
    test_nc_parser.cpp
)
target_link_libraries(test_sim_nc_parser PRIVATE camx_sim)

add_executable(test_sim_stl_reader
    test_stl_reader.cpp
)
target_link_libraries(test_sim_stl_reader PRIVATE camx_sim)

add_executable(test_sim_qmch_importer test_qmch_importer.cpp)
target_link_libraries(test_sim_qmch_importer PRIVATE camx_sim)
target_compile_definitions(test_sim_qmch_importer PRIVATE CAMX_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

add_executable(test_sim_machine_kinematics test_machine_kinematics.cpp)
target_link_libraries(test_sim_machine_kinematics PRIVATE camx_sim)
target_compile_definitions(test_sim_machine_kinematics PRIVATE CAMX_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

add_executable(test_sim_machine_three_axis test_machine_three_axis.cpp)
target_link_libraries(test_sim_machine_three_axis PRIVATE camx_sim)
target_compile_definitions(test_sim_machine_three_axis PRIVATE CAMX_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

add_executable(test_sim_machine_nc test_machine_nc.cpp)
target_link_libraries(test_sim_machine_nc PRIVATE camx_sim)

add_executable(test_sim_machine_trajectory test_machine_trajectory.cpp)
target_link_libraries(test_sim_machine_trajectory PRIVATE camx_sim)
target_compile_definitions(test_sim_machine_trajectory PRIVATE CAMX_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

add_executable(test_sim_collision test_collision.cpp)
target_link_libraries(test_sim_collision PRIVATE camx_sim)
add_test(NAME sim.collision COMMAND test_sim_collision)

add_executable(test_sim_machine_cutting test_machine_cutting.cpp)
target_link_libraries(test_sim_machine_cutting PRIVATE camx_sim)

add_executable(test_sim_mesh_stock
    test_mesh_stock.cpp
)
target_link_libraries(test_sim_mesh_stock PRIVATE camx_sim)

add_executable(test_sim_nc_milling_demo
    test_nc_milling_demo.cpp
)
target_link_libraries(test_sim_nc_milling_demo PRIVATE camx_sim)
if(CAMX_CGAL_ENABLED)
    target_compile_definitions(test_sim_nc_milling_demo PRIVATE CAMX_HAS_CGAL=1)
    target_compile_definitions(test_sim_machine_cutting PRIVATE CAMX_HAS_CGAL=1)
endif()

add_executable(test_sim_roi_fast_path
    test_roi_fast_path.cpp
)
target_link_libraries(test_sim_roi_fast_path PRIVATE camx_sim)

add_executable(bench_nc_milling
    bench_nc_milling.cpp
)
target_link_libraries(bench_nc_milling PRIVATE camx_sim)

add_executable(bench_sweep_error
    bench_sweep_error.cpp
)
target_link_libraries(bench_sweep_error PRIVATE camx_sim)

add_executable(bench_chunk_size
    bench_chunk_size.cpp
)
target_link_libraries(bench_chunk_size PRIVATE camx_sim)

add_executable(bench_s_pipeline
    bench_s_pipeline.cpp
)
target_link_libraries(bench_s_pipeline PRIVATE camx_sim)

if(MSVC)
    foreach(t
        test_sim_dexel_interval
        test_sim_tri_dexel_boolean
        test_sim_tool_profile
        test_sim_tool_mesh
        test_sim_tool_pose
        test_sim_adaptive_interpolation
        test_sim_gpu_adapter
        test_sim_sweep_depth_sampler
        test_sim_sweep_depth_sampler_parallel
        test_sim_sweep_mask
        test_sim_batch_sweep_processor
        test_sim_segment_rebuild_pipeline
        test_sim_chunk_page_builder
        test_sim_stock_display_mesh
        test_sim_sweep_depth_multi_interval
        test_sim_sweep_gpu
        test_sim_analytic_surface
        test_sim_analytic_sweep_depth
        test_sim_sweep_gpu_corrected
        test_sim_surface_reconstruction
        test_sim_cap_matching
        test_sim_unified_boundary_reconstruction
        test_sim_chunk_manager
        test_sim_chunk_renderer
        test_sim_mesh_lod
        test_sim_mesh_simplify
        test_sim_chunk_simplify
        test_sim_view_camera
        test_sim_fbo_pool
        test_sim_sweep_async
        test_sim_sweep_interval_classifier
        test_sim_sweep_result_validation
        test_sim_changed_region
        test_sim_process_cpu_meter
        test_sim_task_pool
        test_sim_motion_segment_processor
        test_sim_sweep_axis_xyz
        test_sim_async_chunk_builder
        test_sim_sweep_tool_types
        test_sim_sweep_five_axis
        test_sim_prism_overlap_resolver
        test_sim_sweep_instancing
        test_sim_swept_volume_builder
        test_sim_swept_mesh_depth_sampler
        test_sim_swept_mesh_depth_sampler_parallel
        test_sim_sweep_batch
        test_sim_zmap
        test_sim_three_axis_demo
        test_sim_ball_hole_demo
        test_sim_flat_circle_demo
        test_sim_square_ring_demo
        test_sim_triangle_ring_demo
        test_sim_three_axis_combined_demo
        test_sim_nc_parser
        test_sim_stl_reader
        test_sim_qmch_importer
        test_sim_machine_kinematics
        test_sim_machine_nc
        test_sim_machine_three_axis
        test_sim_machine_trajectory
        test_sim_collision
        test_sim_machine_cutting
        test_sim_mesh_stock
        test_sim_nc_milling_demo
        test_sim_roi_fast_path
        bench_nc_milling
        bench_sweep_error
        bench_chunk_size
        bench_s_pipeline)
        target_compile_options(${t} PRIVATE /utf-8)
    endforeach()
endif()

add_test(NAME sim.dexel_interval COMMAND test_sim_dexel_interval)
add_test(NAME sim.tri_dexel_boolean COMMAND test_sim_tri_dexel_boolean)
add_test(NAME sim.tool_profile COMMAND test_sim_tool_profile)
add_test(NAME sim.tool_mesh COMMAND test_sim_tool_mesh)
add_test(NAME sim.tool_pose COMMAND test_sim_tool_pose)
add_test(NAME sim.adaptive_interpolation COMMAND test_sim_adaptive_interpolation)
add_test(NAME sim.gpu_adapter COMMAND test_sim_gpu_adapter)
add_test(NAME sim.sweep_depth_sampler COMMAND test_sim_sweep_depth_sampler)
add_test(NAME sim.sweep_depth_sampler_parallel COMMAND test_sim_sweep_depth_sampler_parallel)
add_test(NAME sim.sweep_mask COMMAND test_sim_sweep_mask)
add_test(NAME sim.batch_sweep_processor COMMAND test_sim_batch_sweep_processor)
add_test(NAME sim.segment_rebuild_pipeline COMMAND test_sim_segment_rebuild_pipeline)
add_test(NAME sim.chunk_page_builder COMMAND test_sim_chunk_page_builder)
add_test(NAME sim.stock_display_mesh COMMAND test_sim_stock_display_mesh)
add_test(NAME sim.sweep_depth_multi_interval COMMAND test_sim_sweep_depth_multi_interval)
add_test(NAME sim.sweep_gpu COMMAND test_sim_sweep_gpu)
add_test(NAME sim.analytic_surface COMMAND test_sim_analytic_surface)
add_test(NAME sim.analytic_sweep_depth COMMAND test_sim_analytic_sweep_depth)
add_test(NAME sim.sweep_gpu_corrected COMMAND test_sim_sweep_gpu_corrected)
add_test(NAME sim.surface_reconstruction COMMAND test_sim_surface_reconstruction)
add_test(NAME sim.cap_matching COMMAND test_sim_cap_matching)
add_test(NAME sim.unified_boundary_reconstruction
         COMMAND test_sim_unified_boundary_reconstruction)
add_test(NAME sim.chunk_manager COMMAND test_sim_chunk_manager)
add_test(NAME sim.chunk_renderer COMMAND test_sim_chunk_renderer)
add_test(NAME sim.mesh_lod COMMAND test_sim_mesh_lod)
add_test(NAME sim.mesh_simplify COMMAND test_sim_mesh_simplify)
add_test(NAME sim.chunk_simplify COMMAND test_sim_chunk_simplify)
add_test(NAME sim.view_camera COMMAND test_sim_view_camera)
add_test(NAME sim.chunk_page COMMAND test_sim_chunk_page)
add_test(NAME sim.fbo_pool COMMAND test_sim_fbo_pool)
add_test(NAME sim.sweep_async COMMAND test_sim_sweep_async)
add_test(NAME sim.sweep_interval_classifier
         COMMAND test_sim_sweep_interval_classifier)
add_test(NAME sim.sweep_result_validation
         COMMAND test_sim_sweep_result_validation)
add_test(NAME sim.changed_region COMMAND test_sim_changed_region)
add_test(NAME sim.process_cpu_meter COMMAND test_sim_process_cpu_meter)
add_test(NAME sim.task_pool COMMAND test_sim_task_pool)
add_test(NAME sim.motion_segment_processor COMMAND test_sim_motion_segment_processor)
add_test(NAME sim.sweep_axis_xyz COMMAND test_sim_sweep_axis_xyz)
add_test(NAME sim.async_chunk_builder COMMAND test_sim_async_chunk_builder)
add_test(NAME sim.sweep_tool_types COMMAND test_sim_sweep_tool_types)
add_test(NAME sim.sweep_five_axis COMMAND test_sim_sweep_five_axis)
add_test(NAME sim.prism_overlap_resolver COMMAND test_sim_prism_overlap_resolver)
add_test(NAME sim.sweep_instancing COMMAND test_sim_sweep_instancing)
add_test(NAME sim.swept_volume_builder COMMAND test_sim_swept_volume_builder)
add_test(NAME sim.swept_mesh_depth_sampler COMMAND test_sim_swept_mesh_depth_sampler)
add_test(NAME sim.swept_mesh_depth_sampler_parallel
         COMMAND test_sim_swept_mesh_depth_sampler_parallel)
add_test(NAME sim.sweep_batch COMMAND test_sim_sweep_batch)
add_test(NAME sim.zmap COMMAND test_sim_zmap)
add_test(NAME sim.three_axis_demo COMMAND test_sim_three_axis_demo)
add_test(NAME sim.ball_hole_demo COMMAND test_sim_ball_hole_demo)
add_test(NAME sim.flat_circle_demo COMMAND test_sim_flat_circle_demo)
add_test(NAME sim.square_ring_demo COMMAND test_sim_square_ring_demo)
add_test(NAME sim.triangle_ring_demo COMMAND test_sim_triangle_ring_demo)
add_test(NAME sim.three_axis_combined_demo COMMAND test_sim_three_axis_combined_demo)
add_test(NAME sim.nc_parser COMMAND test_sim_nc_parser)
add_test(NAME sim.stl_reader COMMAND test_sim_stl_reader)
add_test(NAME sim.qmch_importer COMMAND test_sim_qmch_importer)
add_test(NAME sim.machine_kinematics COMMAND test_sim_machine_kinematics)
add_test(NAME sim.machine_nc COMMAND test_sim_machine_nc)
add_test(NAME sim.machine_three_axis COMMAND test_sim_machine_three_axis)
add_test(NAME sim.machine_trajectory COMMAND test_sim_machine_trajectory)
add_test(NAME sim.machine_cutting COMMAND test_sim_machine_cutting)
add_test(NAME sim.mesh_stock COMMAND test_sim_mesh_stock)
add_test(NAME sim.nc_milling_demo COMMAND test_sim_nc_milling_demo)
add_test(NAME sim.roi_fast_path COMMAND test_sim_roi_fast_path)
add_test(NAME sim.bench_sweep_error COMMAND bench_sweep_error)
add_test(NAME sim.bench_chunk_size COMMAND bench_chunk_size)

add_executable(test_sim_stock_cut_rim
    test_stock_cut_rim.cpp
)
target_link_libraries(test_sim_stock_cut_rim PRIVATE camx_sim)
add_test(NAME sim.stock_cut_rim COMMAND test_sim_stock_cut_rim)

add_executable(test_sim_stock_cut_split
    test_stock_cut_split.cpp
)
target_link_libraries(test_sim_stock_cut_split PRIVATE camx_sim)
add_test(NAME sim.stock_cut_split COMMAND test_sim_stock_cut_split)
