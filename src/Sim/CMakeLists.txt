# 仿真内核(Sim)—— Qt-free / 无 OCCT / 无第三方依赖。
# Phase 1:CPU Tri-Dexel 数据结构与布尔差。
# Phase 2:刀具回转母线/表面网格、位姿 SLERP 插值、扫掠体 AABB、CPU 参考深度采样
#          (GPU 后端在后续阶段以独立 .cpp 接入,内核本身仍 Qt-free)。
add_library(camx_sim STATIC
    Render/collision_overlay.h
    Render/collision_overlay.cpp
    Collision/collision.h
    Collision/collision.cpp
    Precision/precision_planner.h
    Precision/precision_planner.cpp
    Common/sim_types.h
    Common/simulation_mode.h
    Common/geometry_tolerance.h
    Common/dexel_axis.h
    Common/mat4.h
    Common/process_cpu_meter.h
    Common/process_cpu_meter.cpp
    Common/task_pool.h
    Common/task_pool.cpp
    Dexel/dexel_interval.h
    Dexel/dexel_interval.cpp
    Dexel/dexel_grid.h
    Dexel/changed_dexel_ray.h
    Dexel/changed_region.h
    Dexel/changed_region.cpp
    Dexel/tri_dexel_boolean.h
    Dexel/tri_dexel_boolean.cpp
    NC/tool_pose.h
    NC/tool_pose_interpolator.h
    NC/tool_pose_interpolator.cpp
    NC/nc_words.h
    NC/nc_program.h
    NC/nc_program.cpp
    Machine/machine_definition.h
    Machine/machine_definition.cpp
    Machine/xml_lite.h
    Machine/xml_lite.cpp
    Machine/qmch_importer.h
    Machine/qmch_importer.cpp
    Machine/kinematics.h
    Machine/kinematics.cpp
    Machine/machine_ik.h
    Machine/machine_ik.cpp
    Machine/machine_nc.h
    Machine/machine_nc.cpp
    Machine/machine_trajectory.h
    Machine/machine_trajectory.cpp
    Machine/machine_cutting.h
    Machine/machine_cutting.cpp
    Machine/machine_preview_mesh.h
    Stock/stl_reader.h
    Stock/stl_reader.cpp
    Stock/mesh_stock.h
    Stock/mesh_stock.cpp
    Stock/stock_surface_index.h
    Stock/stock_surface_index.cpp
    Stock/stock_cut_split.h
    Stock/stock_cut_split.cpp
    Tool/revolved_profile.h
    Tool/revolved_profile.cpp
    Tool/tool_factory.h
    Tool/tool_factory.cpp
    Tool/tool_mesh.h
    Tool/tool_mesh.cpp
    Tool/tool_display_mesh.h
    Tool/tool_display_mesh.cpp
    Tool/analytic_surface.h
    Tool/analytic_surface.cpp
    Sweep/dexel_projection.h
    Sweep/planar_tool_sweep.h
    Sweep/planar_tool_sweep.cpp
    Sweep/swept_aabb.h
    Sweep/swept_aabb.cpp
    Sweep/sweep_roi.h
    Sweep/sweep_roi.cpp
    Sweep/sweep_depth_result.h
    Sweep/sweep_result_validation.h
    Sweep/sweep_result_validation.cpp
    Sweep/sweep_interval_classifier.h
    Sweep/sweep_interval_classifier.cpp
    Sweep/sweep_depth_sampler.h
    Sweep/sweep_depth_sampler.cpp
    Sweep/swept_volume_builder.h
    Sweep/swept_volume_builder.cpp
    Sweep/swept_mesh_depth_sampler.h
    Sweep/swept_mesh_depth_sampler.cpp
    Sweep/sweep_mask.h
    Sweep/sweep_mask.cpp
    Sweep/analytic_sweep_depth_sampler.h
    Sweep/analytic_sweep_depth_sampler.cpp
    Sweep/profile_segment_gpu.h
    Sweep/gl_wgl.h
    Sweep/gl_wgl.cpp
    Sweep/fbo_pool.h
    Sweep/fbo_pool.cpp
    Sweep/pbo_ring.h
    Sweep/pbo_ring.cpp
    Sweep/sweep_shaders.h
    Sweep/sweep_gpu.h
    Sweep/sweep_gpu.cpp
    Sweep/sweep_corrected_shaders.h
    Sweep/sweep_gpu_corrected.h
    Sweep/sweep_gpu_corrected.cpp
    Surface/boundary_sample.h
    Surface/surface_mesh.h
    Surface/surface_mesh.cpp
    Surface/dexel_surface_reconstructor.h
    Surface/dexel_surface_reconstructor.cpp
    Surface/unified_boundary_surface.h
    Surface/unified_boundary_surface.cpp
    Surface/prism_overlap_resolver.h
    Surface/prism_overlap_resolver.cpp
    Chunk/chunk_coord.h
    Chunk/chunk_mapping.h
    Chunk/chunk.h
    Chunk/chunk_dirty_tracker.h
    Chunk/chunk_snapshot.h
    Chunk/chunk_snapshot.cpp
    Chunk/async_chunk_builder.h
    Chunk/async_chunk_builder.cpp
    Chunk/segment_rebuild_pipeline.h
    Chunk/segment_rebuild_pipeline.cpp
    Chunk/chunk_mesh_builder.h
    Chunk/chunk_mesh_builder.cpp
    Chunk/chunk_manager.h
    Chunk/chunk_manager.cpp
    Render/gpu_mesh.h
    Render/chunk_renderer.h
    Render/chunk_renderer.cpp
    Render/mesh_lod.h
    Render/mesh_lod.cpp
    Render/chunk_page_builder.h
    Render/chunk_page_builder.cpp
    Render/stock_display_mesh.h
    Render/stock_display_mesh.cpp
    Render/chunk_edge_stitch.h
    Render/chunk_edge_stitch.cpp
    Render/stock_cut_rim.h
    Render/flat_stock_trim.cpp
    Render/flat_stock_trim.h
    Render/local_stock_trim.h
    Render/local_stock_trim.cpp
    Render/local_stock_boolean.cpp
    Render/stock_cut_rim.cpp
    Render/view_camera.h
    Pipeline/motion_segment_types.h
    Pipeline/motion_segment_processor.h
    Pipeline/motion_segment_processor.cpp
    Pipeline/batch_sweep_processor.h
    Pipeline/batch_sweep_processor.cpp
    Pipeline/sweep_batch.h
    Pipeline/sweep_batch.cpp
    Demo/three_axis_demo.h
    Demo/three_axis_demo.cpp
    Demo/nc_milling_demo.h
    Demo/nc_milling_demo.cpp
    ZMap/zmap_model.h
    ZMap/zmap_model.cpp
    ZMap/zmap_tool_envelope.h
    ZMap/zmap_tool_envelope.cpp
    ZMap/zmap_sweep.h
    ZMap/zmap_sweep.cpp
    ZMap/zmap_surface.h
    ZMap/zmap_surface.cpp
    Export/mesh_simplify.h
    Export/mesh_simplify_common.cpp
    Export/export_mesh_capture.h
    Export/export_mesh_capture.cpp
    Export/chunk_simplify.h
    Export/chunk_simplify_internal.h
    Export/chunk_simplify_common.cpp
)

if(CAMX_CGAL_ENABLED)
    target_sources(camx_sim PRIVATE Export/mesh_simplify_cgal.cpp
        Export/chunk_simplify_cgal.cpp)
    target_include_directories(camx_sim PRIVATE
        "${CAMX_CGAL_DIR}/include" "${CAMX_BOOST_INCLUDE_DIR}" "${CAMX_EIGEN_INCLUDE_DIR}")
    # 本机未安装 GMP/MPFR：禁用后 CGAL 精确谓词走纯头文件 MP_Float/cpp_int 后端。
    target_compile_definitions(camx_sim PRIVATE CAMX_HAS_CGAL=1 CGAL_DISABLE_GMP=1 CGAL_DISABLE_MPFR=1)
    if(MSVC)
        set_source_files_properties(Export/mesh_simplify_cgal.cpp
            Export/chunk_simplify_cgal.cpp Render/stock_display_mesh.cpp Render/local_stock_boolean.cpp
            PROPERTIES COMPILE_OPTIONS "/bigobj")
    endif()
else()
    target_sources(camx_sim PRIVATE Export/mesh_simplify_stub.cpp
        Export/chunk_simplify_stub.cpp)
endif()

# 遵循 src/ 根目录 include 约定:src/ 内部 #include "Sim/xxx.h"
target_include_directories(camx_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)

# NC 多方言解析模块(Nc/)。
target_link_libraries(camx_sim PUBLIC camx_nc)

# Phase 2 GPU 后端经 WGL/GL(Windows 桌面 OpenGL),链接 opengl32。
# 内核本身仍 Qt-free / OCCT-free(仅依赖系统 OpenGL 导入库)。
if(WIN32)
    target_link_libraries(camx_sim PUBLIC opengl32)
endif()

# 源码 / 注释为 UTF-8(含中文注释);MSVC 需显式 /utf-8 否则 GBK 代码页会破坏词法。
if(MSVC)
    target_compile_options(camx_sim PUBLIC /utf-8)
endif()
