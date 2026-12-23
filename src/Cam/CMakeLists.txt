# CAM 模块（src/Cam）——按《CAM 软件总体技术方案》分层：
#
#   camx_cam_core  纯 C++（无 Qt / 无 OCCT）：公共数据模型、CL 刀路、工序参数、
#                  三轴运动学、后处理、项目 JSON。GUI / MCP / headless 均可复用。
#   camx_cam_geom  OCCT 几何服务层（界面无关）：CAD 导入、拓扑与持久化命名、
#                  平面区域/布尔/偏置/扫描线/分层/求交、工序策略与调度。
#
# 头文件以 src/ 为根，因此 src 内部使用 #include "Cam/Core/cam_math.h"。

add_library(camx_cam_core STATIC
    Core/cam_math.h
    Core/cam_units.h
    Core/cam_types.h
    Core/cam_error.h
    Core/cam_version.h
    Tool/tool_definition.h
    Tool/tool_definition.cpp
    Tool/tool_bridge.h
    Tool/tool_bridge.cpp
    Toolpath/toolpath.h
    Toolpath/toolpath.cpp
    Toolpath/cls_motion.h
    Toolpath/apt_parser.h
    Toolpath/apt_parser.cpp
    Toolpath/sampling.h
    Toolpath/sampling.cpp
    Toolpath/path_utils.h
    Toolpath/path_utils.cpp
    Operation/operation.h
    Operation/operation.cpp
    Operation/operation_registry.h
    Operation/operation_registry.cpp
    Kinematics/machine.h
    Kinematics/machine.cpp
    Kinematics/three_axis.h
    Kinematics/three_axis.cpp
    Postprocessor/postprocessor.h
    Postprocessor/postprocessor.cpp
    Project/json.h
    Project/json.cpp
    Project/project.h
    Project/project.cpp
)

target_include_directories(camx_cam_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)

# 刀具库内核已在 ToolLib 中实现；CAM 的刀具定义由它显式映射而来。
target_link_libraries(camx_cam_core PUBLIC camx_toollib)

if(MSVC)
    target_compile_options(camx_cam_core PUBLIC /utf-8 /W3)
endif()

if(CAMX_WITH_OCCT)
    add_library(camx_cam_geom STATIC
        CadAdapter/cad_model.h
        CadAdapter/cad_model.cpp
        CadAdapter/cad_io.h
        CadAdapter/cad_io.cpp
        CadAdapter/topology.h
        CadAdapter/topology.cpp
        CadAdapter/persistent_naming.h
        CadAdapter/persistent_naming.cpp
        Geometry/planar_region.h
        Geometry/planar_region.cpp
        Geometry/planar_ops.h
        Geometry/planar_ops.cpp
        Geometry/curve_sampling.h
        Geometry/curve_sampling.cpp
        Geometry/scanline.h
        Geometry/scanline.cpp
        Geometry/zlevel.h
        Geometry/zlevel.cpp
        Geometry/hole_detection.h
        Geometry/hole_detection.cpp
        Strategies/strategy.h
        Strategies/region_resolver.h
        Strategies/region_resolver.cpp
        Strategies/mill_planar.h
        Strategies/mill_planar.cpp
        Strategies/mill_contour.h
        Strategies/mill_contour.cpp
        Strategies/hole_making.h
        Strategies/hole_making.cpp
        Operation/operation_manager.h
        Operation/operation_manager.cpp
        CamSession.h
        CamSession.cpp
    )

    target_include_directories(camx_cam_geom PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
    target_link_libraries(camx_cam_geom PUBLIC camx_cam_core)

    # 与 src/Graphics/CMakeLists.txt 相同：OCCT 导出的 imported target 无命名空间且
    # 硬编码了本机不存在的第三方路径，因此从 OpenCASCADE_DIR 反推 include/lib 并用
    # 绝对 .lib 路径链接。
    get_filename_component(OCCT_PREFIX "${OpenCASCADE_DIR}" DIRECTORY)
    set(CAM_OCCT_INCLUDE_DIR "${OCCT_PREFIX}/inc")
    set(CAM_OCCT_LIBRARY_DIR "${OCCT_PREFIX}/win64/vc14/lib")

    target_include_directories(camx_cam_geom PUBLIC "${CAM_OCCT_INCLUDE_DIR}")
    target_link_directories(camx_cam_geom PUBLIC "${CAM_OCCT_LIBRARY_DIR}")

    foreach(_occt_lib IN ITEMS
            TKernel TKMath
            TKG2d TKG3d TKGeomBase TKBRep
            TKBO TKBool TKFillet TKGeomAlgo TKHLR TKMesh TKPrim TKShHealing TKTopAlgo
            TKOffset
            TKXSBase TKDE TKDESTEP TKDEIGES
            TKBin TKBinL)
        target_link_libraries(camx_cam_geom PUBLIC "${CAM_OCCT_LIBRARY_DIR}/${_occt_lib}.lib")
    endforeach()

    if(MSVC)
        target_compile_options(camx_cam_geom PUBLIC /utf-8 /W3)
    endif()
endif()
