cmake_minimum_required(VERSION 3.21)
project(CAMX VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Qt 元对象系统
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

# 模块开关（后续按需打开）
option(CAMX_WITH_OCCT    "构建 OpenCASCADE 几何内核与 AIS 渲染" ON)
option(CAMX_BUILD_TESTS  "构建单元测试" OFF)
option(CAMX_WITH_CGAL    "构建 CGAL 网格简化（GPL-3）" ON)
set(CAMX_CGAL_DIR "${CMAKE_SOURCE_DIR}/src/3rdparty/CGAL_6.1.3" CACHE PATH "CGAL 根目录")
set(CAMX_BOOST_INCLUDE_DIR "E:/ProjectSpace/boundederrorsimulation/ThirdPart/boost_1_89_0"
    CACHE PATH "Boost 头文件根目录")
set(CAMX_EIGEN_INCLUDE_DIR "E:/ProjectSpace/boundederrorsimulation/ThirdPart/eigen3"
    CACHE PATH "Eigen 头文件根目录")
set(CAMX_CGAL_ENABLED OFF)
if(CAMX_WITH_CGAL AND EXISTS "${CAMX_CGAL_DIR}/include/CGAL/version.h"
   AND EXISTS "${CAMX_BOOST_INCLUDE_DIR}/boost/version.hpp"
   AND EXISTS "${CAMX_EIGEN_INCLUDE_DIR}/Eigen/Dense")
    set(CAMX_CGAL_ENABLED ON)
elseif(CAMX_WITH_CGAL)
    message(WARNING "CAMX_WITH_CGAL=ON 但找不到 CGAL/Boost/Eigen 头文件，网格简化已禁用")
endif()

find_package(Qt6 REQUIRED COMPONENTS Quick QuickControls2 QuickLayouts OpenGL QuickDialogs2 Network)

if(CAMX_WITH_OCCT)
    # OCCT 安装位置（本机：D:/OCCT/OCCT-install-release）
    set(OpenCASCADE_DIR "D:/OCCT/OCCT-install-release/cmake"
        CACHE PATH "OpenCASCADE 安装目录（含 OpenCASCADEConfig.cmake）")
    find_package(OpenCASCADE REQUIRED)
endif()

add_subdirectory(src)

if(CAMX_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
