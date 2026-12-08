cmake_minimum_required(VERSION 3.11)
project(patchworkpp VERSION 1.4.1)

option(USE_SYSTEM_EIGEN3 "Use system pre-installed Eigen" ON)

set(CMAKE_CXX_STANDARD 20)
set(PYTHON_EXECUTABLE python3)
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${Open3D_C_FLAGS}")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${Open3D_CXX_FLAGS}")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${Open3D_EXE_LINKER_FLAGS}")

if(CMAKE_VERSION VERSION_LESS 3.15)
  include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/ListPrepend.cmake")
  list_prepend(CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
else()
  list(PREPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
endif()

if(CMAKE_VERSION VERSION_GREATER 3.24)
  cmake_policy(SET CMP0135 OLD)
endif()

# Originally, below code was from `find_dependencies.cmake`
# The below code is to make dependency of Eigen free
function(find_external_dependency PACKAGE_NAME TARGET_NAME INCLUDED_CMAKE_PATH)
  string(TOUPPER ${PACKAGE_NAME} PACKAGE_NAME_UP)
  set(USE_FROM_SYSTEM_OPTION "USE_SYSTEM_${PACKAGE_NAME_UP}")
  if(${${USE_FROM_SYSTEM_OPTION}})
    find_package(${PACKAGE_NAME} QUIET NO_MODULE)
  endif()
  if(NOT ${${USE_FROM_SYSTEM_OPTION}} OR NOT TARGET ${TARGET_NAME})
    set(${USE_FROM_SYSTEM_OPTION} OFF PARENT_SCOPE)
    include(${INCLUDED_CMAKE_PATH})
  endif()
endfunction()

find_external_dependency("Eigen3" "Eigen3::Eigen" "${CMAKE_CURRENT_LIST_DIR}/cmake/eigen.cmake")

# Intel oneTBB / TBB — OPTIONAL. The classic Patchwork main loop
# uses tbb::parallel_for when available (1.73x speedup on KITTI) and
# falls back to a sequential loop otherwise. Patchwork++ does not use
# TBB; see issue #96 for the measurement that justifies that decision.
#
# To enable the speedup locally:
#   Ubuntu/Debian:  apt install libtbb-dev
#   macOS:          brew install tbb
#   Windows:        vcpkg install tbb  (or use oneAPI Base Toolkit)
find_package(TBB CONFIG QUIET)
if (NOT TBB_FOUND)
  find_package(TBB MODULE QUIET)
endif()
if (TBB_FOUND)
  message(STATUS "TBB found — classic Patchwork will use tbb::parallel_for.")
else()
  message(STATUS
    "TBB not found — classic Patchwork falls back to a sequential loop. "
    "Install libtbb-dev / brew install tbb / vcpkg install tbb to get the parallel speedup.")
endif()

# Parameters in `patchworkpp` subdirectory.
# Thus, link should be `patchworkpp::ground_seg_cores`
set(PARENT_PROJECT_NAME ${PROJECT_NAME})
set(TARGET_NAME ground_seg_cores)

add_subdirectory(common)
add_subdirectory(patchworkpp)
add_subdirectory(patchwork)

