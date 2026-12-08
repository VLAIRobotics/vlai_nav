# Find g2o in system/ROS prefixes, including Debian multiarch library paths.
# Discard cached paths left by a removed local g2o installation.
string(REPLACE ":" ";" _g2o_ros_prefixes "$ENV{AMENT_PREFIX_PATH}")
if(G2O_INCLUDE_DIR AND NOT EXISTS "${G2O_INCLUDE_DIR}/g2o/core/sparse_optimizer.h")
  unset(G2O_INCLUDE_DIR CACHE)
endif()
find_path(G2O_INCLUDE_DIR NAMES g2o/core/sparse_optimizer.h
  HINTS ${CMAKE_PREFIX_PATH} ${_g2o_ros_prefixes} PATH_SUFFIXES include)
set(G2O_LIBRARIES)
set(_g2o_required G2O_INCLUDE_DIR)
foreach(_component CORE STUFF TYPES_SLAM2D TYPES_SLAM3D SOLVER_PCG SOLVER_CSPARSE CSPARSE_EXTENSION)
  string(TOLOWER "${_component}" _name)
  set(_variable "G2O_${_component}_LIB")
  if(${_variable} AND NOT EXISTS "${${_variable}}")
    unset(${_variable} CACHE)
  endif()
  find_library(${_variable} NAMES "g2o_${_name}" "g2o_${_name}_rd"
    HINTS ${CMAKE_PREFIX_PATH} ${_g2o_ros_prefixes}
    PATH_SUFFIXES "lib/${CMAKE_LIBRARY_ARCHITECTURE}" lib)
  list(APPEND G2O_LIBRARIES "${${_variable}}")
  list(APPEND _g2o_required ${_variable})
endforeach()
include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(G2O REQUIRED_VARS ${_g2o_required})
mark_as_advanced(${_g2o_required})
