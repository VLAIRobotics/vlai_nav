# Isolate the vendor build and its bundled spdlog from the ROS build.
include(ExternalProject)
find_program(VLAI_PATCH_EXECUTABLE patch REQUIRED)
set(sdk_revision c0796f04c143143899c87a773d9f6b7136453c0b)
set(sdk_archive "https://codeload.github.com/Livox-SDK/Livox-SDK2/tar.gz/${sdk_revision}")
if(NOT "$ENV{VLAI_LIVOX_SDK_ARCHIVE}" STREQUAL "")
  set(sdk_archive "$ENV{VLAI_LIVOX_SDK_ARCHIVE}")
  if(NOT IS_ABSOLUTE "${sdk_archive}" OR NOT EXISTS "${sdk_archive}")
    message(FATAL_ERROR "VLAI_LIVOX_SDK_ARCHIVE must point to a local SDK2 archive (absolute path)")
  endif()
endif()

# Keep the patched source private to this build. A changed patch gets a fresh tree.
set(sdk_patch "${CMAKE_CURRENT_LIST_DIR}/livox_sdk_bind_interface.patch")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${sdk_patch}")
file(SHA256 "${sdk_patch}" patch_hash)
string(SUBSTRING "${patch_hash}" 0 12 patch_id)
set(sdk_root "${CMAKE_CURRENT_BINARY_DIR}/livox_sdk2-${patch_id}")
set(LIVOX_LIDAR_SDK_INCLUDE_DIR "${sdk_root}/src/include")
set(LIVOX_LIDAR_SDK_LIBRARY "${sdk_root}/out/sdk_core/libvlai_livox_sdk.so")

if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()
ExternalProject_Add(vlai_livox_sdk_build
  PREFIX "${sdk_root}/build"
  SOURCE_DIR "${sdk_root}/src"
  BINARY_DIR "${sdk_root}/out"
  URL "${sdk_archive}"
  URL_HASH SHA256=f88bbe396d258e8ff786d42a2f00063c671405d680488a57822ba24ce88b9b35
  TLS_VERIFY ON
  PATCH_COMMAND "${VLAI_PATCH_EXECUTABLE}" --batch --fuzz=0 -p1 -i "${sdk_patch}"
  CMAKE_ARGS -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG"
             -DCMAKE_POLICY_VERSION_MINIMUM=3.5
  BUILD_COMMAND "${CMAKE_COMMAND}" --build <BINARY_DIR> --target livox_lidar_sdk_shared --parallel 1
  BUILD_BYPRODUCTS "${LIVOX_LIDAR_SDK_LIBRARY}"
  INSTALL_COMMAND ""
)
install(FILES "${LIVOX_LIDAR_SDK_LIBRARY}" DESTINATION lib)
install(FILES "${sdk_root}/src/LICENSE.txt" DESTINATION share/${PROJECT_NAME}/livox_sdk2)
