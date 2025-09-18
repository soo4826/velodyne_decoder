cmake_minimum_required(VERSION 3.15)
# include(cmake/third_party.cmake)
project(velodyne_decoder_wrapper VERSION 3.0.0 LANGUAGES C CXX)

# include(${CMAKE_TOOLCHAIN_FILE}) 
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3")
## Build flags

if(NOT DEFINED CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(NOT DEFINED CMAKE_POSITION_INDEPENDENT_CODE)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
endif()

set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)

if(MSVC)
  add_compile_options(/W4 /O2)
else()
  add_compile_options(
    "$<$<CONFIG:Debug>:-ggdb3;-Og>"
    "$<$<CONFIG:RelWithDebInfo>:-ggdb3;-O3>"
    "$<$<CONFIG:Release>:-O3>"
    -Wall
    -Wno-sign-compare
    -Wextra
  )
endif()

add_library(velodyne_decoder_core SHARED
  src/calibration.cpp
  src/calib_db.cpp
  src/packet_decoder.cpp
  src/scan_batcher.cpp
  src/scan_decoder.cpp
  src/stream_decoder.cpp
  src/telemetry_packet.cpp
  src/time_conversion.cpp
  src/types.cpp
)

target_compile_definitions(velodyne_decoder_core PRIVATE 
  VELODYNE_DECODER_NO_YAML=1
)

target_include_directories(velodyne_decoder_core
    PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>"
    PUBLIC "$<INSTALL_INTERFACE:include>"
)

target_compile_definitions(velodyne_decoder_core PUBLIC _USE_MATH_DEFINES)

# Create the C wrapper library
add_library(velodyne_decoder_wrapper SHARED
  src/velodyne_decoder_wrapper.cpp
)

target_link_libraries(velodyne_decoder_wrapper
  PRIVATE velodyne_decoder_core
)

target_include_directories(velodyne_decoder_wrapper
    PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    PUBLIC "$<INSTALL_INTERFACE:include>"
)

## Install

include(GNUInstallDirs)

install(TARGETS velodyne_decoder_core velodyne_decoder_wrapper
    EXPORT velodyne_decoder_wrapper-targets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(FILES include/velodyne_decoder_wrapper.h
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

set(CMAKE_INSTALL_DIR lib/cmake/velodyne_decoder_wrapper)
install(EXPORT velodyne_decoder_wrapper-targets
    NAMESPACE velodyne_decoder_wrapper::
    DESTINATION "${CMAKE_INSTALL_DIR}"
    FILE velodyne_decoder_wrapper-targets.cmake
    COMPONENT velodyne_decoder_wrapper
)

include(CMakePackageConfigHelpers)
configure_package_config_file("${CMAKE_CURRENT_SOURCE_DIR}/cmake/velodyne_decoder_wrapper-config.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/velodyne_decoder_wrapper-config.cmake"
    INSTALL_DESTINATION ${CMAKE_INSTALL_DIR}
    PATH_VARS
        CMAKE_INSTALL_INCLUDEDIR
        CMAKE_INSTALL_LIBDIR
)

write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/velodyne_decoder_wrapper-config-version.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

install(FILES "${CMAKE_CURRENT_BINARY_DIR}/velodyne_decoder_wrapper-config.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/velodyne_decoder_wrapper-config-version.cmake"
    DESTINATION "${CMAKE_INSTALL_DIR}"
)

## Test Package
add_subdirectory(test_package)

add_subdirectory(application)