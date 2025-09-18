# Specify velodyne_decoder library path 
set(VELODYNE_DECODER_CORE_LIB ${CMAKE_BINARY_DIR}/libvelodyne_decoder_core.so)
set(VELODYNE_DECODER_WRAPPER_LIB ${CMAKE_BINARY_DIR}/libvelodyne_decoder_wrapper.so)

# For dependencies
find_package(OpenSSL REQUIRED)
find_package(PkgConfig REQUIRED)

# Set PKG_CONFIG_PATH to find vcpkg packages
set(ENV{PKG_CONFIG_PATH} "${CMAKE_BINARY_DIR}/vcpkg_installed/arm64-linux/lib/pkgconfig:$ENV{PKG_CONFIG_PATH}")
pkg_check_modules(PCAP REQUIRED libpcap)


# C++ example with pcap dependencies
add_executable(example_core example_core.cpp)
target_link_libraries(example_core 
    PRIVATE ${VELODYNE_DECODER_CORE_LIB} 
    PRIVATE OpenSSL::SSL OpenSSL::Crypto
    PRIVATE ${PCAP_LIBRARIES}
)
target_include_directories(example_core PRIVATE ${PCAP_INCLUDE_DIRS} ${CMAKE_SOURCE_DIR}/include)
target_compile_options(example_core PRIVATE ${PCAP_CFLAGS_OTHER})

# Add library search path for vcpkg libraries
target_link_directories(example_core
    PRIVATE ${CMAKE_BINARY_DIR}/vcpkg_installed/arm64-linux/lib
)

add_dependencies(example_core velodyne_decoder_core)

# C example with pcap dependencies
add_executable(example_wrapper example_wrapper.c pcd_writer.c)
target_link_libraries(example_wrapper 
    PRIVATE ${VELODYNE_DECODER_WRAPPER_LIB} 
    PRIVATE ${VELODYNE_DECODER_CORE_LIB} 
    PRIVATE OpenSSL::SSL OpenSSL::Crypto
    PRIVATE ${PCAP_LIBRARIES}
)
target_include_directories(example_wrapper PRIVATE ${PCAP_INCLUDE_DIRS} ${CMAKE_SOURCE_DIR}/include)
target_compile_options(example_wrapper PRIVATE ${PCAP_CFLAGS_OTHER})

# Add library search path for vcpkg libraries
target_link_directories(example_wrapper
    PRIVATE ${CMAKE_BINARY_DIR}/vcpkg_installed/arm64-linux/lib
)

add_dependencies(example_wrapper velodyne_decoder_core velodyne_decoder_wrapper)
