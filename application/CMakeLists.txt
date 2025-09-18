# Specify velodyne_decoder library path 
set(VELODYNE_DECODER_CORE_LIB ${CMAKE_BINARY_DIR}/libvelodyne_decoder_core.so)
set(VELODYNE_DECODER_WRAPPER_LIB ${CMAKE_BINARY_DIR}/libvelodyne_decoder_wrapper.so)

# For dependencies
find_package(OpenSSL REQUIRED)
find_package(PkgConfig REQUIRED)

# Set PKG_CONFIG_PATH to find vcpkg packages
set(ENV{PKG_CONFIG_PATH} "${CMAKE_BINARY_DIR}/vcpkg_installed/arm64-linux/lib/pkgconfig:$ENV{PKG_CONFIG_PATH}")
pkg_check_modules(PCAP REQUIRED libpcap)

# C UDP receiver application
add_executable(udp_receiver main.c udp_receiver.c)
target_link_libraries(udp_receiver 
    PRIVATE ${VELODYNE_DECODER_WRAPPER_LIB} 
    PRIVATE ${VELODYNE_DECODER_CORE_LIB} 
    PRIVATE OpenSSL::SSL OpenSSL::Crypto
    PRIVATE pthread
)
target_include_directories(udp_receiver PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Add library search path for vcpkg libraries
target_link_directories(udp_receiver
    PRIVATE ${CMAKE_BINARY_DIR}/vcpkg_installed/arm64-linux/lib
)

add_dependencies(udp_receiver velodyne_decoder_core velodyne_decoder_wrapper)
