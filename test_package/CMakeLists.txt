# Specify velodyne_decoder library path 
set(VELODYNE_DECODER_CORE_LIB ${CMAKE_BINARY_DIR}/libvelodyne_decoder_core.so)
set(VELODYNE_DECODER_WRAPPER_LIB ${CMAKE_BINARY_DIR}/libvelodyne_decoder_wrapper.so)

# C++ example
add_executable(example_core example_core.cpp)
target_link_libraries(example_core PRIVATE ${VELODYNE_DECODER_CORE_LIB})
target_include_directories(example_core PRIVATE ${CMAKE_SOURCE_DIR}/include)
add_dependencies(example_core velodyne_decoder_core)

# C example with pcap dependencies
find_package(PkgConfig REQUIRED)
pkg_check_modules(PCAP REQUIRED libpcap)
add_executable(example_wrapper example_wrapper.c pcd_writer.c)
target_link_libraries(example_wrapper PRIVATE ${VELODYNE_DECODER_WRAPPER_LIB} ${VELODYNE_DECODER_CORE_LIB} ${PCAP_LIBRARIES})
target_include_directories(example_wrapper PRIVATE ${PCAP_INCLUDE_DIRS} ${CMAKE_SOURCE_DIR}/include)
target_compile_options(example_wrapper PRIVATE ${PCAP_CFLAGS_OTHER})
add_dependencies(example_wrapper velodyne_decoder_core velodyne_decoder_wrapper)
