# Velodyne Decoder C Wrapper

This directory contains a simplified C wrapper for the velodyne_decoder library that removes dependencies on GSL (Guidelines Support Library) and YAML-CPP, making it easier to integrate into C projects.

## Features

- **Simplified Dependencies**: No GSL or YAML dependencies
- **C Interface**: Clean C API for easy integration
- **Default Calibrations**: Built-in calibrations for common Velodyne models
- **Memory Management**: Automatic memory management for point clouds
- **Error Handling**: Comprehensive error checking and reporting

## Files

- `include/velodyne_decoder_wrapper.h` - C header file
- `src/velodyne_decoder_wrapper.cpp` - C wrapper implementation
- `CMakeLists_wrapper.txt` - CMake configuration for wrapper
- `example/example_wrapper.c` - Example C program
- `cmake/gsl_span_replacement.h.in` - GSL span replacement template

## Building

### Prerequisites

- CMake 3.15 or later
- C++17 compatible compiler
- No external dependencies (GSL and YAML removed)

### Build Steps

1. **Create build directory:**
   ```bash
   mkdir build_wrapper
   cd build_wrapper
   ```

2. **Configure with CMake:**
   ```bash
   # Use the minimal wrapper (recommended - no dependencies)
   cp ../CMakeLists_minimal.txt ./CMakeLists.txt
   cmake ..
   ```
   
   Or use the full wrapper (requires GSL/YAML removal):
   ```bash
   cp ../CMakeLists_wrapper.txt ./CMakeLists.txt
   cmake ..
   ```

3. **Build:**
   ```bash
   make -j4
   ```

4. **Install (optional):**
   ```bash
   make install
   ```

### Building Examples

To build the example program:

```bash
# Use minimal wrapper (recommended)
cp ../CMakeLists_minimal.txt ./CMakeLists.txt
cmake -DBUILD_EXAMPLES=ON ..
make example_wrapper
```

## Usage

### Basic Example

```c
#include "velodyne_decoder_wrapper.h"

int main() {
    // Create configuration
    velodyne_config_t config;
    velodyne_config_create_default(VELODYNE_MODEL_VLP16, &config);
    
    // Create decoder
    velodyne_decoder_t decoder = velodyne_decoder_create(&config);
    
    // Create point cloud
    velodyne_point_cloud_t* cloud = velodyne_point_cloud_create(10000);
    
    // Decode packet
    velodyne_packet_t packet;
    // ... fill packet data ...
    
    if (velodyne_decoder_unpack(decoder, &packet, cloud)) {
        printf("Decoded %zu points\n", velodyne_point_cloud_size(cloud));
        
        // Process points
        for (size_t i = 0; i < velodyne_point_cloud_size(cloud); ++i) {
            const velodyne_point_t* point = velodyne_point_cloud_get_point(cloud, i);
            printf("Point %zu: x=%.3f, y=%.3f, z=%.3f\n", 
                   i, point->x, point->y, point->z);
        }
    }
    
    // Cleanup
    velodyne_point_cloud_destroy(cloud);
    velodyne_decoder_destroy(decoder);
    
    return 0;
}
```

### Scan Decoding

```c
// Create scan decoder
velodyne_scan_decoder_t scan_decoder = velodyne_scan_decoder_create(&config);

// Decode multiple packets as a scan
velodyne_packet_t packets[10];
// ... fill packet array ...

velodyne_time_pair_t scan_time;
if (velodyne_scan_decoder_decode(scan_decoder, packets, 10, cloud, &scan_time)) {
    printf("Scan decoded: %zu points\n", velodyne_point_cloud_size(cloud));
}

velodyne_scan_decoder_destroy(scan_decoder);
```

## API Reference

### Data Structures

- `velodyne_point_t` - Individual 3D point with intensity and metadata
- `velodyne_point_cloud_t` - Collection of points with memory management
- `velodyne_packet_t` - Raw Velodyne packet data
- `velodyne_config_t` - Decoder configuration parameters

### Key Functions

- `velodyne_decoder_create()` - Create packet decoder
- `velodyne_decoder_unpack()` - Decode single packet
- `velodyne_scan_decoder_create()` - Create scan decoder
- `velodyne_scan_decoder_decode()` - Decode multiple packets as scan
- `velodyne_point_cloud_create()` - Create point cloud
- `velodyne_point_cloud_destroy()` - Destroy point cloud

## Supported Models

- HDL-64E S1/S2/S3
- HDL-32E
- VLP-32A/B/C
- VLP-16
- Puck Lite/Hi-Res
- VLS-128
- Alpha Prime

## Differences from Original Library

1. **No GSL Dependency**: Replaced `gsl::span` with simple C arrays
2. **No YAML Dependency**: Uses built-in default calibrations
3. **C Interface**: Clean C API instead of C++ classes
4. **Simplified Configuration**: Basic configuration without file parsing
5. **Memory Management**: Automatic memory management for C users

## Error Handling

All functions return appropriate error codes:
- `NULL` for failed object creation
- `false` for failed operations
- `-1` for invalid values

Always check return values before using created objects.

## Thread Safety

The wrapper is not thread-safe. If you need thread safety, create separate decoder instances for each thread.

## Memory Management

- Point clouds must be created with `velodyne_point_cloud_create()`
- Always call corresponding `destroy()` functions
- Point clouds have a fixed capacity set at creation time
- Use `velodyne_point_cloud_clear()` to reset point count without reallocating

## Performance Notes

- The wrapper adds minimal overhead over the original C++ library
- Point cloud capacity should be sized appropriately for your use case
- Consider reusing point clouds to avoid frequent allocation/deallocation
