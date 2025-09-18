// Copyright (c) 2024, C Wrapper for velodyne_decoder
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file velodyne_decoder_wrapper.h
 * @brief C wrapper for velodyne_decoder library
 * 
 * This header provides a C interface to the velodyne_decoder library,
 * removing dependencies on YAML by using built-in calibrations.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// Constants
#define VELODYNE_PACKET_SIZE 1206
#define VELODYNE_TELEMETRY_PACKET_SIZE 512
#define VELODYNE_MAX_POINTS 65536

// Model IDs
typedef enum {
    VELODYNE_MODEL_HDL64E_S1 = 1,
    VELODYNE_MODEL_HDL64E_S2 = 2,
    VELODYNE_MODEL_HDL64E_S3 = 3,
    VELODYNE_MODEL_HDL32E = 4,
    VELODYNE_MODEL_VLP32A = 5,
    VELODYNE_MODEL_VLP32B = 6,
    VELODYNE_MODEL_VLP32C = 7,
    VELODYNE_MODEL_VLP16 = 8,
    VELODYNE_MODEL_PUCK_LITE = 9,
    VELODYNE_MODEL_PUCK_HIRES = 10,
    VELODYNE_MODEL_VLS128 = 11,
    VELODYNE_MODEL_ALPHA_PRIME = 12
} velodyne_model_id_t;

// Return modes
typedef enum {
    VELODYNE_RETURN_STRONGEST = 1,
    VELODYNE_RETURN_LAST = 2,
    VELODYNE_RETURN_BOTH = 3
} velodyne_return_mode_t;

// Point structure
typedef struct velodyne_point_t {
    float x, y, z;           // 3D coordinates
    float intensity;         // Intensity value
    float time;              // Time offset
    uint16_t column;         // Column number
    uint8_t ring;            // Ring number
    uint8_t return_type;     // Return mode
} velodyne_point_t;

// Point cloud structure
typedef struct velodyne_point_cloud_t {
    velodyne_point_t* points;
    size_t num_points;
    size_t capacity;
} velodyne_point_cloud_t;

// Time pair structure
typedef struct velodyne_time_pair_t {
    double host_time;    // Time of arrival at host
    double device_time;  // Device timestamp
} velodyne_time_pair_t;

// Packet structure
typedef struct velodyne_packet_t {
    velodyne_time_pair_t stamp;
    uint8_t data[VELODYNE_PACKET_SIZE];
} velodyne_packet_t;

// Configuration structure
typedef struct velodyne_config_t {
    velodyne_model_id_t model_id;
    float min_range;
    float max_range;
    uint16_t min_azimuth;
    uint16_t max_azimuth;
    bool timestamp_first_packet;
    float cut_angle;  // Scan cut angle in degrees (0-360), -1 for auto-detection
} velodyne_config_t;

// Opaque handles
typedef void* velodyne_decoder_t;
typedef void* velodyne_scan_decoder_t;
typedef void* velodyne_stream_decoder_t;
typedef void* velodyne_scan_batcher_t;

// Decoder functions
velodyne_decoder_t velodyne_decoder_create(const velodyne_config_t* config);
void velodyne_decoder_destroy(velodyne_decoder_t decoder);
bool velodyne_decoder_unpack(velodyne_decoder_t decoder,
                            const velodyne_packet_t* packet,
                            velodyne_point_cloud_t* cloud);
int velodyne_decoder_get_model_id(velodyne_decoder_t decoder);
int velodyne_decoder_get_return_mode(velodyne_decoder_t decoder);

// Scan decoder functions
velodyne_scan_decoder_t velodyne_scan_decoder_create(const velodyne_config_t* config);
void velodyne_scan_decoder_destroy(velodyne_scan_decoder_t decoder);
bool velodyne_scan_decoder_decode(velodyne_scan_decoder_t decoder,
                                 const velodyne_packet_t* packets,
                                 size_t num_packets,
                                 velodyne_point_cloud_t* cloud,
                                 velodyne_time_pair_t* scan_time);
int velodyne_scan_decoder_get_model_id(velodyne_scan_decoder_t decoder);
int velodyne_scan_decoder_get_return_mode(velodyne_scan_decoder_t decoder);

// Stream decoder functions
velodyne_stream_decoder_t velodyne_stream_decoder_create(const velodyne_config_t* config);
void velodyne_stream_decoder_destroy(velodyne_stream_decoder_t decoder);
bool velodyne_stream_decoder_decode(velodyne_stream_decoder_t decoder,
                                   const velodyne_packet_t* packet,
                                   velodyne_point_cloud_t* cloud,
                                   velodyne_time_pair_t* scan_time);
bool velodyne_stream_decoder_finish(velodyne_stream_decoder_t decoder,
                                   velodyne_point_cloud_t* cloud,
                                   velodyne_time_pair_t* scan_time);

// Scan batcher functions
velodyne_scan_batcher_t velodyne_scan_batcher_create(const velodyne_config_t* config);
void velodyne_scan_batcher_destroy(velodyne_scan_batcher_t batcher);
bool velodyne_scan_batcher_push(velodyne_scan_batcher_t batcher, const velodyne_packet_t* packet);
bool velodyne_scan_batcher_empty(velodyne_scan_batcher_t batcher);
size_t velodyne_scan_batcher_size(velodyne_scan_batcher_t batcher);
bool velodyne_scan_batcher_scan_complete(velodyne_scan_batcher_t batcher);
bool velodyne_scan_batcher_get_packets(velodyne_scan_batcher_t batcher, 
                                           velodyne_packet_t* output_buffer, 
                                           size_t buffer_size, 
                                           size_t* actual_count);
void velodyne_scan_batcher_reset(velodyne_scan_batcher_t batcher);
    
// Point cloud functions
velodyne_point_cloud_t* velodyne_point_cloud_create(size_t capacity);
void velodyne_point_cloud_destroy(velodyne_point_cloud_t* cloud);
void velodyne_point_cloud_clear(velodyne_point_cloud_t* cloud);
size_t velodyne_point_cloud_size(const velodyne_point_cloud_t* cloud);
const velodyne_point_t* velodyne_point_cloud_get_point(const velodyne_point_cloud_t* cloud, size_t index);

// Time conversion functions
double velodyne_get_packet_timestamp(const uint8_t* packet_data, double reference_time);

// Utility functions
bool velodyne_config_create_default(velodyne_model_id_t model_id, velodyne_config_t* config);
const char* velodyne_model_to_string(velodyne_model_id_t model_id);
const char* velodyne_return_mode_to_string(velodyne_return_mode_t return_mode);

#ifdef __cplusplus
}
#endif