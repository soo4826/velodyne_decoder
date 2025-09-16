// Copyright (c) 2024, C Wrapper for velodyne_decoder
// SPDX-License-Identifier: BSD-3-Clause

#include "velodyne_decoder_wrapper.h"
#include "velodyne_decoder/config.h"
#include "velodyne_decoder/packet_decoder.h"
#include "velodyne_decoder/scan_batcher.h"
#include "velodyne_decoder/scan_decoder.h"
#include "velodyne_decoder/stream_decoder.h"
#include "velodyne_decoder/types.h"

#include <cstring>
#include <memory>
#include <vector>
#include <span>

// Convert C model ID to C++ enum
static velodyne_decoder::ModelId convert_model_id(velodyne_model_id_t c_model) {
    switch (c_model) {
        case VELODYNE_MODEL_HDL64E_S1: return velodyne_decoder::ModelId::HDL64E_S1;
        case VELODYNE_MODEL_HDL64E_S2: return velodyne_decoder::ModelId::HDL64E_S2;
        case VELODYNE_MODEL_HDL64E_S3: return velodyne_decoder::ModelId::HDL64E_S3;
        case VELODYNE_MODEL_HDL32E: return velodyne_decoder::ModelId::HDL32E;
        case VELODYNE_MODEL_VLP32A: return velodyne_decoder::ModelId::VLP32A;
        case VELODYNE_MODEL_VLP32B: return velodyne_decoder::ModelId::VLP32B;
        case VELODYNE_MODEL_VLP32C: return velodyne_decoder::ModelId::VLP32C;
        case VELODYNE_MODEL_VLP16: return velodyne_decoder::ModelId::VLP16;
        case VELODYNE_MODEL_PUCK_LITE: return velodyne_decoder::ModelId::PuckLite;
        case VELODYNE_MODEL_PUCK_HIRES: return velodyne_decoder::ModelId::PuckHiRes;
        case VELODYNE_MODEL_VLS128: return velodyne_decoder::ModelId::VLS128;
        case VELODYNE_MODEL_ALPHA_PRIME: return velodyne_decoder::ModelId::AlphaPrime;
        default: return velodyne_decoder::ModelId::VLP32C; // Default to VLP32C
    }
}

// Convert C++ model ID to C enum
static velodyne_model_id_t convert_model_id_back(velodyne_decoder::ModelId cpp_model) {
    if (cpp_model == velodyne_decoder::ModelId::HDL64E_S1) return VELODYNE_MODEL_HDL64E_S1;
    if (cpp_model == velodyne_decoder::ModelId::HDL64E_S2) return VELODYNE_MODEL_HDL64E_S2;
    if (cpp_model == velodyne_decoder::ModelId::HDL64E_S3) return VELODYNE_MODEL_HDL64E_S3;
    if (cpp_model == velodyne_decoder::ModelId::HDL32E) return VELODYNE_MODEL_HDL32E;
    if (cpp_model == velodyne_decoder::ModelId::VLP32A) return VELODYNE_MODEL_VLP32A;
    if (cpp_model == velodyne_decoder::ModelId::VLP32B) return VELODYNE_MODEL_VLP32B;
    if (cpp_model == velodyne_decoder::ModelId::VLP32C) return VELODYNE_MODEL_VLP32C;
    if (cpp_model == velodyne_decoder::ModelId::VLP16 || cpp_model == velodyne_decoder::ModelId::PuckLite) return VELODYNE_MODEL_VLP16;
    if (cpp_model == velodyne_decoder::ModelId::PuckHiRes) return VELODYNE_MODEL_PUCK_HIRES;
    if (cpp_model == velodyne_decoder::ModelId::VLS128 || cpp_model == velodyne_decoder::ModelId::AlphaPrime) return VELODYNE_MODEL_VLS128;
    return VELODYNE_MODEL_VLP32C; // Default
}

// Convert C++ return mode to C enum
static velodyne_return_mode_t convert_return_mode(velodyne_decoder::ReturnMode cpp_mode) {
    switch (cpp_mode) {
        case velodyne_decoder::ReturnMode::STRONGEST: return VELODYNE_RETURN_STRONGEST;
        case velodyne_decoder::ReturnMode::LAST: return VELODYNE_RETURN_LAST;
        case velodyne_decoder::ReturnMode::BOTH: return VELODYNE_RETURN_BOTH;
        default: return VELODYNE_RETURN_STRONGEST;
    }
}

// Convert C config to C++ config
static velodyne_decoder::Config convert_config(const velodyne_config_t* c_config) {
    velodyne_decoder::Config cpp_config;
    cpp_config.model = convert_model_id(c_config->model_id);
    cpp_config.min_range = c_config->min_range;
    cpp_config.max_range = c_config->max_range;
    cpp_config.min_angle = c_config->min_azimuth / 100.0f; // Convert hundredths to degrees
    cpp_config.max_angle = c_config->max_azimuth / 100.0f; // Convert hundredths to degrees
    cpp_config.timestamp_first_packet = c_config->timestamp_first_packet;
    cpp_config.cut_angle = c_config->cut_angle; // Add cut_angle support
    return cpp_config;
}

// Convert C++ point to C point
static void convert_point(const velodyne_decoder::VelodynePoint& cpp_point, velodyne_point_t* c_point) {
    c_point->x = cpp_point.x;
    c_point->y = cpp_point.y;
    c_point->z = cpp_point.z;
    c_point->intensity = cpp_point.intensity;
    c_point->time = cpp_point.time;
    c_point->column = cpp_point.column;
    c_point->ring = cpp_point.ring;
    c_point->return_type = static_cast<uint8_t>(convert_return_mode(cpp_point.return_type));
}

// Convert C++ time pair to C time pair
static void convert_time_pair(const velodyne_decoder::TimePair& cpp_time, velodyne_time_pair_t* c_time) {
    c_time->host_time = cpp_time.host;
    c_time->device_time = cpp_time.device;
}

// C API Implementation

velodyne_decoder_t velodyne_decoder_create(const velodyne_config_t* config) {
    if (!config) return nullptr;
    
    try {
        velodyne_decoder::Config cpp_config = convert_config(config);
        auto decoder = new velodyne_decoder::PacketDecoder(cpp_config);
        return static_cast<velodyne_decoder_t>(decoder);
    } catch (...) {
        return nullptr;
    }
}

void velodyne_decoder_destroy(velodyne_decoder_t decoder) {
    if (decoder) {
        delete static_cast<velodyne_decoder::PacketDecoder*>(decoder);
    }
}

bool velodyne_decoder_unpack(velodyne_decoder_t decoder,
                            const velodyne_packet_t* packet,
                            velodyne_point_cloud_t* cloud) {
    if (!decoder || !packet || !cloud) return false;
    
    try {
        auto* cpp_decoder = static_cast<velodyne_decoder::PacketDecoder*>(decoder);
        
        // Convert C packet to C++ packet
        velodyne_decoder::TimePair cpp_stamp(packet->stamp.host_time, packet->stamp.device_time);
        velodyne_decoder::PacketView cpp_packet(cpp_stamp, std::span<const uint8_t, VELODYNE_PACKET_SIZE>(packet->data));
        
        // Create temporary C++ point cloud
        velodyne_decoder::PointCloud cpp_cloud;
        
        // Decode packet
        cpp_decoder->unpack(cpp_packet, cpp_stamp, cpp_cloud);
        
        // Convert points to C format
        if (cloud->capacity < cpp_cloud.size()) {
            return false; // Not enough capacity
        }
        
        cloud->num_points = cpp_cloud.size();
        for (size_t i = 0; i < cpp_cloud.size(); ++i) {
            convert_point(cpp_cloud[i], &cloud->points[i]);
        }
        
        return true;
    } catch (...) {
        return false;
    }
}

int velodyne_decoder_get_model_id(velodyne_decoder_t decoder) {
    if (!decoder) return -1;
    
    try {
        auto* cpp_decoder = static_cast<velodyne_decoder::PacketDecoder*>(decoder);
        auto model_id = cpp_decoder->modelId();
        if (model_id.has_value()) {
            return static_cast<int>(convert_model_id_back(model_id.value()));
        }
        return -1;
    } catch (...) {
        return -1;
    }
}

int velodyne_decoder_get_return_mode(velodyne_decoder_t decoder) {
    if (!decoder) return -1;
    
    try {
        auto* cpp_decoder = static_cast<velodyne_decoder::PacketDecoder*>(decoder);
        auto return_mode = cpp_decoder->returnMode();
        if (return_mode.has_value()) {
            return static_cast<int>(convert_return_mode(return_mode.value()));
        }
        return -1;
    } catch (...) {
        return -1;
    }
}

velodyne_scan_decoder_t velodyne_scan_decoder_create(const velodyne_config_t* config) {
    if (!config) return nullptr;
    
    try {
        velodyne_decoder::Config cpp_config = convert_config(config);
        auto decoder = new velodyne_decoder::ScanDecoder(cpp_config);
        return static_cast<velodyne_scan_decoder_t>(decoder);
    } catch (...) {
        return nullptr;
    }
}

void velodyne_scan_decoder_destroy(velodyne_scan_decoder_t decoder) {
    if (decoder) {
        delete static_cast<velodyne_decoder::ScanDecoder*>(decoder);
    }
}

bool velodyne_scan_decoder_decode(velodyne_scan_decoder_t decoder,
                                 const velodyne_packet_t* packets,
                                 size_t num_packets,
                                 velodyne_point_cloud_t* cloud,
                                 velodyne_time_pair_t* scan_time) {
    if (!decoder || !packets || !cloud || !scan_time) return false;
    
    try {
        auto* cpp_decoder = static_cast<velodyne_decoder::ScanDecoder*>(decoder);
        
        // Convert C packets to C++ packets
        std::vector<velodyne_decoder::VelodynePacket> cpp_packets;
        cpp_packets.reserve(num_packets);
        
        for (size_t i = 0; i < num_packets; ++i) {
            velodyne_decoder::TimePair cpp_stamp(packets[i].stamp.host_time, packets[i].stamp.device_time);
            velodyne_decoder::VelodynePacket cpp_packet(cpp_stamp, std::span<const uint8_t, VELODYNE_PACKET_SIZE>(packets[i].data));
            cpp_packets.push_back(cpp_packet);
        }
        
        // Decode scan
        auto [cpp_scan_time, cpp_cloud] = cpp_decoder->decode(cpp_packets);
        
        // Convert scan time
        convert_time_pair(cpp_scan_time, scan_time);
        
        // Convert points to C format
        if (cloud->capacity < cpp_cloud.size()) {
            return false; // Not enough capacity
        }
        
        cloud->num_points = cpp_cloud.size();
        for (size_t i = 0; i < cpp_cloud.size(); ++i) {
            convert_point(cpp_cloud[i], &cloud->points[i]);
        }
        
        return true;
    } catch (...) {
        return false;
    }
}

int velodyne_scan_decoder_get_model_id(velodyne_scan_decoder_t decoder) {
    if (!decoder) return -1;
    
    try {
        auto* cpp_decoder = static_cast<velodyne_decoder::ScanDecoder*>(decoder);
        auto model_id = cpp_decoder->modelId();
        if (model_id.has_value()) {
            return static_cast<int>(convert_model_id_back(model_id.value()));
        }
        return -1;
    } catch (...) {
        return -1;
    }
}

int velodyne_scan_decoder_get_return_mode(velodyne_scan_decoder_t decoder) {
    if (!decoder) return -1;
    
    try {
        auto* cpp_decoder = static_cast<velodyne_decoder::ScanDecoder*>(decoder);
        auto return_mode = cpp_decoder->returnMode();
        if (return_mode.has_value()) {
            return static_cast<int>(convert_return_mode(return_mode.value()));
        }
        return -1;
    } catch (...) {
        return -1;
    }
}

// Stream decoder functions
velodyne_stream_decoder_t velodyne_stream_decoder_create(const velodyne_config_t* config) {
    if (!config) return nullptr;
    
    try {
        velodyne_decoder::Config cpp_config = convert_config(config);
        auto decoder = new velodyne_decoder::StreamDecoder(cpp_config);
        return static_cast<velodyne_stream_decoder_t>(decoder);
    } catch (...) {
        return nullptr;
    }
}

void velodyne_stream_decoder_destroy(velodyne_stream_decoder_t decoder) {
    if (decoder) {
        delete static_cast<velodyne_decoder::StreamDecoder*>(decoder);
    }
}

bool velodyne_stream_decoder_decode(velodyne_stream_decoder_t decoder,
                                   const velodyne_packet_t* packet,
                                   velodyne_point_cloud_t* cloud,
                                   velodyne_time_pair_t* scan_time) {
    if (!decoder || !packet || !cloud || !scan_time) return false;
    
    try {
        auto* cpp_decoder = static_cast<velodyne_decoder::StreamDecoder*>(decoder);
        
        // Convert C packet to C++ packet
        velodyne_decoder::TimePair cpp_stamp(packet->stamp.host_time, packet->stamp.device_time);
        velodyne_decoder::VelodynePacket cpp_packet(cpp_stamp, std::span<const uint8_t, VELODYNE_PACKET_SIZE>(packet->data));
        
        // Decode packet
        auto result = cpp_decoder->decode(cpp_packet);
        
        if (result.has_value()) {
            // Convert scan time
            convert_time_pair(result->first, scan_time);
            
            // Convert points to C format
            if (cloud->capacity < result->second.size()) {
                return false; // Not enough capacity
            }
            
            cloud->num_points = result->second.size();
            for (size_t i = 0; i < result->second.size(); ++i) {
                convert_point(result->second[i], &cloud->points[i]);
            }
            
            return true;
        }
        
        return false;
    } catch (...) {
        return false;
    }
}

bool velodyne_stream_decoder_finish(velodyne_stream_decoder_t decoder,
                                   velodyne_point_cloud_t* cloud,
                                   velodyne_time_pair_t* scan_time) {
    if (!decoder || !cloud || !scan_time) return false;
    
    try {
        auto* cpp_decoder = static_cast<velodyne_decoder::StreamDecoder*>(decoder);
        
        // Finish decoding
        auto result = cpp_decoder->finish();
        
        if (result.has_value()) {
            // Convert scan time
            convert_time_pair(result->first, scan_time);
            
            // Convert points to C format
            if (cloud->capacity < result->second.size()) {
                return false; // Not enough capacity
            }
            
            cloud->num_points = result->second.size();
            for (size_t i = 0; i < result->second.size(); ++i) {
                convert_point(result->second[i], &cloud->points[i]);
            }
            
            return true;
        }
        
        return false;
    } catch (...) {
        return false;
    }
}

int velodyne_stream_decoder_get_model_id(velodyne_stream_decoder_t decoder) {
    if (!decoder) return -1;
    
    try {
        auto* cpp_decoder = static_cast<velodyne_decoder::StreamDecoder*>(decoder);
        // StreamDecoder doesn't have direct model ID access, return -1
        return -1;
    } catch (...) {
        return -1;
    }
}

int velodyne_stream_decoder_get_return_mode(velodyne_stream_decoder_t decoder) {
    if (!decoder) return -1;
    
    try {
        auto* cpp_decoder = static_cast<velodyne_decoder::StreamDecoder*>(decoder);
        // StreamDecoder doesn't have direct return mode access, return -1
        return -1;
    } catch (...) {
        return -1;
    }
}

// Scan batcher functions
velodyne_scan_batcher_t velodyne_scan_batcher_create(const velodyne_config_t* config) {
    if (!config) return nullptr;
    
    try {
        velodyne_decoder::Config cpp_config = convert_config(config);
        auto batcher = new velodyne_decoder::ScanBatcher<>(cpp_config);
        return static_cast<velodyne_scan_batcher_t>(batcher);
    } catch (...) {
        return nullptr;
    }
}

void velodyne_scan_batcher_destroy(velodyne_scan_batcher_t batcher) {
    if (batcher) {
        delete static_cast<velodyne_decoder::ScanBatcher<>*>(batcher);
    }
}

bool velodyne_scan_batcher_push(velodyne_scan_batcher_t batcher, const velodyne_packet_t* packet) {
    if (!batcher || !packet) return false;
    
    try {
        auto* cpp_batcher = static_cast<velodyne_decoder::ScanBatcher<>*>(batcher);
        
        // Convert C packet to C++ packet
        velodyne_decoder::TimePair cpp_stamp(packet->stamp.host_time, packet->stamp.device_time);
        velodyne_decoder::VelodynePacket cpp_packet(cpp_stamp, std::span<const uint8_t, VELODYNE_PACKET_SIZE>(packet->data));
        
        return cpp_batcher->push(cpp_packet);
    } catch (...) {
        return false;
    }
}

bool velodyne_scan_batcher_empty(velodyne_scan_batcher_t batcher) {
    if (!batcher) return true;
    
    try {
        auto* cpp_batcher = static_cast<velodyne_decoder::ScanBatcher<>*>(batcher);
        return cpp_batcher->empty();
    } catch (...) {
        return true;
    }
}

size_t velodyne_scan_batcher_size(velodyne_scan_batcher_t batcher) {
    if (!batcher) return 0;
    
    try {
        auto* cpp_batcher = static_cast<velodyne_decoder::ScanBatcher<>*>(batcher);
        return cpp_batcher->size();
    } catch (...) {
        return 0;
    }
}

bool velodyne_scan_batcher_scan_complete(velodyne_scan_batcher_t batcher) {
    if (!batcher) return false;
    
    try {
        auto* cpp_batcher = static_cast<velodyne_decoder::ScanBatcher<>*>(batcher);
        return cpp_batcher->scanComplete();
    } catch (...) {
        return false;
    }
}

const velodyne_packet_t* velodyne_scan_batcher_get_packets(velodyne_scan_batcher_t batcher) {
    if (!batcher) return nullptr;
    
    try {
        auto* cpp_batcher = static_cast<velodyne_decoder::ScanBatcher<>*>(batcher);
        auto packets = cpp_batcher->scanPackets();
        
        if (!packets || packets->empty()) {
            return nullptr;
        }
        
        // Convert C++ packets to C packets
        // Note: This is a simplified approach - in practice, you might want to store
        // the converted packets in a member variable to ensure they stay valid
        static std::vector<velodyne_packet_t> c_packets;
        c_packets.clear();
        c_packets.reserve(packets->size());
        
        for (const auto& cpp_packet : *packets) {
            velodyne_packet_t c_packet;
            c_packet.stamp.host_time = cpp_packet.stamp.host;
            c_packet.stamp.device_time = cpp_packet.stamp.device;
            memcpy(c_packet.data, cpp_packet.data.data(), VELODYNE_PACKET_SIZE);
            c_packets.push_back(c_packet);
        }
        
        return c_packets.data();
    } catch (...) {
        return nullptr;
    }
}

void velodyne_scan_batcher_reset(velodyne_scan_batcher_t batcher) {
    if (!batcher) return;
    
    try {
        auto* cpp_batcher = static_cast<velodyne_decoder::ScanBatcher<>*>(batcher);
        cpp_batcher->reset();
    } catch (...) {
        // Ignore errors
    }
}

velodyne_point_cloud_t* velodyne_point_cloud_create(size_t capacity) {
    if (capacity == 0) return nullptr;
    
    try {
        auto* cloud = new velodyne_point_cloud_t;
        cloud->points = new velodyne_point_t[capacity];
        cloud->num_points = 0;
        cloud->capacity = capacity;
        return cloud;
    } catch (...) {
        return nullptr;
    }
}

void velodyne_point_cloud_destroy(velodyne_point_cloud_t* cloud) {
    if (cloud) {
        delete[] cloud->points;
        delete cloud;
    }
}

void velodyne_point_cloud_clear(velodyne_point_cloud_t* cloud) {
    if (cloud) {
        cloud->num_points = 0;
    }
}

size_t velodyne_point_cloud_size(const velodyne_point_cloud_t* cloud) {
    return cloud ? cloud->num_points : 0;
}

const velodyne_point_t* velodyne_point_cloud_get_point(const velodyne_point_cloud_t* cloud, size_t index) {
    if (!cloud || index >= cloud->num_points) return nullptr;
    return &cloud->points[index];
}

bool velodyne_config_create_default(velodyne_model_id_t model_id, velodyne_config_t* config) {
    if (!config) return false;
    
    // Set default values based on model
    config->model_id = model_id;
    config->min_range = 0.1f;
    config->max_range = 200.0f;
    config->min_azimuth = 0;
    config->max_azimuth = 36000; // 360.00 degrees in hundredths
    config->timestamp_first_packet = false;
    config->cut_angle = -1.0f; // Auto-detect by default
    
    return true;
}

const char* velodyne_model_to_string(velodyne_model_id_t model_id) {
    switch (model_id) {
        case VELODYNE_MODEL_HDL64E_S1: return "HDL-64E S1";
        case VELODYNE_MODEL_HDL64E_S2: return "HDL-64E S2";
        case VELODYNE_MODEL_HDL64E_S3: return "HDL-64E S3";
        case VELODYNE_MODEL_HDL32E: return "HDL-32E";
        case VELODYNE_MODEL_VLP32A: return "VLP-32A";
        case VELODYNE_MODEL_VLP32B: return "VLP-32B";
        case VELODYNE_MODEL_VLP32C: return "VLP-32C";
        case VELODYNE_MODEL_VLP16: return "VLP-16";
        case VELODYNE_MODEL_PUCK_LITE: return "Puck Lite";
        case VELODYNE_MODEL_PUCK_HIRES: return "Puck Hi-Res";
        case VELODYNE_MODEL_VLS128: return "VLS-128";
        case VELODYNE_MODEL_ALPHA_PRIME: return "Alpha Prime";
        default: return "Unknown";
    }
}

const char* velodyne_return_mode_to_string(velodyne_return_mode_t return_mode) {
    switch (return_mode) {
        case VELODYNE_RETURN_STRONGEST: return "Strongest";
        case VELODYNE_RETURN_LAST: return "Last";
        case VELODYNE_RETURN_BOTH: return "Both";
        default: return "Unknown";
    }
}