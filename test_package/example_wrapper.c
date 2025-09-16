// Copyright (c) 2024, Example C program for velodyne_decoder_wrapper
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file example_wrapper.c
 * @brief Example C program demonstrating velodyne_decoder_wrapper usage with VLP32C
 * 
 * This example shows how to use the C wrapper to decode Velodyne VLP32C packets
 * from a PCAP file.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pcap.h>

#include "velodyne_decoder_wrapper.h"
#include "pcd_writer.h"

void print_point(const velodyne_point_t* point) {
    printf("Point: x=%.3f, y=%.3f, z=%.3f, intensity=%.1f, "
           "time=%.6f, column=%u, ring=%u, return_type=%u\n",
           point->x, point->y, point->z, point->intensity,
           point->time, point->column, point->ring, point->return_type);
}

int process_pcap_file(const char* filename) {
    char errbuf[PCAP_ERRBUF_SIZE];
    pcap_t* pcap_handle;
    struct pcap_pkthdr header;
    const unsigned char* packet_data;
    int packet_count = 0;
    int velodyne_packets = 0;
    
    // Create PCD writer
    pcd_writer_t* pcd_writer = pcd_writer_create("./pcd_output");
    if (!pcd_writer) {
        fprintf(stderr, "Failed to create PCD writer\n");
        return 1;
    }
    
    if (!pcd_writer_initialize(pcd_writer)) {
        fprintf(stderr, "Failed to initialize PCD writer\n");
        pcd_writer_destroy(pcd_writer);
        return 1;
    }
    
    // Open PCAP file
    pcap_handle = pcap_open_offline(filename, errbuf);
    if (pcap_handle == NULL) {
        fprintf(stderr, "Error opening PCAP file %s: %s\n", filename, errbuf);
        return 1;
    }
    
    printf("Processing PCAP file: %s\n", filename);
    
    // Create configuration for VLP-32C
    velodyne_config_t config;
    if (!velodyne_config_create_default(VELODYNE_MODEL_VLP32C, &config)) {
        fprintf(stderr, "Failed to create default configuration\n");
        pcap_close(pcap_handle);
        return 1;
    }
    
    // Set cut_angle to 0 to start scan from azimuth 0 (like Python)
    // This ensures consistent scan boundary detection
    // config.cut_angle = 360.0f;
    
    printf("Model: %s\n", velodyne_model_to_string(config.model_id));
    printf("Range: %.1f - %.1f meters\n", config.min_range, config.max_range);
    printf("Azimuth: %u - %u (hundredths of degrees)\n", config.min_azimuth, config.max_azimuth);
    printf("\n");
    
    // Create stream decoder (like Python)
    velodyne_stream_decoder_t stream_decoder = velodyne_stream_decoder_create(&config);
    if (!stream_decoder) {
        fprintf(stderr, "Failed to create stream decoder\n");
        pcap_close(pcap_handle);
        return 1;
    }
    
    printf("Stream decoder created successfully\n");
    
    // Create point cloud
    velodyne_point_cloud_t* cloud = velodyne_point_cloud_create(VELODYNE_MAX_POINTS);
    if (!cloud) {
        fprintf(stderr, "Failed to create point cloud\n");
        velodyne_stream_decoder_destroy(stream_decoder);
        pcap_close(pcap_handle);
        return 1;
    }
    
    printf("Point cloud created with capacity: %zu points\n", cloud->capacity);
    printf("\nProcessing packets (stream decoder like Python)...\n");
    
    int scan_count = 0;
    
    // Process packets with stream decoder (like Python)
    while ((packet_data = pcap_next(pcap_handle, &header)) != NULL) {
        packet_count++;
        
        // Check if this is a Velodyne packet (UDP port 2368)
        if (header.caplen >= 42) { // Ethernet + IP + UDP headers
            // Check UDP destination port (bytes 36-37, big endian)
            uint16_t dest_port = (packet_data[36] << 8) | packet_data[37];
            if (dest_port == 2368) { // Velodyne port
                velodyne_packets++;
                
                // Extract Velodyne packet data (skip Ethernet + IP + UDP headers)
                if (header.caplen >= 42 + VELODYNE_PACKET_SIZE) {
                    velodyne_packet_t packet;
                    
                    // Set timestamp
                    packet.stamp.host_time = header.ts.tv_sec + header.ts.tv_usec / 1000000.0;
                    packet.stamp.device_time = packet.stamp.host_time;
                    
                    // Copy packet data
                    memcpy(packet.data, packet_data + 42, VELODYNE_PACKET_SIZE);
                    
                    // Decode packet with stream decoder (like Python)
                    velodyne_time_pair_t scan_time;
                    if (velodyne_stream_decoder_decode(stream_decoder, &packet, cloud, &scan_time)) {
                        // Scan is complete!
                        scan_count++;
                        size_t num_points = velodyne_point_cloud_size(cloud);
                        printf("Scan %d: Decoded %zu points\n", scan_count, num_points);
                        
                        // Write PCD file for this complete scan
                        pcd_writer_write_point_cloud(pcd_writer, cloud, scan_time.device_time);
                        
                        // Print first few points
                        size_t points_to_show = (num_points > 5) ? 5 : num_points;
                        
                        for (size_t i = 0; i < points_to_show; ++i) {
                            const velodyne_point_t* point = velodyne_point_cloud_get_point(cloud, i);
                            if (point) {
                                printf("  ");
                                print_point(point);
                            }
                        }
                        
                        if (num_points > 5) {
                            printf("  ... and %zu more points\n", num_points - 5);
                        }
                        printf("\n");
                        
                        // Clear cloud for next scan
                        velodyne_point_cloud_clear(cloud);
                    }
                }
            }
        }
        
        // // Process only first 10 scans for demo
        // if (scan_count >= 10) {
        //     break;
        // }
    }
    
    // Finish decoding any remaining packets (like Python)
    velodyne_time_pair_t scan_time;
    if (velodyne_stream_decoder_finish(stream_decoder, cloud, &scan_time)) {
        scan_count++;
        size_t num_points = velodyne_point_cloud_size(cloud);
        printf("Final scan %d: Decoded %zu points\n", scan_count, num_points);
        
        // Write PCD file for final scan
        pcd_writer_write_point_cloud(pcd_writer, cloud, scan_time.device_time);
        
        // Print first few points
        size_t points_to_show = (num_points > 5) ? 5 : num_points;
        
        for (size_t i = 0; i < points_to_show; ++i) {
            const velodyne_point_t* point = velodyne_point_cloud_get_point(cloud, i);
            if (point) {
                printf("  ");
                print_point(point);
            }
        }
        
        if (num_points > 5) {
            printf("  ... and %zu more points\n", num_points - 5);
        }
        printf("\n");
    }
    
    // Finish decoding any remaining packets (like Python's decoder.finish())
    velodyne_time_pair_t final_scan_time;
    if (velodyne_stream_decoder_finish(stream_decoder, cloud, &final_scan_time)) {
        size_t num_points = velodyne_point_cloud_size(cloud);
        if (num_points > 0) {
            scan_count++;
            printf("Final scan %d: Decoded %zu points\n", scan_count, num_points);
            
            // Write PCD file for final scan
            pcd_writer_write_point_cloud(pcd_writer, cloud, final_scan_time.host_time);
            
            // Print first few points
            size_t points_to_show = (num_points > 5) ? 5 : num_points;
            for (size_t i = 0; i < points_to_show; ++i) {
                const velodyne_point_t* point = velodyne_point_cloud_get_point(cloud, i);
                if (point) {
                    printf("  ");
                    print_point(point);
                }
            }
            if (num_points > 5) {
                printf("  ... and %zu more points\n", num_points - 5);
            }
            printf("\n");
        }
    }
    
    printf("Processed %d total packets, %d Velodyne packets, %d complete scans\n", packet_count, velodyne_packets, scan_count);
    
    // Get decoder information
    int model_id = velodyne_stream_decoder_get_model_id(stream_decoder);
    int return_mode = velodyne_stream_decoder_get_return_mode(stream_decoder);
    
    printf("\nStream Decoder Information:\n");
    printf("Detected Model ID: %d\n", model_id);
    printf("Detected Return Mode: %d\n", return_mode);
    
    if (model_id >= 0) {
        printf("Model Name: %s\n", velodyne_model_to_string((velodyne_model_id_t)model_id));
    }
    if (return_mode >= 0) {
        printf("Return Mode: %s\n", velodyne_return_mode_to_string((velodyne_return_mode_t)return_mode));
    }
    
    // Cleanup
    velodyne_point_cloud_destroy(cloud);
    velodyne_stream_decoder_destroy(stream_decoder);
    pcap_close(pcap_handle);
    pcd_writer_destroy(pcd_writer);
    
    printf("\nExample completed successfully\n");
    printf("PCD files saved to: ./pcd_output/\n");
    return 0;
}

int main(int argc, char* argv[]) {
    printf("Velodyne Decoder Wrapper Example\n");
    printf("================================\n\n");
    
    if (argc < 2) {
        printf("Usage: %s <pcap_file>\n", argv[0]);
        printf("Example: %s pcap/2025-09-09-11-09-26_Velodyne-VLP-32C-Data.pcap\n", argv[0]);
        return 1;
    }
    
    return process_pcap_file(argv[1]);
}