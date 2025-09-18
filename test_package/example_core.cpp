// Copyright (c) 2024, Example C++ program for velodyne_decoder
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file example_core.cpp
 * @brief Example C++ program demonstrating velodyne_decoder usage with VLP32C
 * 
 * This example shows how to use the C++ library to decode Velodyne VLP32C packets
 * from a PCAP file.
 */

#include <iostream>
#include <iomanip>
#include <fstream>
#include <filesystem>
#include <chrono>
#include <pcap.h>

#include <velodyne_decoder/config.h>
#include <velodyne_decoder/scan_decoder.h>
#include <velodyne_decoder/stream_decoder.h>
#include <velodyne_decoder/types.h>

namespace fs = std::filesystem;

void print_point(const velodyne_decoder::VelodynePoint& point) {
    std::cout << "Point: x=" << std::fixed << std::setprecision(3) << point.x 
              << ", y=" << point.y << ", z=" << point.z 
              << ", intensity=" << std::setprecision(1) << point.intensity
              << ", time=" << std::setprecision(6) << point.time
              << ", column=" << point.column << ", ring=" << static_cast<int>(point.ring)
              << ", return_type=" << static_cast<int>(point.return_type) << std::endl;
}

std::string generate_pcd_filename(double timestamp, int file_counter) {
    auto t = static_cast<time_t>(timestamp);
    auto ms = static_cast<int>((timestamp - t) * 1000.0);
    auto tm_info = *std::gmtime(&t);
    
    std::ostringstream oss;
    oss << "velodyne_" 
        << std::setfill('0') << std::setw(4) << (tm_info.tm_year + 1900)
        << std::setw(2) << (tm_info.tm_mon + 1)
        << std::setw(2) << tm_info.tm_mday << "_"
        << std::setw(2) << tm_info.tm_hour
        << std::setw(2) << tm_info.tm_min
        << std::setw(2) << tm_info.tm_sec << "_"
        << std::setw(3) << ms << "_"
        << std::setw(6) << file_counter << ".pcd";
    return oss.str();
}

void save_pcd(const velodyne_decoder::PointCloud& cloud, const std::string& filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return;
    }
    
    file << "# .PCD v0.7 - Point Cloud Data file format\n";
    file << "VERSION 0.7\n";
    file << "FIELDS x y z intensity time column ring return_type\n";
    file << "SIZE 4 4 4 4 4 2 2 1\n";
    file << "TYPE F F F F F U U U\n";
    file << "COUNT 1 1 1 1 1 1 1 1\n";
    file << "WIDTH " << cloud.size() << "\n";
    file << "HEIGHT 1\n";
    file << "VIEWPOINT 0 0 0 1 0 0 0\n";
    file << "POINTS " << cloud.size() << "\n";
    file << "DATA ascii\n";
    
    for (const auto& point : cloud) {
        file << std::fixed << std::setprecision(6) << point.x << " " << point.y << " " << point.z << " "
             << std::setprecision(1) << point.intensity << " "
             << std::setprecision(6) << point.time << " "
             << point.column << " " << static_cast<int>(point.ring) << " " << static_cast<int>(point.return_type) << "\n";
    }
    
    file.close();
}

int process_pcap_file(const char* filename) {
    char errbuf[PCAP_ERRBUF_SIZE];
    pcap_t* pcap_handle;
    struct pcap_pkthdr header;
    const unsigned char* packet_data;
    int packet_count = 0;
    int velodyne_packets = 0;
    
    // Create output directory
    fs::create_directories("./pcd_cpp");
    
    // Open PCAP file
    pcap_handle = pcap_open_offline(filename, errbuf);
    if (pcap_handle == nullptr) {
        std::cerr << "Error opening PCAP file " << filename << ": " << errbuf << std::endl;
        return 1;
    }
    
    std::cout << "Processing PCAP file: " << filename << std::endl;
    
    // Create configuration for VLP-32C
  velodyne_decoder::Config config;
    config.model = velodyne_decoder::ModelId::VLP32C;
    config.min_range = 0.1f;
    config.max_range = 200.0f;
    config.min_angle = 0.0f;
    config.max_angle = 360.0f;
    config.timestamp_first_packet = false;
    config.cut_angle = std::nullopt; // Auto-detect
    
    std::cout << "Model: VLP-32C" << std::endl;
    std::cout << "Range: " << config.min_range << " - " << config.max_range << " meters" << std::endl;
    std::cout << "Angle: " << config.min_angle << " - " << config.max_angle << " degrees" << std::endl;
    std::cout << std::endl;
    
    // Create stream decoder
  velodyne_decoder::StreamDecoder stream_decoder(config);
    std::cout << "Stream decoder created successfully" << std::endl;
    
    // Create point cloud
    velodyne_decoder::PointCloud cloud;
    cloud.reserve(65536);
    
    std::cout << "Point cloud created with capacity: 65536 points" << std::endl;
    std::cout << std::endl << "Processing packets (stream decoder like Python)..." << std::endl;
    
    // Process multiple frames and measure each frame's processing time
    std::vector<double> frame_times;
    int scan_count = 0;
    
    // Process packets with stream decoder
    while ((packet_data = pcap_next(pcap_handle, &header)) != nullptr) {
        packet_count++;
        
        // Check if this is a Velodyne packet (UDP port 2368)
        if (header.caplen >= 42) { // Ethernet + IP + UDP headers
            // Check UDP destination port (bytes 36-37, big endian)
            uint16_t dest_port = (packet_data[36] << 8) | packet_data[37];
            if (dest_port == 2368) { // Velodyne port
                velodyne_packets++;
                
                // Extract Velodyne packet data (skip Ethernet + IP + UDP headers)
                if (header.caplen >= 42 + velodyne_decoder::PACKET_SIZE) {
                    // Create timestamp
                    double host_time = header.ts.tv_sec + header.ts.tv_usec / 1000000.0;
                    
                    // Copy packet data first
                    velodyne_decoder::RawPacketData data;
                    std::memcpy(data.data(), packet_data + 42, velodyne_decoder::PACKET_SIZE);
                    
                    // Create Velodyne packet with device time from packet data
                    velodyne_decoder::TimePair stamp(host_time, data);
                    velodyne_decoder::VelodynePacket packet(stamp, data);
                    
                    // Start timing for this packet
                    auto packet_start_time = std::chrono::high_resolution_clock::now();
                    
                    // Decode packet with stream decoder
                    auto result = stream_decoder.decode(packet);
                    if (result.has_value()) {
                        // Scan is complete!
                        scan_count++;
                        const auto& [scan_time, scan_cloud] = result.value();
                        
                        // End timing for this packet
                        auto packet_end_time = std::chrono::high_resolution_clock::now();
                        auto packet_duration = std::chrono::duration_cast<std::chrono::microseconds>(packet_end_time - packet_start_time);
                        frame_times.push_back(packet_duration.count());
                        
                        std::cout << "Scan " << scan_count << ": Decoded " << scan_cloud.size() << " points (" << packet_duration.count() << " μs)" << std::endl;
                        
                        // Write PCD file for this complete scan
                        std::string pcd_filename = generate_pcd_filename(scan_time.host, scan_count - 1);
                        std::string pcd_path = "./pcd_cpp/" + pcd_filename;
                        save_pcd(scan_cloud, pcd_path);
                        std::cout << "Saved point cloud: " << pcd_filename << " (" << scan_cloud.size() << " points)" << std::endl;
                        
                        // Print first few points
                        size_t points_to_show = (scan_cloud.size() > 5) ? 5 : scan_cloud.size();
                        for (size_t i = 0; i < points_to_show; ++i) {
                            std::cout << "  ";
                            print_point(scan_cloud[i]);
                        }
                        
                        if (scan_cloud.size() > 5) {
                            std::cout << "  ... and " << (scan_cloud.size() - 5) << " more points" << std::endl;
                        }
                        std::cout << std::endl;
                        
                        // Process only first 10 scans for demo
                        // if (scan_count >= 10) {
                        //     break;
                        // }
                    }
                }
            }
        }
    }
    
    // Finish decoding any remaining packets
    auto final_result = stream_decoder.finish();
    if (final_result.has_value()) {
        scan_count++;
        const auto& [scan_time, scan_cloud] = final_result.value();
        if (!scan_cloud.empty()) {
            std::cout << "Final scan " << scan_count << ": Decoded " << scan_cloud.size() << " points" << std::endl;
            
            // Write PCD file for final scan
            std::string pcd_filename = generate_pcd_filename(scan_time.host, scan_count - 1);
            std::string pcd_path = "./pcd_cpp/" + pcd_filename;
            save_pcd(scan_cloud, pcd_path);
            std::cout << "Saved point cloud: " << pcd_filename << " (" << scan_cloud.size() << " points)" << std::endl;
            
            // Print first few points
            size_t points_to_show = (scan_cloud.size() > 5) ? 5 : scan_cloud.size();
            for (size_t i = 0; i < points_to_show; ++i) {
                std::cout << "  ";
                print_point(scan_cloud[i]);
            }
            
            if (scan_cloud.size() > 5) {
                std::cout << "  ... and " << (scan_cloud.size() - 5) << " more points" << std::endl;
            }
            std::cout << std::endl;
        }
    }
    
    // Calculate statistics
    double avg_decode_time = 0.0;
    double min_decode_time = frame_times[0];
    double max_decode_time = frame_times[0];
    
    for (double time : frame_times) {
        avg_decode_time += time;
        if (time < min_decode_time) min_decode_time = time;
        if (time > max_decode_time) max_decode_time = time;
    }
    if (!frame_times.empty()) {
        avg_decode_time /= frame_times.size();
    }
    
    std::cout << "Processed " << packet_count << " total packets, " << velodyne_packets 
              << " Velodyne packets, " << scan_count << " complete scans" << std::endl;
    std::cout << "Frame processing time: avg=" << avg_decode_time << " μs, min=" << min_decode_time << " μs, max=" << max_decode_time << " μs" << std::endl;
    
    // Cleanup
    pcap_close(pcap_handle);
    
    std::cout << std::endl << "Example completed successfully" << std::endl;
    std::cout << "PCD files saved to: ./pcd_cpp/" << std::endl;
    return 0;
}

int main(int argc, char* argv[]) {
    std::cout << "Velodyne Decoder C++ Example" << std::endl;
    std::cout << "=============================" << std::endl << std::endl;
    
    if (argc < 2) {
        std::cout << "Usage: " << argv[0] << " <pcap_file>" << std::endl;
        std::cout << "Example: " << argv[0] << " pcap/2025-09-09-11-09-26_Velodyne-VLP-32C-Data.pcap" << std::endl;
        return 1;
    }
    
    return process_pcap_file(argv[1]);
}
