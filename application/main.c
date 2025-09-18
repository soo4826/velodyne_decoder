#include "udp_receiver.h"
#include <signal.h>
#include <unistd.h>

// Global receiver instance for signal handling
static udp_receiver_t* g_receiver = NULL;

// Signal handler for graceful shutdown
void signal_handler(int sig) {
    printf("\nReceived signal %d, shutting down...\n", sig);
    if (g_receiver) {
        udp_receiver_stop(g_receiver);
    }
}

// Callback function for when a complete scan is received
void on_scan_received(const velodyne_point_cloud_t* cloud, double timestamp) {
    static int scan_count = 0;
    scan_count++;
    
    printf("Scan #%d: %zu points, timestamp: %.6f\n", 
           scan_count, cloud->num_points, timestamp);
    
    // Print first few points as example
    if (cloud->num_points > 0) {
        printf("  First point: (%.3f, %.3f, %.3f), intensity: %.1f\n",
               cloud->points[0].x, cloud->points[0].y, cloud->points[0].z,
               cloud->points[0].intensity);
        
        if (cloud->num_points > 1) {
            printf("  Last point: (%.3f, %.3f, %.3f), intensity: %.1f\n",
                   cloud->points[cloud->num_points-1].x, 
                   cloud->points[cloud->num_points-1].y, 
                   cloud->points[cloud->num_points-1].z,
                   cloud->points[cloud->num_points-1].intensity);
        }
    }
    
    printf("\n");
}

// Print statistics
void print_stats(udp_receiver_t* receiver) {
    int packets_received, scans_completed;
    double avg_scan_time;
    
    udp_receiver_get_stats(receiver, &packets_received, &scans_completed, &avg_scan_time);
    
    printf("Statistics:\n");
    printf("  Packets received: %d\n", packets_received);
    printf("  Scans completed: %d\n", scans_completed);
    printf("  Average scan time: %.2f μs\n", avg_scan_time);
}

int main(int argc, char* argv[]) {
    int port = 2368;  // Default Velodyne port
    velodyne_model_id_t model_id = VELODYNE_MODEL_VLP32C;  // Default model
    
    // Parse command line arguments
    if (argc > 1) {
        port = atoi(argv[1]);
    }
    if (argc > 2) {
        model_id = (velodyne_model_id_t)atoi(argv[2]);
    }
    
    printf("Velodyne UDP Receiver (C version)\n");
    printf("Port: %d, Model: %s\n", port, velodyne_model_to_string(model_id));
    printf("Press Ctrl+C to stop\n\n");
    
    // Set up signal handlers
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);
    
    // Create UDP receiver
    g_receiver = udp_receiver_create(port, model_id);
    if (!g_receiver) {
        fprintf(stderr, "Failed to create UDP receiver\n");
        return 1;
    }
    
    // Initialize receiver
    if (!udp_receiver_initialize(g_receiver)) {
        fprintf(stderr, "Failed to initialize UDP receiver\n");
        udp_receiver_destroy(g_receiver);
        return 1;
    }
    
    // Set scan callback
    udp_receiver_set_scan_callback(g_receiver, on_scan_received);
    
    // Start receiving
    udp_receiver_start(g_receiver);
    
    // Main loop - print statistics every 5 seconds
    int stats_counter = 0;
    while (udp_receiver_is_running(g_receiver)) {
        sleep(1);
        stats_counter++;
        
        if (stats_counter >= 5) {
            print_stats(g_receiver);
            stats_counter = 0;
        }
    }
    
    // Print final statistics
    printf("\nFinal statistics:\n");
    print_stats(g_receiver);
    
    // Clean up
    udp_receiver_destroy(g_receiver);
    
    printf("UDP receiver stopped.\n");
    return 0;
}
