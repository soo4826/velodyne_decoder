// UDP Receiver for Velodyne packets using stream decoder (like example_wrapper.c)

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <errno.h>
#include <pthread.h>
#include <time.h>
#include <sys/time.h>
#include <fcntl.h>

#include "velodyne_decoder_wrapper.h"
#include "udp_receiver.h"

// Internal structure for UDP receiver
struct udp_receiver_t {
    int socket_fd;
    int port;
    struct sockaddr_in server_addr;

    // Threading
    pthread_t receiver_thread;
    pthread_mutex_t mutex;
    volatile bool running;

    // Velodyne decoder (like example_wrapper.c)
    velodyne_stream_decoder_t stream_decoder;
    velodyne_point_cloud_t* point_cloud;
    velodyne_config_t config;

    // Statistics
    int packets_received;
    int scans_completed;
    double total_scan_time;

    // Callback
    udp_scan_callback_t scan_callback;
};

// Get current timestamp in seconds
static double get_current_timestamp() {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return tv.tv_sec + tv.tv_usec / 1000000.0;
}

// Forward declaration
static bool udp_receiver_receive_packet(udp_receiver_t* receiver);

// Receiver thread function
static void* receiver_thread_func(void* arg) {
    udp_receiver_t* receiver = (udp_receiver_t*)arg;
    
    while (receiver->running) {
        if (!udp_receiver_receive_packet(receiver)) {
            // No data available, sleep briefly to avoid busy waiting
            usleep(1000); // 1ms
        }
    }
    
    printf("Receiver thread exiting...\n");
    return NULL;
}

// Internal function to receive a single packet
static bool udp_receiver_receive_packet(udp_receiver_t* receiver) {
    uint8_t packet_data[VELODYNE_PACKET_SIZE];
    socklen_t addr_len = sizeof(receiver->server_addr);

    ssize_t bytes_received = recvfrom(receiver->socket_fd, packet_data, sizeof(packet_data),
                                    0, (struct sockaddr*)&receiver->server_addr, &addr_len);

    if (bytes_received < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return false; // No data available
        }
        fprintf(stderr, "Error receiving packet: %s (errno=%d)\n", strerror(errno), errno);
        return false;
    }

    if (bytes_received != sizeof(packet_data)) {
        fprintf(stderr, "Received incomplete packet: %zd bytes\n", bytes_received);
        return false;
    }

    pthread_mutex_lock(&receiver->mutex);
    receiver->packets_received++;
    pthread_mutex_unlock(&receiver->mutex);

    // Get current timestamp
    double timestamp = get_current_timestamp();

    // Create Velodyne packet structure (like example_wrapper.c)
    velodyne_packet_t packet;
    packet.stamp.host_time = timestamp;
    
    // Copy packet data first
    memcpy(packet.data, packet_data, VELODYNE_PACKET_SIZE);
    
    // Calculate device time from packet data (like example_wrapper.c)
    packet.stamp.device_time = velodyne_get_packet_timestamp(packet.data, packet.stamp.host_time);
    
    // Start timing before decode (like example_wrapper.c)
    clock_t packet_start_time = clock();
    
    // Decode packet with stream decoder (like example_wrapper.c)
    velodyne_time_pair_t scan_time;
    bool success = velodyne_stream_decoder_decode(receiver->stream_decoder, &packet, receiver->point_cloud, &scan_time);
    
    if (success) {
        // Scan is complete! (like example_wrapper.c)
        clock_t packet_end_time = clock();
        double decode_time = ((double)(packet_end_time - packet_start_time)) / CLOCKS_PER_SEC * 1000000.0; // Convert to microseconds
        
        pthread_mutex_lock(&receiver->mutex);
        receiver->scans_completed++;
        pthread_mutex_unlock(&receiver->mutex);
        
        size_t num_points = velodyne_point_cloud_size(receiver->point_cloud);
        
        pthread_mutex_lock(&receiver->mutex);
        receiver->total_scan_time += decode_time;
        pthread_mutex_unlock(&receiver->mutex);
        
        printf("Complete scan #%d: %zu points (%.2f μs)\n",
               receiver->scans_completed, num_points, decode_time);
        
        // Call callback if set
        if (receiver->scan_callback) {
            receiver->scan_callback(receiver->point_cloud, scan_time.host_time);
        }
        
        // Clear cloud for next scan (like example_wrapper.c)
        velodyne_point_cloud_clear(receiver->point_cloud);
    }

    return true;
}

// Create UDP receiver
udp_receiver_t* udp_receiver_create(int port, velodyne_model_id_t model_id) {
    udp_receiver_t* receiver = (udp_receiver_t*)calloc(1, sizeof(udp_receiver_t));
    if (!receiver) {
        return NULL;
    }
    
    receiver->socket_fd = -1;
    receiver->port = port;
    receiver->running = false;
    
    // Initialize mutex
    if (pthread_mutex_init(&receiver->mutex, NULL) != 0) {
        free(receiver);
        return NULL;
    }
    
    // Create default config
    if (!velodyne_config_create_default(model_id, &receiver->config)) {
        pthread_mutex_destroy(&receiver->mutex);
        free(receiver);
        return NULL;
    }
    
    // Create stream decoder and point cloud (like example_wrapper.c)
    receiver->stream_decoder = velodyne_stream_decoder_create(&receiver->config);
    if (!receiver->stream_decoder) {
        pthread_mutex_destroy(&receiver->mutex);
        free(receiver);
        return NULL;
    }
    
    receiver->point_cloud = velodyne_point_cloud_create(VELODYNE_MAX_POINTS);
    if (!receiver->point_cloud) {
        velodyne_stream_decoder_destroy(receiver->stream_decoder);
        pthread_mutex_destroy(&receiver->mutex);
        free(receiver);
        return NULL;
    }
    
    return receiver;
}

void udp_receiver_destroy(udp_receiver_t* receiver) {
    if (!receiver) return;
    
    udp_receiver_stop(receiver); // Ensure thread is stopped
    
    if (receiver->socket_fd >= 0) {
        close(receiver->socket_fd);
    }
    
    if (receiver->point_cloud) {
        velodyne_point_cloud_destroy(receiver->point_cloud);
    }
    
    if (receiver->stream_decoder) {
        velodyne_stream_decoder_destroy(receiver->stream_decoder);
    }
    
    pthread_mutex_destroy(&receiver->mutex);
    free(receiver);
}

bool udp_receiver_initialize(udp_receiver_t* receiver) {
    if (!receiver) return false;
    
    // Create UDP socket
    receiver->socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (receiver->socket_fd < 0) {
        fprintf(stderr, "Failed to create socket: %s\n", strerror(errno));
        return false;
    }
    
    // Set socket options
    int opt = 1;
    if (setsockopt(receiver->socket_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) < 0) {
        fprintf(stderr, "Failed to set socket options: %s\n", strerror(errno));
        close(receiver->socket_fd);
        receiver->socket_fd = -1;
        return false;
    }
    
    // Set socket to non-blocking mode for graceful shutdown
    int flags = fcntl(receiver->socket_fd, F_GETFL, 0);
    if (flags < 0 || fcntl(receiver->socket_fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        fprintf(stderr, "Failed to set socket to non-blocking: %s\n", strerror(errno));
        close(receiver->socket_fd);
        receiver->socket_fd = -1;
        return false;
    }
    
    // Bind socket
    receiver->server_addr.sin_family = AF_INET;
    receiver->server_addr.sin_addr.s_addr = INADDR_ANY;
    receiver->server_addr.sin_port = htons(receiver->port);
    
    if (bind(receiver->socket_fd, (struct sockaddr*)&receiver->server_addr, sizeof(receiver->server_addr)) < 0) {
        fprintf(stderr, "Failed to bind socket to port %d: %s\n", receiver->port, strerror(errno));
        close(receiver->socket_fd);
        receiver->socket_fd = -1;
        return false;
    }
    
    printf("UDP socket bound to port %d\n", receiver->port);
    printf("Socket FD: %d\n", receiver->socket_fd);
    
    return true;
}

void udp_receiver_start(udp_receiver_t* receiver) {
    if (!receiver || receiver->running) return;
    
    receiver->running = true;
    
    if (pthread_create(&receiver->receiver_thread, NULL, receiver_thread_func, receiver) != 0) {
        fprintf(stderr, "Failed to create receiver thread\n");
        receiver->running = false;
        return;
    }
    
    printf("Started receiving Velodyne packets...\n");
}

void udp_receiver_stop(udp_receiver_t* receiver) {
    if (!receiver || !receiver->running) return;
    
    printf("Stopping UDP receiver...\n");
    receiver->running = false;
    
    // Wait for thread to exit
    if (pthread_join(receiver->receiver_thread, NULL) != 0) {
        fprintf(stderr, "Failed to join receiver thread\n");
    }
    
    printf("Stopped receiving Velodyne packets.\n");
}

bool udp_receiver_is_running(udp_receiver_t* receiver) {
    if (!receiver) return false;
    return receiver->running;
}

void udp_receiver_set_scan_callback(udp_receiver_t* receiver, udp_scan_callback_t callback) {
    if (!receiver) return;
    receiver->scan_callback = callback;
}

void udp_receiver_get_stats(udp_receiver_t* receiver, int* packets_received, int* scans_completed, double* avg_scan_time) {
    if (!receiver || !packets_received || !scans_completed || !avg_scan_time) return;
    
    pthread_mutex_lock(&receiver->mutex);
    *packets_received = receiver->packets_received;
    *scans_completed = receiver->scans_completed;
    *avg_scan_time = (receiver->scans_completed > 0) ? (receiver->total_scan_time / receiver->scans_completed) : 0.0;
    pthread_mutex_unlock(&receiver->mutex);
}

void udp_receiver_print_detailed_stats(udp_receiver_t* receiver) {
    if (!receiver) return;
    
    int packets_received, scans_completed;
    double avg_scan_time;
    
    udp_receiver_get_stats(receiver, &packets_received, &scans_completed, &avg_scan_time);
    
    printf("\n=== UDP Receiver Statistics ===\n");
    printf("Packets received: %d\n", packets_received);
    printf("Scans completed: %d\n", scans_completed);
    printf("Average scan time: %.2f μs\n", avg_scan_time);
    printf("==============================\n");
}
