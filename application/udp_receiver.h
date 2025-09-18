#pragma once

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <time.h>

#include "velodyne_decoder_wrapper.h"

#ifdef __cplusplus
extern "C" {
#endif

// UDP Receiver structure
typedef struct udp_receiver_t udp_receiver_t;

// Callback function type for when a complete scan is received
typedef void (*udp_scan_callback_t)(const velodyne_point_cloud_t* cloud, double timestamp);

// Create and destroy UDP receiver
udp_receiver_t* udp_receiver_create(int port, velodyne_model_id_t model_id);
void udp_receiver_destroy(udp_receiver_t* receiver);

// Initialize and control UDP receiver
bool udp_receiver_initialize(udp_receiver_t* receiver);
void udp_receiver_start(udp_receiver_t* receiver);
void udp_receiver_stop(udp_receiver_t* receiver);
bool udp_receiver_is_running(udp_receiver_t* receiver);

// Set callback for scan data
void udp_receiver_set_scan_callback(udp_receiver_t* receiver, udp_scan_callback_t callback);

// Get statistics
void udp_receiver_get_stats(udp_receiver_t* receiver, 
                           int* packets_received, 
                           int* scans_completed, 
                           double* avg_scan_time);

#ifdef __cplusplus
}
#endif