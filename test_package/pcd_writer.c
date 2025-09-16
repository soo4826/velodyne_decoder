#include "pcd_writer.h"
#include <stdlib.h>
#include <errno.h>
#include <string.h>
#include <time.h>
#include <sys/stat.h>

// Internal structure for PCD writer
struct pcd_writer_t {
    char output_dir[256];
    int file_counter;
};

// Forward declarations
void pcd_writer_generate_filename(pcd_writer_t* writer, double timestamp, char* filename, size_t filename_size);
void pcd_writer_write_header(FILE* file, size_t point_count);
void pcd_writer_write_point(FILE* file, const velodyne_point_t* point);

pcd_writer_t* pcd_writer_create(const char* output_dir) {
    pcd_writer_t* writer = (pcd_writer_t*)malloc(sizeof(pcd_writer_t));
    if (!writer) {
        return NULL;
    }
    
    strncpy(writer->output_dir, output_dir, sizeof(writer->output_dir) - 1);
    writer->output_dir[sizeof(writer->output_dir) - 1] = '\0';
    writer->file_counter = 0;
    
    return writer;
}

void pcd_writer_destroy(pcd_writer_t* writer) {
    if (writer) {
        free(writer);
    }
}

int pcd_writer_initialize(pcd_writer_t* writer) {
    if (!writer) {
        return 0;
    }
    
    // Create output directory if it doesn't exist
    if (mkdir(writer->output_dir, 0755) != 0 && errno != EEXIST) {
        fprintf(stderr, "Error creating output directory: %s\n", strerror(errno));
        return 0;
    }
    
    printf("PCD output directory: %s\n", writer->output_dir);
    return 1;
}

void pcd_writer_write_point_cloud(pcd_writer_t* writer, const velodyne_point_cloud_t* cloud, double timestamp) {
    if (!writer || !cloud || velodyne_point_cloud_size(cloud) == 0) {
        return;
    }
    
    char filename[256];
    pcd_writer_generate_filename(writer, timestamp, filename, sizeof(filename));
    
    char filepath[512];
    snprintf(filepath, sizeof(filepath), "%s/%s", writer->output_dir, filename);
    
    FILE* file = fopen(filepath, "w");
    if (!file) {
        fprintf(stderr, "Error opening file for writing: %s\n", filepath);
        return;
    }
    
    // Write PCD header
    pcd_writer_write_header(file, velodyne_point_cloud_size(cloud));
    
    // Write points
    size_t num_points = velodyne_point_cloud_size(cloud);
    for (size_t i = 0; i < num_points; ++i) {
        const velodyne_point_t* point = velodyne_point_cloud_get_point(cloud, i);
        if (point) {
            pcd_writer_write_point(file, point);
        }
    }
    
    fclose(file);
    
    printf("Saved point cloud: %s (%zu points)\n", filename, num_points);
}

void pcd_writer_generate_filename(pcd_writer_t* writer, double timestamp, char* filename, size_t filename_size) {
    time_t time_t_val = (time_t)timestamp;
    struct tm* tm_info = localtime(&time_t_val);
    
    // Calculate milliseconds
    double ms = (timestamp - (double)time_t_val) * 1000.0;
    
    snprintf(filename, filename_size, 
             "velodyne_%04d%02d%02d_%02d%02d%02d_%03d_%06d.pcd",
             tm_info->tm_year + 1900, tm_info->tm_mon + 1, tm_info->tm_mday,
             tm_info->tm_hour, tm_info->tm_min, tm_info->tm_sec,
             (int)ms, writer->file_counter++);
}

void pcd_writer_write_header(FILE* file, size_t point_count) {
    fprintf(file, "# .PCD v0.7 - Point Cloud Data file format\n");
    fprintf(file, "VERSION 0.7\n");
    fprintf(file, "FIELDS x y z intensity time column ring return_type\n");
    fprintf(file, "SIZE 4 4 4 4 4 2 2 1\n");
    fprintf(file, "TYPE F F F F F U U U\n");
    fprintf(file, "COUNT 1 1 1 1 1 1 1 1\n");
    fprintf(file, "WIDTH %zu\n", point_count);
    fprintf(file, "HEIGHT 1\n");
    fprintf(file, "VIEWPOINT 0 0 0 1 0 0 0\n");
    fprintf(file, "POINTS %zu\n", point_count);
    fprintf(file, "DATA ascii\n");
}

void pcd_writer_write_point(FILE* file, const velodyne_point_t* point) {
    fprintf(file, "%.6f %.6f %.6f %.1f %.6f %u %u %u\n",
            point->x, point->y, point->z, point->intensity,
            point->time, point->column, point->ring, (unsigned int)point->return_type);
}
