#ifndef PCD_WRITER_H
#define PCD_WRITER_H

#include <stdio.h>
#include <stdint.h>
#include "velodyne_decoder_wrapper.h" // For velodyne_point_cloud_t

#ifdef __cplusplus
extern "C" {
#endif

typedef struct pcd_writer_t pcd_writer_t;

pcd_writer_t* pcd_writer_create(const char* output_dir);
int pcd_writer_initialize(pcd_writer_t* writer);
void pcd_writer_write_point_cloud(pcd_writer_t* writer, const velodyne_point_cloud_t* cloud, double timestamp);
void pcd_writer_destroy(pcd_writer_t* writer);

#ifdef __cplusplus
}
#endif

#endif // PCD_WRITER_H
