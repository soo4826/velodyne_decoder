import velodyne_decoder as vd
import os
import time

def generate_pcd_filename(timestamp, file_counter):
    """
    Generate a PCD filename based on timestamp and file counter.
    Format: velodyne_YYYYMMDD_HHMMSS_mmm_counter.pcd
    """
    import time
    t = int(timestamp)
    ms = int((timestamp - t) * 1000.0)
    tm_info = time.gmtime(t)
    return "velodyne_{:04d}{:02d}{:02d}_{:02d}{:02d}{:02d}_{:03d}_{:06d}.pcd".format(
        tm_info.tm_year, tm_info.tm_mon, tm_info.tm_mday,
        tm_info.tm_hour, tm_info.tm_min, tm_info.tm_sec,
        ms, file_counter
    )


def save_pcd(cloud, filename):
    header = """# .PCD v0.7 - Point Cloud Data file format
VERSION 0.7
FIELDS x y z intensity time column ring return_type
SIZE 4 4 4 4 4 2 2 1
TYPE F F F F F U U U
COUNT 1 1 1 1 1 1 1 1
WIDTH {point_count}
HEIGHT 1
VIEWPOINT 0 0 0 1 0 0 0
POINTS {point_count}
DATA ascii
"""
    with open(filename, 'w') as f:
        f.write(header.format(point_count=len(cloud)))
        for point in cloud:
            # fprintf(file, "%.6f %.6f %.6f %.1f %.6f %u %u %u\n",
            f.write(f"{point[0]:.6f} {point[1]:.6f} {point[2]:.6f} {point[3]:.1f} {point[4]:.6f} {int(point[5])} {int(point[6])} {int(point[7])}\n")


# For Debugging (timestamp issue)
pcap_file = 'pcap/2025-09-09-11-09-26_Velodyne-VLP-32C-Data.pcap'
cloud_arrays = []
cloud_stamps = []
for stamp, points in vd.read_pcap(pcap_file):
    cloud_arrays.append(points)
    cloud_stamps.append(stamp)

# Save each scan as pcd
os.makedirs('build/pcd_py', exist_ok=True)
for i, cloud in enumerate(cloud_arrays):
    if i == 1:
        break
    print(cloud_stamps[i].host, cloud_stamps[i].device)
    time_str = generate_pcd_filename(cloud_stamps[i].host, i)
    save_pcd(cloud, f'build/pcd_py/{time_str}')
