import velodyne_decoder as vd
import os
import time
import dpkt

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


def process_pcap_file(filename):
    """Process PCAP file using StreamDecoder directly (like C/C++)"""
    cloud_arrays = []
    cloud_stamps = []
    
    # Create configuration for VLP-32C (like C/C++)
    config = vd.Config()
    config.model = vd.Model.VLP32C
    # Use default calibration for VLP-32C
    
    # Create stream decoder (like C/C++)
    stream_decoder = vd.StreamDecoder(config)
    
    print("Processing PCAP file:", filename)
    print("Model: VLP-32C")
    print("Range: 0.1 - 120.0 meters")
    print("Azimuth: 0 - 36000 (hundredths of degrees)")
    print()
    print("Stream decoder created successfully")
    print()
    
    # Open PCAP file and process packets
    with open(filename, 'rb') as f:
        pcap_reader = dpkt.pcap.Reader(f)
        
        print("Processing packets (stream decoder like C/C++)...")
        
        # Process multiple frames and measure each frame's processing time
        frame_times = []
        packet_count = 0
        velodyne_packets = 0
        scan_count = 0
        
        for timestamp, buf in pcap_reader:
            packet_count += 1
            
            # Check if this is a Velodyne packet (UDP port 2368)
            try:
                eth = dpkt.ethernet.Ethernet(buf)
                if eth.type == dpkt.ethernet.ETH_TYPE_IP:
                    ip = eth.data
                    if ip.p == dpkt.ip.IP_PROTO_UDP:
                        udp = ip.data
                        if udp.dport == 2368:  # Velodyne port
                            velodyne_packets += 1
                            
                            # Extract Velodyne packet data
                            if len(udp.data) == vd.PACKET_SIZE:
                                # Create timestamp
                                host_time = timestamp
                                
                                # Start timing for this packet
                                packet_start_time = time.perf_counter()
                                
                                # Decode packet with stream decoder
                                result = stream_decoder.decode(host_time, udp.data)
                                
                                # End timing for this packet
                                packet_end_time = time.perf_counter()
                                packet_duration = (packet_end_time - packet_start_time) * 1000000  # Convert to microseconds
                                
                                if result is not None:
                                    scan_count += 1
                                    cloud_arrays.append(result[1])  # points
                                    cloud_stamps.append(result[0])  # stamp
                                    
                                    # Store timing only for completed scans
                                    frame_times.append(packet_duration)
                                    
                                    # Print timing for each completed scan
                                    print(f"Scan {scan_count}: Decoded {len(result[1])} points ({packet_duration:.0f} μs)")
                                    
                                    # Process only first 10 scans for demo
                                    # if scan_count >= 10:
                                    #     break
            except (dpkt.dpkt.UnpackError, AttributeError):
                continue
        
        # Calculate statistics
        if frame_times:
            avg_decode_time = sum(frame_times) / len(frame_times)
            min_decode_time = min(frame_times)
            max_decode_time = max(frame_times)
        else:
            avg_decode_time = min_decode_time = max_decode_time = 0.0
        
        print(f"Processed {packet_count} total packets, {velodyne_packets} Velodyne packets, {scan_count} complete scans")
        print(f"Frame processing time: avg={avg_decode_time:.2f} μs, min={min_decode_time:.2f} μs, max={max_decode_time:.2f} μs")
        
        return cloud_arrays, cloud_stamps

# Process PCAP file using StreamDecoder directly
pcap_file = 'pcap/2025-09-09-11-09-26_Velodyne-VLP-32C-Data.pcap'
cloud_arrays, cloud_stamps = process_pcap_file(pcap_file)

# Save each scan as pcd
os.makedirs('build/pcd_py', exist_ok=True)
for i, cloud in enumerate(cloud_arrays):
    time_str = generate_pcd_filename(cloud_stamps[i].host, i)
    save_pcd(cloud, f'build/pcd_py/{time_str}')
