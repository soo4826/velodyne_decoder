#!/usr/bin/env python3
"""
Pcap to UDP sender for Velodyne data (tcpreplay-like)
Reads pcap file and sends UDP packets to Velodyne receiver with accurate timing
"""

import socket
import time
import argparse
import sys
import os
from scapy.all import *
from scapy.layers.inet import IP, UDP
import threading
import signal

class PcapToUdpSender:
    def __init__(self, pcap_file, target_host="localhost", target_port=2368, 
                 replay_speed=1.0, loop=False, stats_interval=1.0, batch_size=1):
        self.pcap_file = pcap_file
        self.target_host = target_host
        self.target_port = target_port
        self.replay_speed = replay_speed
        self.loop = loop
        self.stats_interval = stats_interval
        self.batch_size = batch_size
        self.running = False
        self.packets = []
        self.stats = {
            'packets_sent': 0,
            'bytes_sent': 0,
            'start_time': None,
            'end_time': None,
            'last_stats_time': None,
            'last_packet_count': 0
        }
        self.sock = None
        
    def create_udp_socket(self):
        """Create UDP socket with optimizations"""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        
        # Set socket buffer sizes for better performance
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1024 * 1024)  # 1MB send buffer
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024 * 1024)  # 1MB receive buffer
        except:
            pass  # Ignore if not supported
            
        # Set socket to non-blocking for better control
        sock.setblocking(False)
        
        return sock
        
    def load_pcap(self):
        """Load and parse pcap file (tcpreplay style)"""
        print(f"Loading pcap file: {self.pcap_file}")
        
        try:
            # Read pcap file
            pcap_packets = rdpcap(self.pcap_file)
            print(f"Total packets in pcap: {len(pcap_packets)}")
            
            velodyne_count = 0
            for packet in pcap_packets:
                # Check if it's a UDP packet
                if UDP in packet:
                    udp_layer = packet[UDP]
                    
                    # Check if it's Velodyne port (typically 2368)
                    if udp_layer.dport == 2368 or udp_layer.sport == 2368:
                        # Extract payload
                        payload = bytes(udp_layer.payload)
                        
                        # Velodyne packet should be 1206 bytes
                        if len(payload) == 1206:
                            self.packets.append({
                                'data': payload,
                                'timestamp': packet.time,
                                'src_ip': packet[IP].src if IP in packet else "unknown",
                                'dst_ip': packet[IP].dst if IP in packet else "unknown"
                            })
                            velodyne_count += 1
                        else:
                            print(f"Warning: Skipping packet with size {len(payload)} bytes")
            
            print(f"Found {velodyne_count} Velodyne packets")
            
            if not self.packets:
                print("No Velodyne packets found!")
                return False
                
            # Sort packets by timestamp
            self.packets.sort(key=lambda x: x['timestamp'])
            return True
            
        except Exception as e:
            print(f"Error reading pcap file: {e}")
            return False
    
    def print_stats(self):
        """Print real-time statistics (tcpreplay style)"""
        if not self.stats['start_time']:
            return
            
        current_time = time.time()
        elapsed = current_time - self.stats['start_time']
        
        if elapsed > 0:
            current_rate = self.stats['packets_sent'] / elapsed
            recent_rate = (self.stats['packets_sent'] - self.stats['last_packet_count']) / (current_time - self.stats['last_stats_time']) if self.stats['last_stats_time'] else 0
            
            print(f"Processed: {self.stats['packets_sent']} packets "
                  f"({current_rate:.1f} pps, {recent_rate:.1f} recent pps)")
        
        self.stats['last_stats_time'] = current_time
        self.stats['last_packet_count'] = self.stats['packets_sent']
    
    def replay_packets(self):
        """Replay packets with accurate timing (tcpreplay style)"""
        if not self.packets:
            print("No packets to replay")
            return
            
        self.sock = self.create_udp_socket()
        self.running = True
        self.stats['start_time'] = time.time()
        self.stats['last_stats_time'] = self.stats['start_time']
        
        print(f"Replaying {len(self.packets)} packets to {self.target_host}:{self.target_port}")
        print(f"Speed: {self.replay_speed}x")
        print("Press Ctrl+C to stop")
        
        try:
            # Calculate time offset for first packet
            first_timestamp = self.packets[0]['timestamp']
            start_time = time.time()
            
            # Process packets in batches for better performance
            batch = []
            last_send_time = start_time
            
            for i, packet_info in enumerate(self.packets):
                if not self.running:
                    break
                
                # Calculate when this packet should be sent
                packet_time = packet_info['timestamp']
                time_since_first = packet_time - first_timestamp
                target_time = start_time + (time_since_first / self.replay_speed)
                
                # Add packet to batch
                batch.append(packet_info)
                
                # Send batch when it's time or batch is full
                current_time = time.time()
                should_send = (
                    len(batch) >= self.batch_size or
                    (target_time - current_time) <= 0 or
                    (current_time - last_send_time) >= 0.01  # Send at least every 10ms
                )
                
                if should_send:
                    # Send all packets in batch
                    for packet in batch:
                        try:
                            self.sock.sendto(packet['data'], (self.target_host, self.target_port))
                            self.stats['packets_sent'] += 1
                            self.stats['bytes_sent'] += len(packet['data'])
                        except socket.error as e:
                            if e.errno == socket.EWOULDBLOCK:
                                # Buffer full, wait a bit and retry
                                time.sleep(0.001)
                                try:
                                    self.sock.sendto(packet['data'], (self.target_host, self.target_port))
                                    self.stats['packets_sent'] += 1
                                    self.stats['bytes_sent'] += len(packet['data'])
                                except socket.error:
                                    print(f"Warning: Failed to send packet {i+1}")
                            else:
                                print(f"Error sending packet {i+1}: {e}")
                    
                    # Clear batch and update timing
                    batch = []
                    last_send_time = current_time
                    
                    # Check if we're falling behind
                    delay = target_time - current_time
                    if delay < -0.1:  # If we're more than 100ms behind
                        print(f"Warning: Falling behind by {-delay:.3f} seconds")
                
                # Print stats at intervals
                if (i + 1) % 100 == 0 or (current_time - self.stats['last_stats_time']) >= self.stats_interval:
                    self.print_stats()
            
            # Send any remaining packets in batch
            if batch:
                for packet in batch:
                    try:
                        self.sock.sendto(packet['data'], (self.target_host, self.target_port))
                        self.stats['packets_sent'] += 1
                        self.stats['bytes_sent'] += len(packet['data'])
                    except socket.error as e:
                        print(f"Error sending final packet: {e}")
                
        except KeyboardInterrupt:
            print("\nStopping replay...")
        except Exception as e:
            print(f"Error during replay: {e}")
        finally:
            if self.sock:
                self.sock.close()
            self.running = False
            self.stats['end_time'] = time.time()
            
    def print_final_stats(self):
        """Print final statistics (tcpreplay style)"""
        if not self.stats['start_time'] or not self.stats['end_time']:
            return
            
        total_time = self.stats['end_time'] - self.stats['start_time']
        packets_per_sec = self.stats['packets_sent'] / total_time if total_time > 0 else 0
        bytes_per_sec = self.stats['bytes_sent'] / total_time if total_time > 0 else 0
        
        print("\n" + "="*60)
        print("REPLAY STATISTICS")
        print("="*60)
        print(f"Packets sent: {self.stats['packets_sent']:,}")
        print(f"Bytes sent: {self.stats['bytes_sent']:,}")
        print(f"Total time: {total_time:.2f} seconds")
        print(f"Average rate: {packets_per_sec:.1f} packets/sec")
        print(f"Bandwidth: {bytes_per_sec/1024:.1f} KB/sec")
        print(f"Speed multiplier: {self.replay_speed}x")
        print("="*60)
    
    def run(self):
        """Main run method (tcpreplay style)"""
        # Load pcap file
        if not self.load_pcap():
            return False
            
        # Set up signal handler for graceful shutdown
        def signal_handler(signum, frame):
            print(f"\nReceived signal {signum}, stopping...")
            self.running = False
            
        signal.signal(signal.SIGINT, signal_handler)
        signal.signal(signal.SIGTERM, signal_handler)
        
        # Replay packets
        if self.loop:
            print("Loop mode enabled")
            while self.running:
                self.replay_packets()
                if self.running:
                    print("Restarting replay...")
                    time.sleep(0.5)
        else:
            self.replay_packets()
            
        # Print final statistics
        self.print_final_stats()
        return True

def main():
    parser = argparse.ArgumentParser(
        description='Velodyne pcap to UDP sender (tcpreplay-like)',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  %(prog)s data.pcap                    # Replay at normal speed
  %(prog)s data.pcap --speed 2.0       # Replay at 2x speed
  %(prog)s data.pcap --loop            # Loop replay
  %(prog)s data.pcap --host 192.168.1.100  # Send to specific host
        """
    )
    
    parser.add_argument('pcap_file', help='Path to pcap file')
    parser.add_argument('--host', default='localhost', 
                       help='Target host (default: localhost)')
    parser.add_argument('--port', type=int, default=2368, 
                       help='Target port (default: 2368)')
    parser.add_argument('--speed', type=float, default=1.0, 
                       help='Replay speed multiplier (default: 1.0)')
    parser.add_argument('--loop', action='store_true', 
                       help='Loop playback indefinitely')
    parser.add_argument('--stats-interval', type=float, default=1.0,
                       help='Statistics update interval in seconds (default: 1.0)')
    parser.add_argument('--batch-size', type=int, default=1,
                       help='Number of packets to send in each batch (default: 1)')
    
    args = parser.parse_args()
    
    # Check if pcap file exists
    if not os.path.exists(args.pcap_file):
        print(f"Error: Pcap file '{args.pcap_file}' not found")
        sys.exit(1)
    
    # Create sender and run
    sender = PcapToUdpSender(
        pcap_file=args.pcap_file,
        target_host=args.host,
        target_port=args.port,
        replay_speed=args.speed,
        loop=args.loop,
        stats_interval=args.stats_interval,
        batch_size=args.batch_size
    )
    
    try:
        success = sender.run()
        sys.exit(0 if success else 1)
    except KeyboardInterrupt:
        print("\nInterrupted by user")
        sender.running = False
        sender.print_final_stats()
        sys.exit(0)
    except Exception as e:
        print(f"Error: {e}")
        sys.exit(1)

if __name__ == '__main__':
    main()
