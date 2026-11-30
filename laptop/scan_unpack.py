#!/usr/bin/env python3
"""Membongkar /scan_packed menjadi /scan_wifi (LaserScan) di laptop.

Stempel waktu diganti dengan jam laptop saat paket diterima, sehingga jam
Pi dan laptop tidak perlu sinkron untuk data scan. Nomor urut paket dipakai
untuk menghitung paket yang hilang di Wi-Fi.
"""
import struct
import time
import zlib

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt8MultiArray

MAGIC = 0x53
HEADER = '<BI6fH'
HSIZE = struct.calcsize(HEADER)
FRAME_ID = 'laser'


class ScanUnpack(Node):
    def __init__(self):
        super().__init__('scan_unpack')
        # keluaran lokal di laptop: reliable agar cocok dengan semua pelanggan
        qos_out = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=5)
        self.pub = self.create_publisher(LaserScan, 'scan_wifi', qos_out)
        self.create_subscription(UInt8MultiArray, 'scan_packed', self.cb,
                                 qos_profile_sensor_data)
        self.count = 0
        self.lost = 0
        self.bad = 0
        self.max_gap = 0.0
        self.last = None
        self.last_seq = None
        self.t0 = time.monotonic()
        self.create_timer(2.0, self.watch)
        self.get_logger().info('Scan unpack siap: /scan_packed -> /scan_wifi')

    def cb(self, msg):
        try:
            raw = zlib.decompress(bytes(msg.data))
            magic, seq, amin, amax, ainc, stime, rmin, rmax, n = struct.unpack_from(HEADER, raw, 0)
            if magic != MAGIC:
                self.bad += 1
                return
            vals = struct.unpack_from('<%dH' % n, raw, HSIZE)
        except (zlib.error, struct.error):
            self.bad += 1
            return

        if self.last_seq is not None:
            gap = (seq - self.last_seq) & 0xFFFFFFFF
            if 1 < gap < 1000:
                self.lost += gap - 1
        self.last_seq = seq

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = FRAME_ID
        scan.angle_min = amin
        scan.angle_max = amax
        scan.angle_increment = ainc
        scan.scan_time = stime
        scan.time_increment = stime / n if n else 0.0
        scan.range_min = rmin
        scan.range_max = rmax
        scan.ranges = [v * 0.001 if v else float('inf') for v in vals]
        self.pub.publish(scan)

        now = time.monotonic()
        if self.last is not None:
            self.max_gap = max(self.max_gap, now - self.last)
        self.last = now
        self.count += 1

    def watch(self):
        now = time.monotonic()
        if self.last is not None and now - self.last > 2.0:
            self.get_logger().warn('Tidak ada scan dari Pi lebih dari 2 detik',
                                   throttle_duration_sec=5.0)
        if now - self.t0 >= 10.0:
            total = self.count + self.lost
            persen = 100.0 * self.lost / total if total else 0.0
            self.get_logger().info(
                f'Terima {self.count / (now - self.t0):.1f} Hz, '
                f'hilang {persen:.1f}% ({self.lost} paket), '
                f'celah terpanjang {self.max_gap:.2f} s, rusak {self.bad}')
            self.count = 0
            self.lost = 0
            self.bad = 0
            self.max_gap = 0.0
            self.t0 = now


def main():
    rclpy.init()
    node = ScanUnpack()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
