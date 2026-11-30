#!/usr/bin/env python3
"""Memadatkan /scan menjadi satu paket kecil (/scan_packed) untuk dikirim lewat Wi-Fi."""
import array
import math
import struct
import time
import zlib

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt8MultiArray

MAGIC = 0x53
# magic, urutan, angle_min, angle_max, angle_increment, scan_time, range_min, range_max, jumlah titik
HEADER = '<BI6fH'


class ScanPack(Node):
    def __init__(self):
        super().__init__('scan_pack')
        self.pub = self.create_publisher(UInt8MultiArray, 'scan_packed',
                                         qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.cb, qos_profile_sensor_data)
        self.seq = 0
        self.count = 0
        self.nbytes = 0
        self.t0 = time.monotonic()
        self.get_logger().info('Scan pack siap: /scan -> /scan_packed')

    def cb(self, msg):
        vals = []
        for r in msg.ranges:
            if math.isfinite(r) and r > 0.0:
                vals.append(min(int(r * 1000.0 + 0.5), 65535))
            else:
                vals.append(0)
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        head = struct.pack(HEADER, MAGIC, self.seq, msg.angle_min, msg.angle_max,
                           msg.angle_increment, msg.scan_time,
                           msg.range_min, msg.range_max, len(vals))
        body = struct.pack('<%dH' % len(vals), *vals)
        blob = zlib.compress(head + body, 1)

        out = UInt8MultiArray()
        out.data = array.array('B', blob)
        self.pub.publish(out)

        self.count += 1
        self.nbytes += len(blob)
        now = time.monotonic()
        if now - self.t0 >= 10.0:
            self.get_logger().info(
                f'Kirim {self.count / (now - self.t0):.1f} Hz, '
                f'{self.nbytes / self.count:.0f} byte per scan, {len(vals)} titik')
            self.count = 0
            self.nbytes = 0
            self.t0 = now


def main():
    rclpy.init()
    node = ScanPack()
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
