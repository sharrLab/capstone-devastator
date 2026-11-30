#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

class ScanWifiRelay(Node):
    def __init__(self):
        super().__init__('scan_wifi_relay')
        self.count = 0
        self.pub = self.create_publisher(LaserScan, '/scan_wifi', qos_profile_sensor_data)
        self.sub = self.create_subscription(
            LaserScan, '/scan', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        self.count += 1
        if self.count % 2 == 0:
            self.pub.publish(msg)

def main():
    rclpy.init()
    node = ScanWifiRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
