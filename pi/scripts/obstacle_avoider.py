#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class ObstacleAvoider(Node):
    def __init__(self):
        super().__init__('obstacle_avoider')
        # Jarak (meter)
        self.declare_parameter('stop_dist', 0.30)      # di bawah ini mulai berbelok
        self.declare_parameter('clear_dist', 0.50)     # depan harus lebih dari ini baru lanjut maju
        self.declare_parameter('slow_dist', 0.60)      # di bawah ini melambat
        self.declare_parameter('rear_stop', 0.25)      # batas aman saat mundur
        self.declare_parameter('min_valid', 0.20)      # abaikan pembacaan lebih dekat dari ini
        # Kecepatan
        self.declare_parameter('forward_speed', 0.20)  # m/s
        self.declare_parameter('back_speed', 0.12)     # m/s
        self.declare_parameter('turn_speed', 2.4)      # rad/s
        self.declare_parameter('nudge', 0.15)          # faktor geseran halus saat melambat
        self.declare_parameter('turn_linear', 0.0)     # m/s maju saat berbelok (0 = putar di tempat)
        # Waktu (detik)
        self.declare_parameter('min_turn', 0.6)        # putaran minimal agar tidak bolak-balik
        self.declare_parameter('max_turn', 4.0)        # putar lebih lama dari ini dianggap terjebak
        self.declare_parameter('back_time', 1.0)       # lama mundur saat terjebak
        self.declare_parameter('scan_timeout', 1.0)    # berhenti bila tidak ada scan selama ini
        # Sudut (derajat)
        self.declare_parameter('front_deg', 30.0)      # setengah lebar sektor depan
        self.declare_parameter('side_deg', 90.0)       # batas sektor samping
        self.declare_parameter('rear_deg', 40.0)       # setengah lebar sektor belakang
        self.declare_parameter('angle_offset_deg', 180.0)

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(LaserScan, 'scan', self.cb_scan, qos_profile_sensor_data)
        self.create_timer(0.2, self.watchdog)

        self.state = 'FORWARD'
        self.state_t = self.get_clock().now()
        self.turn_dir = 1.0
        self.last_scan = None
        self.get_logger().info('Obstacle avoider v2 siap')

    def p(self, name):
        return self.get_parameter(name).value

    def set_state(self, state):
        self.state = state
        self.state_t = self.get_clock().now()

    def watchdog(self):
        if self.last_scan is None:
            return
        age = (self.get_clock().now() - self.last_scan).nanoseconds / 1e9
        if age > self.p('scan_timeout'):
            self.pub.publish(Twist())
            self.get_logger().warn('Tidak ada data /scan, robot berhenti',
                                   throttle_duration_sec=2.0)

    def sectors(self, msg):
        """Jarak minimum tiap sektor. Sudut 0 = depan robot, positif = kiri."""
        front = math.radians(self.p('front_deg'))
        side = math.radians(self.p('side_deg'))
        rear = math.radians(self.p('rear_deg'))
        offset = math.radians(self.p('angle_offset_deg'))
        min_valid = self.p('min_valid')

        d = {k: msg.range_max for k in ('front', 'left', 'right', 'rear')}
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < min_valid or r > msg.range_max:
                continue
            ang = msg.angle_min + i * msg.angle_increment - offset
            ang = math.atan2(math.sin(ang), math.cos(ang))
            if abs(ang) <= front:
                key = 'front'
            elif front < ang <= side:
                key = 'left'
            elif -side <= ang < -front:
                key = 'right'
            elif abs(ang) >= math.pi - rear:
                key = 'rear'
            else:
                continue
            if r < d[key]:
                d[key] = r
        return d

    def pick_dir(self, d):
        if d['left'] > d['right']:
            return 1.0
        if d['right'] > d['left']:
            return -1.0
        return self.turn_dir

    def decide(self, d):
        now = self.get_clock().now()
        t = (now - self.state_t).nanoseconds / 1e9
        stop, clear, slow = self.p('stop_dist'), self.p('clear_dist'), self.p('slow_dist')
        wt = self.p('turn_speed')
        cmd = Twist()

        if self.state == 'FORWARD':
            if d['front'] <= stop:
                self.turn_dir = self.pick_dir(d)
                self.set_state('TURN')
            else:
                vf = self.p('forward_speed')
                if d['front'] < slow:
                    cmd.linear.x = vf * (d['front'] - stop) / (slow - stop)
                    cmd.angular.z = self.p('nudge') * wt * (1.0 if d['left'] > d['right'] else -1.0)
                else:
                    cmd.linear.x = vf

        elif self.state == 'TURN':
            if d['front'] > clear and t > self.p('min_turn'):
                self.set_state('FORWARD')
            elif t > self.p('max_turn'):
                if d['rear'] > self.p('rear_stop'):
                    self.set_state('BACKUP')
                else:
                    self.turn_dir = -self.turn_dir
                    self.set_state('TURN')
            else:
                cmd.angular.z = wt * self.turn_dir
                cmd.linear.x = self.p('turn_linear')

        elif self.state == 'BACKUP':
            if t > self.p('back_time') or d['rear'] <= self.p('rear_stop'):
                self.turn_dir = -self.turn_dir
                self.set_state('TURN')
            else:
                cmd.linear.x = -self.p('back_speed')

        return cmd

    def cb_scan(self, msg):
        self.last_scan = self.get_clock().now()
        d = self.sectors(msg)
        cmd = self.decide(d)
        self.pub.publish(cmd)
        self.get_logger().info(
            f'{self.state} depan={d["front"]:.2f} kiri={d["left"]:.2f} '
            f'kanan={d["right"]:.2f} belakang={d["rear"]:.2f} '
            f'-> v={cmd.linear.x:.2f} w={cmd.angular.z:.2f}',
            throttle_duration_sec=0.5)


def main():
    rclpy.init()
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.pub.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
