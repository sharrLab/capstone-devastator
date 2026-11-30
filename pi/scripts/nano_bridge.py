#!/usr/bin/env python3
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32


class NanoBridge(Node):
    def __init__(self):
        super().__init__('nano_bridge')
        self.declare_parameter('port', '/dev/nano')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('wheel_separation', 0.17)  # meter
        self.declare_parameter('max_speed', 0.30)         # m/s yang dipetakan ke max_pwm
        self.declare_parameter('min_pwm', 130)
        self.declare_parameter('max_pwm', 250)
        self.declare_parameter('turn_pwm', 170)
        self.declare_parameter('trim_left', 1.0)
        self.declare_parameter('trim_right', 1.0)
        self.declare_parameter('spin_lin_thresh', 0.02)
        self.declare_parameter('spin_ang_thresh', 0.05)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('status_timeout', 2.0)     # detik tanpa status = peringatan
        self.declare_parameter('reconnect_period', 2.0)

        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baud').value
        self.sep = self.get_parameter('wheel_separation').value
        self.vmax = self.get_parameter('max_speed').value
        self.min_pwm = int(self.get_parameter('min_pwm').value)
        self.max_pwm = int(self.get_parameter('max_pwm').value)
        self.turn_pwm = int(self.get_parameter('turn_pwm').value)
        self.trim_l = self.get_parameter('trim_left').value
        self.trim_r = self.get_parameter('trim_right').value
        self.lin_th = self.get_parameter('spin_lin_thresh').value
        self.ang_th = self.get_parameter('spin_ang_thresh').value
        self.timeout = self.get_parameter('cmd_timeout').value
        self.status_timeout = self.get_parameter('status_timeout').value
        self.reconnect_period = self.get_parameter('reconnect_period').value

        self.left = 0
        self.right = 0
        self.last_sent = (None, None)
        self.last_cmd = self.get_clock().now()

        self.ser = None
        self.rx_buf = b''
        self.last_try = 0.0
        self.last_status = None
        self.link_ok = False
        self.last_flags = None

        self.pub_batt = self.create_publisher(Float32, 'battery_voltage', 10)
        self.create_subscription(Twist, 'cmd_vel', self.cb_cmd, 10)
        self.open_port()
        self.create_timer(0.05, self.send_loop)    # 20 Hz
        self.create_timer(0.02, self.read_loop)    # 50 Hz
        self.create_timer(1.0, self.check_link)    # 1 Hz
        self.get_logger().info(
            f'Bridge siap | port={self.port} PWM {self.min_pwm}-{self.max_pwm} '
            f'turn_pwm={self.turn_pwm} trim_left={self.trim_l} trim_right={self.trim_r}')

    # ----- Serial -----
    def open_port(self):
        self.last_try = time.monotonic()
        try:
            s = serial.Serial()
            s.port = self.port
            s.baudrate = self.baud
            s.timeout = 0
            s.write_timeout = 0.2
            s.dtr = False   # kurangi risiko ESP32 tereset atau masuk bootloader saat port dibuka
            s.rts = False
            s.open()
            time.sleep(2.0)  # beri waktu bila papan sempat reset
            s.reset_input_buffer()
            self.ser = s
            self.rx_buf = b''
            self.last_status = None
            self.link_ok = False
            self.get_logger().info(f'Terhubung ke {self.port}')
            return True
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self.get_logger().error(f'Gagal membuka {self.port}: {e}',
                                    throttle_duration_sec=5.0)
            return False

    def close_port(self):
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.link_ok = False

    def write_line(self, text):
        if self.ser is None:
            return
        try:
            self.ser.write((text + '\n').encode())
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'Gagal menulis ke serial: {e}', throttle_duration_sec=5.0)
            self.close_port()

    # ----- PWM -----
    def clamp_range(self, magnitude):
        if magnitude <= 0:
            return 0
        return max(self.min_pwm, min(self.max_pwm, int(round(magnitude))))

    def to_pwm(self, v):
        ratio = max(-1.0, min(1.0, v / self.vmax))
        if abs(ratio) < 0.01:
            return 0
        mag = self.min_pwm + abs(ratio) * (self.max_pwm - self.min_pwm)
        pwm = self.clamp_range(mag)
        return pwm if ratio > 0 else -pwm

    def apply_trim(self, pwm, trim):
        if pwm == 0:
            return 0
        mag = self.clamp_range(abs(pwm) * trim)
        return mag if pwm > 0 else -mag

    def cb_cmd(self, msg):
        v = msg.linear.x
        w = msg.angular.z

        if abs(v) < self.lin_th and abs(w) > self.ang_th:
            p = self.clamp_range(self.turn_pwm)
            if w > 0:      # belok kiri
                left, right = -p, p
            else:          # belok kanan
                left, right = p, -p
        else:
            left = self.to_pwm(v - w * self.sep / 2.0)
            right = self.to_pwm(v + w * self.sep / 2.0)

        self.left = self.apply_trim(left, self.trim_l)
        self.right = self.apply_trim(right, self.trim_r)
        self.last_cmd = self.get_clock().now()

    def send_loop(self):
        age = (self.get_clock().now() - self.last_cmd).nanoseconds / 1e9
        if age > self.timeout:
            self.left = 0
            self.right = 0

        if self.ser is None:
            if time.monotonic() - self.last_try >= self.reconnect_period:
                self.open_port()
            return

        self.write_line(f'M {self.left} {self.right}')

        if (self.left, self.right) != self.last_sent:
            self.get_logger().info(f'PWM kiri={self.left} kanan={self.right}')
            self.last_sent = (self.left, self.right)

    # ----- Status dari ESP32 -----
    def read_loop(self):
        if self.ser is None:
            return
        try:
            data = self.ser.read(512)
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'Gagal membaca serial: {e}', throttle_duration_sec=5.0)
            self.close_port()
            return
        if not data:
            return
        self.rx_buf += data
        if len(self.rx_buf) > 4096:
            self.rx_buf = self.rx_buf[-1024:]
        while b'\n' in self.rx_buf:
            line, self.rx_buf = self.rx_buf.split(b'\n', 1)
            self.handle_line(line.decode(errors='ignore').strip())

    def handle_line(self, line):
        if not line:
            return
        parts = line.split()
        if parts[0] == 'ST' and len(parts) == 7:
            try:
                mv = int(parts[5])
                flags = int(parts[6])
            except ValueError:
                return
            self.last_status = time.monotonic()
            if not self.link_ok:
                self.link_ok = True
                self.get_logger().info('Status dari ESP32 diterima')
            if mv > 0:
                self.pub_batt.publish(Float32(data=mv / 1000.0))
            self.report_flags(mv, flags)
        else:
            self.get_logger().info(f'ESP32: {line}')

    def report_flags(self, mv, flags):
        volt = mv / 1000.0
        cutoff = bool(flags & 32)
        was = getattr(self, 'cutoff_active', False)
        if cutoff and not was:
            self.get_logger().error(
                f'PELINDUNG BATERAI AKTIF ({volt:.2f} V): motor dihentikan. '
                'Hentikan sistem dan ganti atau isi baterai.')
        elif cutoff:
            self.get_logger().error('Pelindung baterai masih aktif, motor ditahan',
                                    throttle_duration_sec=15.0)
        elif was:
            self.get_logger().warn('Pelindung baterai dilepas, motor boleh jalan lagi')
        self.cutoff_active = cutoff

        if flags & 64:
            self.get_logger().warn('Mode SIMULASI tegangan aktif di ESP32 (perintah V)',
                                   throttle_duration_sec=30.0)
        if not cutoff:
            if flags & 4:
                self.get_logger().error(
                    f'Baterai KRITIS ({volt:.2f} V), segera hentikan dan ganti',
                    throttle_duration_sec=15.0)
            elif flags & 2:
                self.get_logger().warn(f'Baterai lemah ({volt:.2f} V)',
                                       throttle_duration_sec=30.0)
        last = self.last_flags
        if (flags & 8) and not (last is not None and last & 8):
            self.get_logger().warn('Baterai motor tidak terdeteksi (saklar mati?)')
        self.last_flags = flags

    def check_link(self):
        if self.ser is None or self.last_status is None:
            return
        if time.monotonic() - self.last_status > self.status_timeout and self.link_ok:
            self.link_ok = False
            self.get_logger().warn('ESP32 berhenti mengirim status (hang atau kabel bermasalah?)')

    def destroy_node(self):
        try:
            if self.ser is not None:
                self.ser.write(b'M 0 0\n')
                self.ser.write(b'S\n')
                self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = NanoBridge()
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
