#!/usr/bin/env python3
"""Pengikut manusia berbasis LiDAR 2D (berjalan di Raspberry Pi), versi 2.

Alur: titik scan dikelompokkan menjadi gumpalan, gumpalan seukuran kaki
dipasangkan menjadi kandidat orang, satu kandidat dikunci sebagai target,
lalu posisinya dilacak dengan filter Kalman (kecepatan konstan) dan diikuti
dengan menjaga jarak dan arah. Pandangan 360 derajat, putar kontinu dengan
laju putar yang dipelajari sendiri, dan pencarian ulang di sekitar posisi
terakhir target.

Dihidupkan lewat topik /follow_enable (Bool) yang dikirim berulang sebagai
detak jantung oleh teleop_manual.py di laptop. Keluaran ke /cmd_vel_follow,
yang dipilih oleh twist_mux di Pi (prioritas di bawah kontrol manual).
"""
import math
import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

# ===== GEOMETRI SCAN (sama dengan obstacle_avoider.py) =====
ANGLE_OFFSET_DEG = 180.0   # kabel LiDAR menghadap belakang
FOV_DEG = 180.0            # 180 = pandangan penuh 360 derajat
MIN_VALID = 0.20           # m, batas bawah titik scan
CAND_MIN_RANGE = 0.30      # m, kandidat lebih dekat dari ini dianggap bagian robot
MAX_RANGE = 4.0            # m

# ===== DETEKSI KAKI =====
CLUSTER_GAP = 0.10         # m, jarak antar titik berurutan yang masih satu gumpalan
CLUSTER_GAP_RANGE = 0.03   # tambahan celah per meter jarak
MIN_POINTS = 3
MIN_WIDTH = 0.05           # m, lebar gumpalan minimal (satu kaki)
MAX_WIDTH = 0.35           # m, lebih lebar dari ini dianggap dinding atau perabot
LEG_PAIR_DIST = 0.45       # m, dua gumpalan sedekat ini dianggap sepasang kaki

# ===== PENGUNCIAN TARGET =====
LOCK_RANGE = 1.5           # m
LOCK_CONE_DEG = 35.0       # derajat kiri dan kanan dari depan (kunci awal)
LOCK_FRAMES = 4            # jumlah scan berturut-turut yang stabil sebelum terkunci
LOCK_STABLE = 0.20         # m, perpindahan maksimum antar scan agar dianggap stabil
REACQ_TIME = 8.0           # s, lamanya posisi terakhir target dipakai untuk mencari ulang
REACQ_RADIUS = 1.5         # m, radius pencarian ulang di sekitar posisi terakhir

# ===== FILTER KALMAN DAN ASOSIASI =====
Q_ACC = 2.0                # derau proses (percepatan orang)
R_MEAS = 0.06 ** 2         # derau ukur posisi (m^2)
GATE_BASE = 0.50           # m, radius pencarian di sekitar prediksi
GATE_GROW = 0.50           # m tambahan per detik target tidak terlihat
GATE_MAX = 1.20
LOST_TIMEOUT = 3.0         # s tanpa target sebelum dianggap hilang
COAST_DRIVE = 0.4          # s, lebih lama dari ini robot berhenti bergerak
MAX_TARGET_SPEED = 2.0     # m/s, batas kecepatan di filter

# ===== PENGENDALI =====
FOLLOW_DIST = 0.90         # m, jarak yang dijaga
START_BAND = 0.15          # mulai maju bila jarak > FOLLOW_DIST + ini
STOP_BAND = 0.03           # berhenti maju bila jarak < FOLLOW_DIST + ini
MIN_DIST = 0.55            # m, lebih dekat dari ini tidak maju
KP_V = 0.45
V_MIN = 0.10               # m/s, di bawah ini tank belum bergerak (PWM sekitar 170)
V_MAX = 0.25
STEER_GAIN = 1.5
MAX_STEER = 1.2            # rad/s
STEER_DEADBAND = 0.06      # rad
SPIN_ONLY = 0.70           # rad, di atas ini putar di tempat (tidak maju)
TURN_START = 0.22          # rad, mulai putar bila sudut target lebih besar
TURN_STOP = 0.08           # rad, berhenti putar bila sudut kurang dari ini (ditambah lead)
TURN_W = 1.0               # rad/s, memicu putar di tempat di nano_bridge
MIN_TURN_TIME = 0.12       # s, lama putar minimal sekali mulai
TURN_LATENCY = 0.25        # s, perkiraan jeda perintah sampai robot bergerak
TURN_RATE_INIT = 1.2       # rad/s, tebakan awal laju putar (dipelajari otomatis)
TURN_RATE_MIN = 0.4
TURN_RATE_MAX = 3.0
TURN_LEARN = 0.10          # bobot pembaruan laju putar

# ===== PENGAMAN DAN KOMUNIKASI =====
OBST_STOP = 0.40           # m di depan LiDAR
OBST_HALF_WIDTH = 0.17     # m, setengah lebar robot ditambah margin
TARGET_EXCL = 0.35         # m, titik sedekat ini dari target tidak dianggap rintangan
ENABLE_TIMEOUT = 2.0       # s, detak jantung terlambat lebih dari ini: robot ditahan
ENABLE_GRACE = 8.0         # s, detak hilang lebih dari ini: mode ikut mati

PUBLISH_MARKERS = True     # penanda untuk RViz (/follow_markers)
MARKER_PERIOD = 0.2        # s

OFF, SEARCH, TRACK = 'OFF', 'SEARCH', 'TRACK'


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Axis1D:
    """Filter Kalman posisi dan kecepatan untuk satu sumbu."""

    def __init__(self, p):
        self.p = p
        self.v = 0.0
        self.P = [[0.05, 0.0], [0.0, 1.0]]

    def predict(self, dt):
        self.p += self.v * dt
        P = self.P
        p00 = P[0][0] + dt * (P[1][0] + P[0][1]) + dt * dt * P[1][1]
        p01 = P[0][1] + dt * P[1][1]
        p10 = P[1][0] + dt * P[1][1]
        p11 = P[1][1]
        self.P = [[p00 + Q_ACC * dt ** 3 / 3.0, p01 + Q_ACC * dt * dt / 2.0],
                  [p10 + Q_ACC * dt * dt / 2.0, p11 + Q_ACC * dt]]

    def update(self, z):
        P = self.P
        s = P[0][0] + R_MEAS
        k0 = P[0][0] / s
        k1 = P[1][0] / s
        y = z - self.p
        self.p += k0 * y
        self.v = clamp(self.v + k1 * y, -MAX_TARGET_SPEED, MAX_TARGET_SPEED)
        self.P = [[(1 - k0) * P[0][0], (1 - k0) * P[0][1]],
                  [P[1][0] - k1 * P[0][0], P[1][1] - k1 * P[0][1]]]


class PersonFollower(Node):
    def __init__(self):
        super().__init__('person_follower')
        self.pub = self.create_publisher(Twist, 'cmd_vel_follow', 10)
        self.pub_stat = self.create_publisher(String, 'follow_status', 10)
        self.pub_mark = self.create_publisher(MarkerArray, 'follow_markers', 1)
        self.create_subscription(LaserScan, 'scan', self.cb_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, 'follow_enable', self.cb_enable, 10)
        self.create_timer(0.5, self.pub_status)

        self.enable_val = False
        self.enable_t = 0.0
        self.last_scan_t = None
        self.last_warn = 0.0
        self.last_marker = 0.0
        self.paused = False

        self.state = OFF
        self.ax = None
        self.ay = None
        self.missed = 0.0
        self.legs = 0
        self.dist = 0.0
        self.bearing = 0.0
        self.moving = False
        self.turning = False
        self.turn_dir = 1.0
        self.turn_t0 = 0.0
        self.turn_rate = TURN_RATE_INIT
        self.prev_meas = None
        self.prev_spin = 0
        self.lock_pos = None
        self.lock_count = 0
        self.last_known = None
        self.get_logger().info('Person follower v2 siap (menunggu /follow_enable)')

    # ---------- masukan ----------
    def cb_enable(self, msg):
        self.enable_val = bool(msg.data)
        self.enable_t = time.monotonic()

    def link_state(self, now):
        if not self.enable_val:
            return 'off'
        age = now - self.enable_t
        if age <= ENABLE_TIMEOUT:
            return 'on'
        if age <= ENABLE_GRACE:
            return 'paused'
        return 'off'

    # ---------- deteksi ----------
    @staticmethod
    def points_from_scan(msg):
        off = math.radians(ANGLE_OFFSET_DEG)
        fov = math.radians(FOV_DEG)
        pts = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < MIN_VALID or r > MAX_RANGE:
                continue
            a = msg.angle_min + i * msg.angle_increment - off
            a = wrap(a)
            if abs(a) > fov:
                continue
            pts.append((a, r, r * math.cos(a), r * math.sin(a)))
        pts.sort(key=lambda p: p[0])
        return pts

    @staticmethod
    def cluster(pts):
        clusters = []
        cur = []
        for p in pts:
            if cur:
                q = cur[-1]
                gap = math.hypot(p[2] - q[2], p[3] - q[3])
                if gap > CLUSTER_GAP + CLUSTER_GAP_RANGE * p[1]:
                    clusters.append(cur)
                    cur = []
            cur.append(p)
        if cur:
            clusters.append(cur)
        # gabungkan gumpalan yang terbelah di sambungan belakang (sudut sekitar 180 derajat)
        if len(clusters) > 1:
            a = clusters[-1][-1]
            b = clusters[0][0]
            if math.hypot(a[2] - b[2], a[3] - b[3]) <= CLUSTER_GAP + CLUSTER_GAP_RANGE * b[1]:
                clusters[0] = clusters[-1] + clusters[0]
                clusters.pop()
        return clusters

    def find_candidates(self, pts):
        blobs = []
        for c in self.cluster(pts):
            if len(c) < MIN_POINTS:
                continue
            width = math.hypot(c[-1][2] - c[0][2], c[-1][3] - c[0][3])
            if width < MIN_WIDTH or width > MAX_WIDTH:
                continue
            cx = sum(p[2] for p in c) / len(c)
            cy = sum(p[3] for p in c) / len(c)
            if math.hypot(cx, cy) < CAND_MIN_RANGE:
                continue
            blobs.append((cx, cy))

        pairs = []
        for i in range(len(blobs)):
            for j in range(i + 1, len(blobs)):
                d = math.hypot(blobs[i][0] - blobs[j][0], blobs[i][1] - blobs[j][1])
                if d <= LEG_PAIR_DIST:
                    pairs.append((d, i, j))
        pairs.sort()

        used = set()
        out = []
        for d, i, j in pairs:
            if i in used or j in used:
                continue
            used.add(i)
            used.add(j)
            out.append({'x': (blobs[i][0] + blobs[j][0]) / 2.0,
                        'y': (blobs[i][1] + blobs[j][1]) / 2.0, 'legs': 2})
        for i, (cx, cy) in enumerate(blobs):
            if i not in used:
                out.append({'x': cx, 'y': cy, 'legs': 1})
        return out

    # ---------- siklus utama ----------
    @staticmethod
    def spin_sign(cmd):
        if abs(cmd.linear.x) < 0.02 and abs(cmd.angular.z) > 0.05:
            return 1 if cmd.angular.z > 0 else -1
        return 0

    def cb_scan(self, msg):
        now = time.monotonic()
        dt = 0.07 if self.last_scan_t is None else now - self.last_scan_t
        dt = clamp(dt, 0.02, 0.5)
        self.last_scan_t = now

        pts = self.points_from_scan(msg)
        cands = self.find_candidates(pts)
        link = self.link_state(now)

        if link == 'off':
            if self.state != OFF:
                self.state = OFF
                self.prev_spin = 0
                self.pub.publish(Twist())
                self.get_logger().info('Mode ikut OFF')
            self.publish_markers(cands, None, now)
            return

        if self.state == OFF:
            self.last_known = None
            self.go_search()
            self.get_logger().info('Mode ikut ON: mencari orang di depan robot')

        if self.state == SEARCH:
            self.do_search(cands, now)
            cmd = Twist()
        else:
            cmd = self.do_track(cands, pts, dt, now)

        self.paused = (link == 'paused')
        if self.paused:
            cmd = Twist()
            if now - self.last_warn > 5.0:
                self.last_warn = now
                self.get_logger().warn('Detak jantung dari laptop terlambat, robot ditahan')

        self.pub.publish(cmd)
        self.prev_spin = self.spin_sign(cmd)
        target = (self.ax.p, self.ay.p) if self.state == TRACK else None
        self.publish_markers(cands, target, now)

    def go_search(self):
        self.state = SEARCH
        self.lock_pos = None
        self.lock_count = 0
        self.moving = False
        self.turning = False
        self.prev_meas = None
        self.prev_spin = 0

    def do_search(self, cands, now):
        best = None
        if self.last_known is not None and now - self.last_known[2] <= REACQ_TIME:
            best_d = REACQ_RADIUS
            for c in cands:
                d = math.hypot(c['x'] - self.last_known[0], c['y'] - self.last_known[1])
                if d < best_d:
                    best, best_d = c, d
        if best is None:
            cone = math.radians(LOCK_CONE_DEG)
            best_r = LOCK_RANGE
            for c in cands:
                r = math.hypot(c['x'], c['y'])
                if abs(math.atan2(c['y'], c['x'])) <= cone and r <= best_r:
                    best, best_r = c, r
        if best is None:
            self.lock_count = 0
            self.lock_pos = None
            return
        if (self.lock_pos is not None and
                math.hypot(best['x'] - self.lock_pos[0],
                           best['y'] - self.lock_pos[1]) < LOCK_STABLE):
            self.lock_count += 1
        else:
            self.lock_count = 1
        self.lock_pos = (best['x'], best['y'])
        if self.lock_count >= LOCK_FRAMES:
            self.start_track(best)

    def start_track(self, best):
        self.ax = Axis1D(best['x'])
        self.ay = Axis1D(best['y'])
        self.missed = 0.0
        self.legs = best['legs']
        self.moving = False
        self.turning = False
        self.prev_meas = None
        self.state = TRACK
        self.get_logger().info(
            f'Target terkunci di x={best["x"]:.2f} y={best["y"]:.2f}')

    def rotate_state(self, dth):
        """Robot berputar dth (positif ke kiri): koordinat target berputar sebaliknya."""
        c, s = math.cos(dth), math.sin(dth)
        px, py = self.ax.p, self.ay.p
        vx, vy = self.ax.v, self.ay.v
        self.ax.p = c * px + s * py
        self.ay.p = -s * px + c * py
        self.ax.v = c * vx + s * vy
        self.ay.v = -s * vx + c * vy

    def do_track(self, cands, pts, dt, now):
        self.ax.predict(dt)
        self.ay.predict(dt)
        if self.prev_spin != 0:
            self.rotate_state(self.prev_spin * self.turn_rate * dt)

        gate = min(GATE_MAX, GATE_BASE + GATE_GROW * self.missed)
        best = None
        best_d = gate
        for c in cands:
            d = math.hypot(c['x'] - self.ax.p, c['y'] - self.ay.p)
            if d < best_d:
                best, best_d = c, d

        if best is not None:
            b_now = math.atan2(best['y'], best['x'])
            if self.prev_meas is not None and self.prev_spin != 0:
                rate = wrap(self.prev_meas - b_now) * self.prev_spin / dt
                if 0.2 <= rate <= 5.0:
                    self.turn_rate = clamp(
                        self.turn_rate + TURN_LEARN * (rate - self.turn_rate),
                        TURN_RATE_MIN, TURN_RATE_MAX)
            self.prev_meas = b_now
            self.ax.update(best['x'])
            self.ay.update(best['y'])
            self.missed = 0.0
            self.legs = best['legs']
        else:
            self.prev_meas = None
            self.missed += dt

        if self.missed > LOST_TIMEOUT:
            self.last_known = (self.ax.p, self.ay.p, now)
            self.get_logger().warn('Target hilang, mencari ulang di sekitar posisi terakhir')
            self.go_search()
            return Twist()

        x, y = self.ax.p, self.ay.p
        self.dist = math.hypot(x, y)
        self.bearing = math.atan2(y, x)
        cmd = Twist()

        if self.missed > COAST_DRIVE:
            self.moving = False
            self.turning = False
            return cmd

        a = abs(self.bearing)

        if self.dist > FOLLOW_DIST + START_BAND:
            self.moving = True
        elif self.dist < FOLLOW_DIST + STOP_BAND:
            self.moving = False
        if self.dist < MIN_DIST:
            self.moving = False

        if self.turning:
            lead = self.turn_rate * TURN_LATENCY
            crossed = (self.bearing * self.turn_dir) < 0
            if (now - self.turn_t0) >= MIN_TURN_TIME and (a <= TURN_STOP + lead or crossed):
                self.turning = False
        elif a > TURN_START and not (self.moving and a < SPIN_ONLY):
            self.turning = True
            self.turn_dir = 1.0 if self.bearing > 0 else -1.0
            self.turn_t0 = now

        if self.turning:
            cmd.angular.z = self.turn_dir * TURN_W
        elif self.moving and not self.obstacle_ahead(pts, x, y):
            v = clamp(KP_V * (self.dist - FOLLOW_DIST), V_MIN, V_MAX)
            v = max(V_MIN, v * clamp(1.0 - 0.8 * a / SPIN_ONLY, 0.4, 1.0))
            w = 0.0
            if a > STEER_DEADBAND:
                w = clamp(STEER_GAIN * self.bearing, -MAX_STEER, MAX_STEER)
            cmd.linear.x = v
            cmd.angular.z = w
        return cmd

    @staticmethod
    def obstacle_ahead(pts, tx, ty):
        for a, r, px, py in pts:
            if 0.0 < px <= OBST_STOP and abs(py) <= OBST_HALF_WIDTH:
                if math.hypot(px - tx, py - ty) > TARGET_EXCL:
                    return True
        return False

    # ---------- keluaran bantu ----------
    def pub_status(self):
        if self.state == TRACK:
            txt = (f'TRACK jarak={self.dist:.2f} sudut={math.degrees(self.bearing):+.0f} '
                   f'kaki={self.legs} hilang={self.missed:.1f} putar={self.turn_rate:.1f}')
            if self.paused:
                txt += ' DITAHAN'
        elif self.state == SEARCH:
            txt = f'SEARCH kunci={self.lock_count}/{LOCK_FRAMES}'
            if self.paused:
                txt += ' DITAHAN'
        else:
            txt = 'OFF'
        self.pub_stat.publish(String(data=txt))

    def publish_markers(self, cands, target, now):
        if not PUBLISH_MARKERS or now - self.last_marker < MARKER_PERIOD:
            return
        self.last_marker = now
        life = Duration(sec=0, nanosec=500000000)
        arr = MarkerArray()

        m = Marker()
        m.header.frame_id = 'base_link'
        m.ns = 'kandidat'
        m.id = 0
        m.type = Marker.SPHERE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.12
        m.color.r = m.color.g = m.color.b = 0.7
        m.color.a = 0.8
        m.lifetime = life
        m.points = [Point(x=c['x'], y=c['y'], z=0.1) for c in cands]
        arr.markers.append(m)

        t = Marker()
        t.header.frame_id = 'base_link'
        t.ns = 'target'
        t.id = 1
        t.pose.orientation.w = 1.0
        if target is None:
            t.action = Marker.DELETE
        else:
            t.type = Marker.SPHERE
            t.action = Marker.ADD
            t.pose.position.x = target[0]
            t.pose.position.y = target[1]
            t.pose.position.z = 0.1
            t.scale.x = t.scale.y = t.scale.z = 0.25
            t.color.g = 1.0
            t.color.a = 0.9
            t.lifetime = life
        arr.markers.append(t)
        self.pub_mark.publish(arr)


def main():
    rclpy.init()
    node = PersonFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
