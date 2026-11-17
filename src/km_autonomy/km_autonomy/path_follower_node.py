"""Otonom görev: waypoint rotasını pure pursuit ile takip eder, /cmd_vel_auto yayınlar.

Durumlar: BEKLE -> (start) -> SÜR -> (son nokta) -> BİTTİ;  SÜR'de konum kesilirse KONUM_YOK.
Komut her zaman sabit hızda yayınlanır (BEKLE/BİTTİ/KONUM_YOK'ta sıfır): safety_node'un
watchdog'u ancak bu node ÖLÜRSE tetiklenir. Asıl hız/direksiyon/çarpışma sınırları safety_node'da.
"""

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from km_autonomy.pure_pursuit import (curvature, lookahead_point, nearest_index,
                                      speed_profile)

BEKLE, SUR, BITTI, KONUM_YOK = 'BEKLE', 'SÜR', 'BİTTİ', 'KONUM_YOK'


def yaw_pitch(q):
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return yaw, pitch


class PathFollower(Node):

    def __init__(self):
        super().__init__('path_follower')
        names_defaults = {
            'waypoints_file': '',
            'rate_hz': 20.0,             # komut yayın hızı (safety watchdog 0.3 s)
            'rear_axle_x': -0.55,        # pure pursuit referansı: arka dingil (base_link'e göre)
            'lookahead_min': 1.5,        # Ld = clamp(min + gain·v, min, max)
            'lookahead_gain': 0.8,
            'lookahead_max': 3.0,
            'cruise_speed': 1.0,
            'max_lat_accel': 0.5,        # viraj: v ≤ √(a/|κ|)
            'slope_pitch_deg': 8.0,      # bundan dik eğimde yavaşla
            'slope_speed': 0.5,
            'goal_tolerance': 0.8,       # son noktaya bu kadar yaklaşınca BİTTİ
            'slowdown_dist': 3.0,
            'min_speed': 0.25,
            'search_window': 15,         # en yakın nokta araması: yan şeride atlama
            'pose_timeout': 0.5,         # /odometry/global bu kadar eskiyse KONUM_YOK
        }
        for n, v in names_defaults.items():
            self.declare_parameter(n, v)
        self.p = {n: self.get_parameter(n).value for n in names_defaults}

        with open(self.p['waypoints_file'], encoding='utf-8') as f:
            data = yaml.safe_load(f)
        self.points = [(float(x), float(y)) for x, y in data['points']]
        self.goal = self.points[-1]

        self.state = BEKLE
        self.idx = 0
        self.pose = None             # (x, y, yaw) base_link, map çerçevesi
        self.pose_stamp = None
        self.pitch = 0.0
        self.v_cmd = self.kappa = 0.0

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_auto', 10)
        self.status_pub = self.create_publisher(String, 'autonomy/status', 10)
        self.create_subscription(Odometry, 'odometry/global', self.global_cb, 10)
        self.create_subscription(Odometry, 'odometry/filtered', self.local_cb, 10)
        self.create_service(Trigger, 'autonomy/start', self.start_cb)
        self.create_service(Trigger, 'autonomy/stop', self.stop_cb)
        self.create_timer(1.0 / self.p['rate_hz'], self.loop)
        self.create_timer(0.2, self.publish_status)
        self.get_logger().info(f'{len(self.points)} waypoint yüklendi; BEKLE '
                               '(başlatmak için /autonomy/start)')

    # ---------- girişler ----------

    def global_cb(self, msg):
        yaw, _ = yaw_pitch(msg.pose.pose.orientation)
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw)
        self.pose_stamp = self.get_clock().now()

    def local_cb(self, msg):
        # Eğim yerel 3D EKF'den (global EKF 2D, eğim bilmiyor)
        _, self.pitch = yaw_pitch(msg.pose.pose.orientation)

    def start_cb(self, request, response):
        if not self.pose_ok():
            response.success, response.message = False, 'Reddedildi: konum (EKF) yok'
            self.get_logger().warn(response.message)
            return response
        x, y, _ = self.pose
        # Başlangıç durumunu ele al: rotanın neresindeysek en yakın noktadan devam et
        self.idx = nearest_index(self.points, x, y)
        self.state = SUR
        response.success = True
        response.message = f'Görev başladı: {self.idx + 1}/{len(self.points)}. noktadan'
        self.get_logger().info(response.message)
        return response

    def stop_cb(self, request, response):
        self.state = BEKLE
        response.success, response.message = True, 'Görev durduruldu (BEKLE)'
        self.get_logger().info(response.message)
        return response

    # ---------- döngü ----------

    def pose_ok(self):
        return (self.pose is not None and self.get_clock().now() - self.pose_stamp
                < Duration(seconds=self.p['pose_timeout']))

    def loop(self):
        v_prev = self.v_cmd             # bakış mesafesi bir önceki komut hızına göre
        self.v_cmd = self.kappa = 0.0
        if self.state in (SUR, KONUM_YOK):
            if not self.pose_ok():
                if self.state != KONUM_YOK:
                    self.get_logger().error('Konum (/odometry/global) kesildi -> duruyorum')
                self.state = KONUM_YOK
            else:
                if self.state == KONUM_YOK:
                    self.get_logger().info('Konum geri geldi -> devam')
                self.state = SUR
                self.drive_step(v_prev)
        out = Twist()
        out.linear.x = self.v_cmd
        out.angular.z = self.kappa * self.v_cmd
        self.cmd_pub.publish(out)

    def drive_step(self, v_prev):
        x, y, yaw = self.pose
        p = self.p
        # Arka dingilin dünyadaki yeri (pure pursuit referansı)
        rx = x + p['rear_axle_x'] * math.cos(yaw)
        ry = y + p['rear_axle_x'] * math.sin(yaw)

        dist_goal = math.hypot(self.goal[0] - x, self.goal[1] - y)
        if self.idx >= len(self.points) - 3 and dist_goal < p['goal_tolerance']:
            self.state = BITTI
            self.get_logger().info('Görev tamamlandı: son noktaya varıldı, duruyorum')
            return

        # İlerleme: sadece ileri, pencere içinde (yılan parkurda yan şeride atlama)
        self.idx = nearest_index(self.points, x, y, start=self.idx, window=p['search_window'])
        ld = min(p['lookahead_max'],
                 max(p['lookahead_min'], p['lookahead_min'] + p['lookahead_gain'] * v_prev))
        t = lookahead_point(self.points, self.idx, rx, ry, ld)
        self.kappa = curvature(rx, ry, yaw, *self.points[t])
        # Kalan yol (rota boyunca, kaba): bitişe doğrusal yavaşlama için
        remaining = dist_goal if self.idx >= len(self.points) - 5 else math.inf
        self.v_cmd = speed_profile(self.kappa, self.pitch, remaining, p['cruise_speed'],
                                   p['max_lat_accel'], math.radians(p['slope_pitch_deg']),
                                   p['slope_speed'], p['slowdown_dist'], p['min_speed'])

    def publish_status(self):
        msg = String()
        msg.data = (f'state={self.state} wp={self.idx + 1}/{len(self.points)} '
                    f'v={self.v_cmd:.2f} k={self.kappa:.2f} '
                    f'pitch={math.degrees(self.pitch):.0f}')
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PathFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
