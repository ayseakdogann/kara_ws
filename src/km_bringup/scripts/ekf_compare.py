#!/usr/bin/env python3
"""Konum tahminlerini ground truth ile karşılaştırır (kayıt oynatılırken ya da canlı sim'de).

odom çerçeveli kaynaklar kendi ilk pozlarına göre hizalanır (göreli yörünge: farklı yerden
başlasalar da adil). map çerçeveli kaynak (global EKF) HİZALANMADAN, doğrudan Gazebo dünya
koordinatlarıyla karşılaştırılır: map == dünya olmalı (datum ayarı bunu sağlıyor mu, ölçülür).
Kayıt bitince (ground truth 3 sn gelmezse) tablo basılır.
Kullanım: ros2 run km_bringup ekf_compare.py --ros-args -p label:=deneme1 -p use_sim_time:=true
"""

import bisect
import math
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node

SOURCES = {                     # ekrandaki ad -> (topic, mutlak mı?)
    'tekerlek odom': ('/ackermann_steering_controller/odometry', False),
    'EKF yerel': ('/odometry/filtered', False),
    'EKF global': ('/odometry/global', True),
}
GT_TOPIC = '/ground_truth/state'
IDLE_SEC = 3.0                  # bu kadar duvar saati GT gelmezse kayıt bitti say


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def stamp_sec(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def pose_of(msg):
    p = msg.pose.pose.position
    return (stamp_sec(msg), p.x, p.y, p.z, yaw_of(msg.pose.pose.orientation))


def relative(track):
    """Yörüngeyi ilk pozun çerçevesine taşı: (t, x, y, z, yaw) -> başlangıç (0, 0, 0, 0)."""
    _, x0, y0, z0, th0 = track[0]
    c, s = math.cos(-th0), math.sin(-th0)
    return [(t, c * (x - x0) - s * (y - y0), s * (x - x0) + c * (y - y0), z - z0, wrap(th - th0))
            for t, x, y, z, th in track]


class Compare(Node):

    def __init__(self):
        super().__init__('ekf_compare')
        self.declare_parameter('label', 'deneme')
        self.label = self.get_parameter('label').value
        self.tracks = {name: [] for name in SOURCES}
        self.gt = []
        self.last_gt_wall = None
        for name, (topic, _) in SOURCES.items():
            self.create_subscription(
                Odometry, topic, lambda m, n=name: self.tracks[n].append(pose_of(m)), 50)
        self.create_subscription(Odometry, GT_TOPIC, self.gt_cb, 50)
        self.create_timer(0.5, self.check_done, clock=rclpy.clock.Clock())  # duvar saati
        self.done = False
        self.get_logger().info(f'[{self.label}] hazır: kaydı oynat (ground truth gelince başlar)')

    def gt_cb(self, msg):
        self.gt.append(pose_of(msg))
        self.last_gt_wall = time.monotonic()

    def check_done(self):
        if self.last_gt_wall and time.monotonic() - self.last_gt_wall > IDLE_SEC:
            self.report()
            self.done = True

    def report(self):
        gt = relative(self.gt)
        gt_abs = self.gt
        gt_t = [p[0] for p in gt]
        dist = sum(math.hypot(gt[k][1] - gt[k - 1][1], gt[k][2] - gt[k - 1][2])
                   for k in range(1, len(gt)))
        lines = [f'===== [{self.label}] {gt_t[-1] - gt_t[0]:.0f} sn, yol {dist:.1f} m =====',
                 f'{"kaynak":<15}{"son konum":>11}{"en büyük":>10}{"RMS":>8}'
                 f'{"son yön":>10}{"son z":>8}{"örnek":>8}']
        for name, track in self.tracks.items():
            topic, absolute = SOURCES[name]
            if len(track) < 10:
                lines.append(f'{name:<15}  veri yok ({topic})')
                continue
            errs = []
            ref = gt_abs if absolute else gt
            for t, x, y, z, th in (track if absolute else relative(track)):
                k = min(bisect.bisect_left(gt_t, t), len(gt) - 1)
                _, gx, gy, gz, gth = ref[k]
                errs.append((math.hypot(x - gx, y - gy), math.degrees(wrap(th - gth)), z - gz))
            pos = [e[0] for e in errs]
            rms = math.sqrt(sum(p * p for p in pos) / len(pos))
            lines.append(f'{name:<15}{pos[-1]:>9.2f} m{max(pos):>8.2f} m{rms:>6.2f} m'
                         f'{errs[-1][1]:>+9.1f}°{errs[-1][2]:>+7.2f}m{len(pos):>8}'
                         + ('  (mutlak: dünya koordinatı)' if absolute else ''))
        self.get_logger().info('\n' + '\n'.join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = Compare()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        if node.gt:
            node.report()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
