"""3D LiDAR -> zemin ayırma -> /scan (her yöndeki en yakın engel) + /lidar/obstacles (RViz).

Algı arayüzü: çarpışma koruması ve otonomi SADECE /scan dinler (LiDAR'ın 2D mi 3D mi olduğunu
bilmez). Zemin/engel kararı ground_classifier.classify_column'da (testli, ROS'tan bağımsız).
"""

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2

from km_perception.ground_classifier import classify_column


class GroundFilter(Node):

    def __init__(self):
        super().__init__('ground_filter')
        # Zemin ayırma
        self.declare_parameter('sensor_height', 0.78)        # LiDAR'ın yerden yüksekliği (ölçülen)
        self.declare_parameter('max_slope_deg', 35.0)        # bundan yatık = zemin (yokuş 24°)
        self.declare_parameter('min_obstacle_height', 0.15)  # bundan alçak dik adım = tümsek
        self.declare_parameter('max_obstacle_height', 1.6)   # yerden daha yüksek: engel değil
        # LiDAR geometrisi (km_description xacro argümanlarıyla AYNI olmalı)
        self.declare_parameter('v_min_deg', -15.0)
        self.declare_parameter('v_step_deg', 2.0)
        self.declare_parameter('h_min_deg', -135.0)
        self.declare_parameter('h_step_deg', 0.5)
        self.declare_parameter('h_samples', 541)
        self.declare_parameter('range_min', 0.15)
        self.declare_parameter('range_max', 20.0)
        # Aracın kendi alanı, LiDAR çerçevesinde (LiDAR base_link x=+0.65'te; gövde x -0.75..0.75)
        self.declare_parameter('footprint_x', [-1.45, 0.15])
        self.declare_parameter('footprint_y', [-0.60, 0.60])
        p = {n: self.get_parameter(n).value for n in (
            'sensor_height', 'max_slope_deg', 'min_obstacle_height', 'max_obstacle_height',
            'v_min_deg', 'v_step_deg', 'h_min_deg', 'h_step_deg', 'h_samples', 'range_min',
            'range_max', 'footprint_x', 'footprint_y')}
        self.p = p
        self.v_min, self.v_step = math.radians(p['v_min_deg']), math.radians(p['v_step_deg'])
        self.h_min, self.h_step = math.radians(p['h_min_deg']), math.radians(p['h_step_deg'])

        self.scan_pub = self.create_publisher(LaserScan, 'scan', 10)
        self.obs_pub = self.create_publisher(PointCloud2, 'lidar/obstacles', 10)
        self.create_subscription(PointCloud2, 'lidar/points', self.cloud_cb,
                                 qos_profile_sensor_data)
        self.proc_ms = []
        self.get_logger().info('ground_filter hazır: lidar/points -> scan + lidar/obstacles')

    def cloud_cb(self, msg):
        t0 = time.perf_counter()
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]

        # 1) Aracın kendi alanındaki noktaları at (taret dönerse namlu vb.)
        fx, fy = self.p['footprint_x'], self.p['footprint_y']
        keep = ~((x > fx[0]) & (x < fx[1]) & (y > fy[0]) & (y < fy[1]))
        x, y, z = x[keep], y[keep], z[keep]

        # 2) Katman (ring) ve yatay sütun: açılardan geri hesap (Gazebo menzil dışını atıyor,
        #    sıra düzenli değil)
        r = np.hypot(x, y)
        ring = np.rint((np.arctan2(z, r) - self.v_min) / self.v_step).astype(int)
        col = np.rint((np.arctan2(y, x) - self.h_min) / self.h_step).astype(int)
        n_col = self.p['h_samples']
        ok = (col >= 0) & (col < n_col) & (r > 0.01)
        x, y, z, r, ring, col = x[ok], y[ok], z[ok], r[ok], ring[ok], col[ok]

        # 3) Sütun sütun sınıflandır: sütun içinde alttan üste (ring artan)
        order = np.lexsort((ring, col))
        col_s = col[order]
        bounds = np.flatnonzero(np.diff(col_s)) + 1
        starts = np.concatenate(([0], bounds))
        ends = np.concatenate((bounds, [len(order)]))
        is_obs = np.zeros(len(order), dtype=bool)
        H = self.p['sensor_height']
        for s, e in zip(starts, ends):
            idx = order[s:e]
            labels = classify_column(list(zip(r[idx].tolist(), z[idx].tolist())), H,
                                     self.p['max_slope_deg'], self.p['min_obstacle_height'])
            is_obs[idx] = labels
        # Çok yüksek noktalar (tabela panosu, ağaç dalı) aracın geçişini engellemez
        is_obs &= (z + H) < self.p['max_obstacle_height']

        # 4) /scan: her sütunda en yakın engelin YATAY mesafesi
        ranges = np.full(n_col, np.inf, dtype=np.float32)
        np.minimum.at(ranges, col[is_obs], r[is_obs].astype(np.float32))
        scan = LaserScan()
        scan.header = msg.header
        scan.angle_min = self.h_min
        scan.angle_max = self.h_min + (n_col - 1) * self.h_step
        scan.angle_increment = self.h_step
        scan.scan_time = 0.1
        scan.range_min = float(self.p['range_min'])
        scan.range_max = float(self.p['range_max'])
        scan.ranges = ranges.tolist()
        self.scan_pub.publish(scan)

        # 5) Engel noktaları (RViz'de görmek ve jüriye göstermek için)
        obs = np.stack((x[is_obs], y[is_obs], z[is_obs]), axis=1).astype(np.float32)
        self.obs_pub.publish(point_cloud2.create_cloud_xyz32(msg.header, obs.tolist()))

        self.proc_ms.append((time.perf_counter() - t0) * 1000)
        if len(self.proc_ms) == 50:
            self.get_logger().info(
                f'işlem süresi: ort {np.mean(self.proc_ms):.1f} ms, en çok '
                f'{np.max(self.proc_ms):.1f} ms (LiDAR 100 ms\'de bir)')
            self.proc_ms = []


def main(args=None):
    rclpy.init(args=args)
    node = GroundFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
