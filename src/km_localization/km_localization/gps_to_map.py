"""GPS (enlem/boylam) -> map çerçevesinde metre. Global EKF'nin GPS girdisini üretir.

navsat_transform yerine kullanılıyor: Gazebo dünyasının GPS orijini enlem/boylam (0, 0)
(ekvator + başlangıç meridyeni); parkur ikisinin de iki yanına uzanıyor. navsat_transform'un
UTM modu bölge/yarıküre sınırında çöktü, local cartesian modu (Humble 3.5.4) datum ile hep
(0, 0) üretti. Küçük bir alanda (parkur ~50 m) orijin etrafında düz yaklaşım yeterince doğru:
ekf_dev kaydında ground truth'a karşı ortalama 2.4 cm.

Ek fayda: GPS kovaryansı parametreyle verilir (sim GPS'i kovaryans 0 = "kusursuzum" yolluyor).
"""

import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

# WGS84 elipsoidi
WGS84_A = 6378137.0                 # ekvator yarıçapı (m)
WGS84_E2 = 0.00669437999014         # birinci eksantrisite karesi


def meters_per_degree(lat_deg):
    """Verilen enlemde 1 derece enlem ve 1 derece boylamın metre karşılığı."""
    lat = math.radians(lat_deg)
    s2 = 1.0 - WGS84_E2 * math.sin(lat) ** 2
    meridian = WGS84_A * (1.0 - WGS84_E2) / s2 ** 1.5    # kuzey-güney eğrilik yarıçapı
    normal = WGS84_A / math.sqrt(s2)                      # doğu-batı eğrilik yarıçapı
    return math.radians(meridian), math.radians(normal) * math.cos(lat)


def latlon_to_map(lat, lon, origin_lat, origin_lon, map_yaw_enu):
    """Enlem/boylam -> map (x, y) metre.

    1) Orijine göre doğu/kuzey metre (düz yaklaşım).
    2) ENU -> map dönüşü: map'in x ekseni ENU'da map_yaw_enu açısına bakıyor
       (Gazebo'da π: dünya +x = GPS batısı).
    """
    m_lat, m_lon = meters_per_degree(origin_lat)
    east = (lon - origin_lon) * m_lon
    north = (lat - origin_lat) * m_lat
    c, s = math.cos(map_yaw_enu), math.sin(map_yaw_enu)
    return c * east + s * north, -s * east + c * north


class GpsToMap(Node):

    def __init__(self):
        super().__init__('gps_to_map')
        defaults = {
            'origin_lat': 0.0,          # map (0,0) noktasının enlemi
            'origin_lon': 0.0,          # map (0,0) noktasının boylamı
            'map_yaw_enu': math.pi,     # map x ekseninin ENU'daki yönü (rad)
            'position_std': 0.5,        # GPS'e verilecek belirsizlik (m)
            'map_frame': 'map',
            'base_frame': 'base_footprint',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = p = {name: self.get_parameter(name).value for name in defaults}
        self.var = p['position_std'] ** 2

        self.pub = self.create_publisher(Odometry, 'odometry/gps', 10)
        self.create_subscription(NavSatFix, 'gps/fix', self.fix_cb, 10)
        self.warned = False
        self.get_logger().info(
            f"GPS -> {p['map_frame']}: orijin ({p['origin_lat']}, {p['origin_lon']}), "
            f"map x yönü {math.degrees(p['map_yaw_enu']):.0f}° (ENU), std {p['position_std']} m")

    def fix_cb(self, fix):
        if fix.status.status < NavSatStatus.STATUS_FIX or math.isnan(fix.latitude):
            if not self.warned:   # fix yoksa yayınlama: EKF GPS'siz devam eder
                self.get_logger().warn('GPS fix yok, ölçüm atlanıyor')
                self.warned = True
            return
        self.warned = False

        x, y = latlon_to_map(fix.latitude, fix.longitude, self.p['origin_lat'],
                             self.p['origin_lon'], self.p['map_yaw_enu'])
        odom = Odometry()
        odom.header.stamp = fix.header.stamp
        odom.header.frame_id = self.p['map_frame']
        odom.child_frame_id = self.p['base_frame']
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.w = 1.0
        # Kovaryans: x, y parametreden; ölçülmeyenler "bilmiyorum" (EKF zaten sadece x, y alıyor)
        cov = [0.0] * 36
        cov[0] = cov[7] = self.var
        cov[14] = cov[21] = cov[28] = cov[35] = 1e6
        odom.pose.covariance = cov
        self.pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = GpsToMap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
