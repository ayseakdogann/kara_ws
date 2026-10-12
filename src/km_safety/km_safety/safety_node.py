"""Güvenlik kapısı: bütün hareket komutları buradan geçerek controller'a gider."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node


class SafetyNode(Node):

    def __init__(self):
        super().__init__('safety_node')

        # Parametreler: buradaki sayılar sadece varsayılan, asıl değerler YAML'dan gelir.
        self.declare_parameter('rate_hz', 50.0)       # güvenlik döngüsü frekansı
        self.declare_parameter('cmd_timeout', 0.3)    # bu kadar sn komut yoksa dur
        rate_hz = self.get_parameter('rate_hz').value
        timeout = self.get_parameter('cmd_timeout').value
        self.cmd_timeout = Duration(seconds=timeout)

        # Son gelen manuel komut ve geliş zamanı. None = hiç komut gelmedi.
        self.manual_cmd = Twist()
        self.manual_stamp = None
        self.timed_out = True   # başlangıçta komut yok sayılır -> araç durur

        self.create_subscription(Twist, 'cmd_vel_manual', self.manual_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_out', 10)
        self.create_timer(1.0 / rate_hz, self.loop)

        self.get_logger().info(f'safety_node başladı: {rate_hz} Hz, timeout {timeout} s')

    def manual_cb(self, msg):
        # Callback sadece kaydeder; karar vermek döngünün işi.
        self.manual_cmd = msg
        self.manual_stamp = self.get_clock().now()

    def loop(self):
        now = self.get_clock().now()
        fresh = (self.manual_stamp is not None
                 and now - self.manual_stamp < self.cmd_timeout)

        # Durum değiştiğinde bir kez log bas (her döngüde basarsak terminal dolar).
        if not fresh and not self.timed_out:
            self.get_logger().warn('Komut kesildi (watchdog) -> araç durduruluyor')
        elif fresh and self.timed_out:
            self.get_logger().info('Komut alınıyor -> sürüş serbest')
        self.timed_out = not fresh

        # Twist() bütün alanları 0 olan bir mesaj, yani "dur".
        out = self.manual_cmd if fresh else Twist()
        self.cmd_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyNode()
    try:
        rclpy.spin(node)        # callback ve timer'ları çalıştırmaya devam et
    except KeyboardInterrupt:   # Ctrl+C
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
