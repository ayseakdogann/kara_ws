"""Güvenlik kapısı: bütün hareket komutları buradan geçerek controller'a gider."""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


def clamp(value, low, high):
    """value'yu [low, high] aralığına sıkıştır."""
    return max(low, min(high, value))


class SafetyNode(Node):

    def __init__(self):
        super().__init__('safety_node')

        # Parametreler: buradaki sayılar sadece varsayılan, asıl değerler YAML'dan gelir.
        self.declare_parameter('rate_hz', 50.0)       # güvenlik döngüsü frekansı
        self.declare_parameter('cmd_timeout', 0.3)    # bu kadar sn komut yoksa dur
        rate_hz = self.get_parameter('rate_hz').value
        timeout = self.get_parameter('cmd_timeout').value
        self.cmd_timeout = Duration(seconds=timeout)

        # Limitler (birimler: m/s, m/s², rad, m)
        self.declare_parameter('max_linear_vel', 1.5)      # ileri azami hız
        self.declare_parameter('max_reverse_vel', 0.5)     # geri azami hız (pozitif yaz)
        self.declare_parameter('max_accel', 0.8)           # hızlanma limiti
        self.declare_parameter('max_decel', 1.5)           # frenleme limiti
        # Sanal (bisiklet) açı. İç teker daha çok döner: 0.47 -> iç teker 0.57 (eklem sınırı 0.6)
        self.declare_parameter('max_steering_angle', 0.47)
        self.declare_parameter('wheelbase', 1.10)          # dingil mesafesi (URDF'den)
        self.max_vel = self.get_parameter('max_linear_vel').value
        self.max_rev = self.get_parameter('max_reverse_vel').value
        self.max_accel = self.get_parameter('max_accel').value
        self.max_decel = self.get_parameter('max_decel').value
        steer = self.get_parameter('max_steering_angle').value
        wheelbase = self.get_parameter('wheelbase').value
        # Döngüde her seferinde hesaplamamak için önceden: |ω| ≤ |v| · bu_oran
        self.yaw_per_vel = math.tan(steer) / wheelbase

        self.dt = 1.0 / rate_hz   # iki döngü arası süre
        self.v_out = 0.0          # en son gönderdiğimiz hız (rampa buradan devam eder)

        # Son gelen manuel komut ve geliş zamanı. None = hiç komut gelmedi.
        self.manual_cmd = Twist()
        self.manual_stamp = None
        self.timed_out = True   # başlangıçta komut yok sayılır -> araç durur
        self.estop = False      # True = acil duruş kilitli, sadece reset servisi kaldırır

        self.create_subscription(Twist, 'cmd_vel_manual', self.manual_cb, 10)
        self.create_subscription(Bool, 'safety/estop', self.estop_cb, 10)
        self.create_service(Trigger, 'safety/reset', self.reset_cb)

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_out', 10)
        self.create_timer(1.0 / rate_hz, self.loop)

        self.get_logger().info(f'safety_node başladı: {rate_hz} Hz, timeout {timeout} s')

    def manual_cb(self, msg):
        # Callback sadece kaydeder; karar vermek döngünün işi.
        self.manual_cmd = msg
        self.manual_stamp = self.get_clock().now()

    def estop_cb(self, msg):
        # Sadece "bas" sinyali dinlenir; False mesajı e-stop'u KALDIRMAZ (kilitlenme).
        if msg.data and not self.estop:
            self.estop = True
            self.get_logger().error('ACİL DURUŞ! Araç durduruldu, /safety/reset bekleniyor')

    def reset_cb(self, request, response):
        if not self.estop:
            response.success = True
            response.message = 'E-stop zaten kapalı'
            return response

        # Hareket komutu hâlâ geliyorsa reset'i reddet: araç reset anında fırlamasın.
        fresh = (self.manual_stamp is not None
                 and self.get_clock().now() - self.manual_stamp < self.cmd_timeout)
        moving = self.manual_cmd.linear.x != 0.0 or self.manual_cmd.angular.z != 0.0
        if fresh and moving:
            response.success = False
            response.message = 'Reddedildi: hareket komutu geliyor, önce komutu bırak'
            self.get_logger().warn(response.message)
            return response

        self.estop = False
        response.success = True
        response.message = 'E-stop kaldırıldı'
        self.get_logger().info(response.message)
        return response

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

        # E-stop her şeyden önce gelir: rampa yok, anında sıfır.
        if self.estop:
            self.v_out = 0.0          # reset sonrası rampa sıfırdan başlasın
            self.cmd_pub.publish(Twist())
            return

        # Hedef: taze komut varsa o, yoksa dur.
        target_v = self.manual_cmd.linear.x if fresh else 0.0
        target_w = self.manual_cmd.angular.z if fresh else 0.0

        # [1] Hız limiti
        target_v = clamp(target_v, -self.max_rev, self.max_vel)

        # [2] Rampa: hız bir döngüde en fazla limit*dt kadar değişebilir
        self.v_out = self.ramp(self.v_out, target_v)

        # [3] Direksiyon limiti: rampalanmış hıza göre ω'yı kırp (v≈0 ise ω=0 olur)
        w_max = abs(self.v_out) * self.yaw_per_vel
        w_out = clamp(target_w, -w_max, w_max)

        out = Twist()
        out.linear.x = self.v_out
        out.angular.z = w_out
        self.cmd_pub.publish(out)

    def ramp(self, current, target):
        # Hız büyüklüğü artıyorsa hızlanma, azalıyorsa ya da yön değişiyorsa frenleme.
        speeding_up = abs(target) > abs(current) and current * target >= 0
        limit = (self.max_accel if speeding_up else self.max_decel) * self.dt
        return current + clamp(target - current, -limit, limit)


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
