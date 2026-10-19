"""Güvenlik kapısı: bütün hareket komutları buradan geçerek controller'a gider."""

import math

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Bool, String  # String: durum yayını için
from std_srvs.srv import SetBool, Trigger  # SetBool: mod servisi için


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
        # Azami eğrilik κ_max = tan(δ_max) / L  (1/m). |κ| ≤ κ_max <=> direksiyon ≤ δ_max
        self.max_curv = math.tan(steer) / wheelbase

        self.declare_parameter('status_rate_hz', 5.0)    # durum yayını frekansı
        self.declare_parameter('stop_vel', 0.01)         # bu hızın altı "durmuş" sayılır
        status_rate = self.get_parameter('status_rate_hz').value
        self.stop_vel = self.get_parameter('stop_vel').value
        self.declare_parameter('base_frame', 'base_footprint')  # çıkış komutunun çerçevesi
        self.base_frame = self.get_parameter('base_frame').value

        self.dt = 1.0 / rate_hz   # iki döngü arası süre
        self.last_tick = None
        self.v_out = 0.0          # en son gönderdiğimiz hız (rampa buradan devam eder)
        self.w_out = 0.0          # en son gönderdiğimiz dönüş hızı (durum yayını için)
        self.curv = 0.0           # son geçerli eğrilik κ = ω/v (1/m); fren sırasında korunur

        # Her kaynağın son komutu ve geliş zamanı. None = hiç komut gelmedi.
        self.manual_cmd = Twist()
        self.manual_stamp = None
        self.auto_cmd = Twist()
        self.auto_stamp = None

        self.auto_mode = False  # False = MANUAL, True = AUTO. Başlangıç: MANUAL
        self.timed_out = True   # başlangıçta komut yok sayılır -> araç durur
        self.estop = False      # True = acil duruş kilitli, sadece reset servisi kaldırır

        self.create_subscription(Twist, 'cmd_vel_manual', self.manual_cb, 10)
        self.create_subscription(Twist, 'cmd_vel_auto', self.auto_cb, 10)
        self.create_subscription(Bool, 'safety/estop', self.estop_cb, 10)
        self.create_service(Trigger, 'safety/reset', self.reset_cb)
        self.create_service(SetBool, 'safety/set_mode', self.set_mode_cb)

        # Çıkış zaman damgalı: controller'ın güncel arayüzü TwistStamped bekliyor.
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_out', 10)
        self.status_pub = self.create_publisher(String, 'safety/status', 10)
        self.create_timer(1.0 / rate_hz, self.loop)
        self.create_timer(1.0 / status_rate, self.publish_status)

        self.get_logger().info(f'safety_node başladı: {rate_hz} Hz, timeout {timeout} s')

    def manual_cb(self, msg):
        # Callback sadece kaydeder; karar vermek döngünün işi.
        self.manual_cmd = msg
        self.manual_stamp = self.get_clock().now()

    def auto_cb(self, msg):
        self.auto_cmd = msg
        self.auto_stamp = self.get_clock().now()

    def mode_name(self):
        return 'AUTO' if self.auto_mode else 'MANUAL'

    def active_input(self):
        # Sadece seçili moddaki kaynak dikkate alınır; diğeri tamamen yok sayılır.
        if self.auto_mode:
            return self.auto_cmd, self.auto_stamp
        return self.manual_cmd, self.manual_stamp

    def is_fresh(self, stamp):
        # Komut cmd_timeout'tan daha yeni mi? (watchdog'un kalbi)
        return stamp is not None and self.get_clock().now() - stamp < self.cmd_timeout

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
        cmd, stamp = self.active_input()
        moving = cmd.linear.x != 0.0 or cmd.angular.z != 0.0
        if self.is_fresh(stamp) and moving:

            response.success = False
            response.message = 'Reddedildi: hareket komutu geliyor, önce komutu bırak'
            self.get_logger().warn(response.message)
            return response

        self.estop = False
        response.success = True
        response.message = 'E-stop kaldırıldı'
        self.get_logger().info(response.message)
        return response

    def set_mode_cb(self, request, response):
        if request.data == self.auto_mode:
            response.success = True
            response.message = f'Zaten {self.mode_name()} modda'
            return response

        # Güvenli geçiş: kontrol sadece araç dururken el değiştirir.
        if abs(self.v_out) > self.stop_vel:
            response.success = False
            response.message = 'Reddedildi: araç hareket ediyor, önce durdur'
            self.get_logger().warn(response.message)
            return response

        self.auto_mode = request.data
        response.success = True
        response.message = f'Mod değişti -> {self.mode_name()}'
        self.get_logger().info(response.message)
        return response

    def loop(self):
        # Gerçek geçen süre: timer tam periyotla çalışmayabilir (sim saati adımlı, CPU yoğun).
        now = self.get_clock().now()
        if self.last_tick is None:
            dt = self.dt                                    # ilk döngü: nominal
        else:
            dt = (now - self.last_tick).nanoseconds * 1e-9  # saniyeye çevir
        self.last_tick = now
        # Saat zıplamasına (duraklatma, reset) karşı: hız bir anda fırlamasın.
        dt = clamp(dt, 0.0, 5.0 * self.dt)

        cmd, stamp = self.active_input()
        fresh = self.is_fresh(stamp)

        # Durum değiştiğinde bir kez log bas (her döngüde basarsak terminal dolar).
        if not fresh and not self.timed_out:
            self.get_logger().warn('Komut kesildi (watchdog) -> araç durduruluyor')
        elif fresh and self.timed_out:
            self.get_logger().info('Komut alınıyor -> sürüş serbest')
        self.timed_out = not fresh

        # E-stop her şeyden önce gelir: rampa yok, anında sıfır.
        if self.estop:
            self.v_out = 0.0          # reset sonrası rampa sıfırdan başlasın
            self.curv = 0.0
            self.w_out = 0.0
            self.send(0.0, 0.0)
            return

        # Hedef hız: taze komut varsa o, yoksa dur.
        target_v = cmd.linear.x if fresh else 0.0

        # Eğrilik κ = ω/v: direksiyon açısının karşılığı, hızdan bağımsız.
        # Komut v≈0 (fren) ya da watchdog ise son κ korunur: araç aynı yay üzerinde durur.
        if fresh and abs(cmd.linear.x) > self.stop_vel:
            self.curv = cmd.angular.z / cmd.linear.x

        # [1] Hız limiti
        target_v = clamp(target_v, -self.max_rev, self.max_vel)

        # [2] Rampa: hız bir döngüde en fazla limit*dt kadar değişebilir
        self.v_out = self.ramp(self.v_out, target_v, dt)

        # [3] Direksiyon limiti eğrilik üzerinde, sonra ω = κ · v_out (v=0 ise ω=0)
        self.curv = clamp(self.curv, -self.max_curv, self.max_curv)
        self.w_out = self.curv * self.v_out
        self.send(self.v_out, self.w_out)

    def send(self, v, w):
        # Controller'a giden TEK yayın noktası. Damga: komutun üretildiği an (sim zamanı).
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.base_frame
        out.twist.linear.x = v
        out.twist.angular.z = w
        self.cmd_pub.publish(out)

    def ramp(self, current, target, dt):
        # Hız büyüklüğü artıyorsa hızlanma, azalıyorsa ya da yön değişiyorsa frenleme.
        speeding_up = abs(target) > abs(current) and current * target >= 0
        limit = (self.max_accel if speeding_up else self.max_decel) * dt
        return current + clamp(target - current, -limit, limit)

    def publish_status(self):
        msg = String()
        msg.data = (f'mode={self.mode_name()} estop={self.estop} '
                    f'cmd={"TIMEOUT" if self.timed_out else "OK"} '
                    f'v={self.v_out:.2f} w={self.w_out:.2f}')
        self.status_pub.publish(msg)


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
