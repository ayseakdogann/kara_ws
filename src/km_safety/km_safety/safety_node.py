"""Güvenlik kapısı: bütün hareket komutları buradan geçerek controller'a gider."""

import math

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String  # String: durum yayını için
from std_srvs.srv import SetBool, Trigger  # SetBool: mod servisi için

from km_safety.collision import allowed_speed, path_clearance


def clamp(value, low, high):
    """value'yu [low, high] aralığına sıkıştır."""
    return max(low, min(high, value))


class SafetyNode(Node):

    def __init__(self):
        super().__init__('safety_node')

        # Parametreler: buradaki sayılar sadece varsayılan, asıl değerler safety.yaml'dan gelir
        # (birimler: m/s, m/s², rad, m, s, Hz).
        defaults = {
            'rate_hz': 50.0,             # güvenlik döngüsü frekansı
            'cmd_timeout': 0.3,          # watchdog: bu kadar sn komut yoksa dur
            'status_rate_hz': 5.0,       # /safety/status frekansı
            'max_linear_vel': 1.5,       # ileri azami hız
            'max_reverse_vel': 0.5,      # geri azami hız (pozitif yaz)
            'max_accel': 0.8,            # hızlanma limiti
            'max_decel': 1.5,            # frenleme limiti
            'max_steering_angle': 0.47,  # sanal açı; iç teker 0.57 (eklem sınırı 0.6)
            'wheelbase': 1.10,           # dingil mesafesi (URDF'den)
            'stop_vel': 0.01,            # bu hızın altı "durmuş" sayılır
            'base_frame': 'base_footprint',  # çıkış komutunun çerçevesi
            # Çarpışma koruması (/scan): yol üzerindeki engele göre hız sınırı
            'collision_enabled': True,
            'lidar_x': 0.65,             # LiDAR'ın base_link'e göre x'i
            'front_x': 0.75,             # aracın burnu (mesafe buradan)
            'corridor_half_width': 0.58,  # teker dışı 0.53 + 0.05
            'stop_margin': 0.50,         # engelin bu kadar önünde dur
            'check_distance': 6.0,       # bu kadar ileriye bak
            'scan_timeout': 0.5,         # /scan bu kadar gelmezse ileri gitme
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = p = {name: self.get_parameter(name).value for name in defaults}

        rate_hz, timeout = p['rate_hz'], p['cmd_timeout']
        self.cmd_timeout = Duration(seconds=timeout)
        self.max_vel, self.max_rev = p['max_linear_vel'], p['max_reverse_vel']
        self.max_accel, self.max_decel = p['max_accel'], p['max_decel']
        self.stop_vel, self.base_frame = p['stop_vel'], p['base_frame']
        # Azami eğrilik κ_max = tan(δ_max) / L  (1/m). |κ| ≤ κ_max <=> direksiyon ≤ δ_max
        self.max_curv = math.tan(p['max_steering_angle']) / p['wheelbase']

        self.scan_points = []     # son /scan'deki engel noktaları (base_link)
        self.scan_stamp = None
        self.clearance = math.inf
        self.scan_lost = False
        self.blocked = False      # çarpışma koruması ileri hareketi durdurdu mu (log için)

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
        self.bad_input = set()  # geçersiz (NaN/inf) komut gönderen kaynaklar (log için)

        self.auto_mode = False  # False = MANUAL, True = AUTO. Başlangıç: MANUAL
        self.timed_out = True   # başlangıçta komut yok sayılır -> araç durur
        self.estop = False      # True = acil duruş kilitli, sadece reset servisi kaldırır

        self.create_subscription(Twist, 'cmd_vel_manual', self.manual_cb, 10)
        self.create_subscription(Twist, 'cmd_vel_auto', self.auto_cb, 10)
        self.create_subscription(Bool, 'safety/estop', self.estop_cb, 10)
        self.create_subscription(LaserScan, 'scan', self.scan_cb, 10)
        self.create_service(Trigger, 'safety/reset', self.reset_cb)
        self.create_service(SetBool, 'safety/set_mode', self.set_mode_cb)

        # Çıkış zaman damgalı: controller'ın güncel arayüzü TwistStamped bekliyor.
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_out', 10)
        self.status_pub = self.create_publisher(String, 'safety/status', 10)
        self.create_timer(1.0 / rate_hz, self.loop)
        self.create_timer(1.0 / p['status_rate_hz'], self.publish_status)

        self.get_logger().info(f'safety_node başladı: {rate_hz} Hz, timeout {timeout} s')

    def manual_cb(self, msg):
        # Callback sadece kaydeder; karar vermek döngünün işi.
        if self.valid(msg, 'cmd_vel_manual'):
            self.manual_cmd = msg
            self.manual_stamp = self.get_clock().now()

    def valid(self, msg, source):
        # NaN/inf komut reddedilir ve zaman damgası güncellenmez -> watchdog aracı durdurur.
        # Neden şart: NaN ile her karşılaştırma False döner, clamp(NaN) azami hızı verirdi.
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.bad_input.discard(source)
            return True
        if source not in self.bad_input:    # kaynak başına bir kez logla
            self.get_logger().error(f'{source}: geçersiz komut (NaN/inf) reddedildi')
            self.bad_input.add(source)
        return False

    def scan_cb(self, msg):
        # LiDAR çerçevesindeki noktaları base_link'e taşı (LiDAR gövdeye sabit, sadece x farkı)
        lx, a0, da = self.p['lidar_x'], msg.angle_min, msg.angle_increment
        self.scan_points = [(r * math.cos(a0 + k * da) + lx, r * math.sin(a0 + k * da))
                            for k, r in enumerate(msg.ranges) if math.isfinite(r)]
        self.scan_stamp = self.get_clock().now()

    def auto_cb(self, msg):
        if self.valid(msg, 'cmd_vel_auto'):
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
        # Yaş negatifse saat geri gitmiş (Gazebo reset): komut "gelecekten" sayılmasın, bayat.
        if stamp is None:
            return False
        age = self.get_clock().now() - stamp
        return Duration() <= age < self.cmd_timeout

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
        # Direksiyon limiti eğrilik üzerinde. Çarpışma kontrolünden ÖNCE: koridor, aracın
        # gerçekten çizeceği (sınırlanmış) yay üzerinde aranmalı, istenen daha keskin yayda değil.
        self.curv = clamp(self.curv, -self.max_curv, self.max_curv)

        # [1] Hız limiti
        target_v = clamp(target_v, -self.max_rev, self.max_vel)

        # [1b] Çarpışma koruması: LiDAR kontrolü HER döngüde (araç dururken de kesinti fark
        # edilsin); hız sınırı sadece ileri (arkada sensör yok, geri hız zaten 0.5 m/s).
        if self.p['collision_enabled']:
            limit = self.collision_limit()
            if target_v > 0.0:
                if not self.scan_lost:   # LiDAR yokken sebep "kesildi" logunda; "engel" yanıltır
                    self.log_blocked(limit < self.stop_vel)
                target_v = min(target_v, limit)

        # [2] Rampa: hız bir döngüde en fazla limit*dt kadar değişebilir
        self.v_out = self.ramp(self.v_out, target_v, dt)

        # [3] ω = κ · v_out (v=0 ise ω=0); κ yukarıda sınırlandı
        self.w_out = self.curv * self.v_out
        self.send(self.v_out, self.w_out)

    def collision_limit(self):
        """Yol üzerindeki engele göre izin verilen ileri hız. LiDAR verisi yoksa 0."""
        lost = (self.scan_stamp is None or self.get_clock().now() - self.scan_stamp
                > Duration(seconds=self.p['scan_timeout']))
        # Durum değişince bir kez log. İki ayrı satır: rclpy aynı satırdan farklı seviyede
        # log basılmasına izin vermiyor (ValueError; testte safety_node'u çökertti).
        if lost and not self.scan_lost and self.scan_stamp is None:
            self.get_logger().warn('LiDAR (/scan) bekleniyor -> gelene kadar ileri hareket yok')
        elif lost and not self.scan_lost:
            self.get_logger().error('LiDAR (/scan) kesildi -> ileri hareket yok')
        elif not lost and self.scan_lost:
            self.get_logger().info('/scan geliyor -> çarpışma koruması aktif')
        self.scan_lost = lost
        if lost:
            self.clearance = math.nan
            return 0.0
        self.clearance = path_clearance(self.scan_points, self.curv,
                                        self.p['corridor_half_width'], self.p['front_x'],
                                        self.p['check_distance'])
        return allowed_speed(self.clearance, self.max_decel, self.p['stop_margin'])

    def log_blocked(self, blocked):
        # "Araç neden durdu?" sorusunun en sık cevabı: durum değişince bir kez logla.
        if blocked and not self.blocked:
            self.get_logger().warn(
                f'Yolda engel ({self.clearance:.2f} m): çarpışma koruması ileri hareketi durdurdu')
        elif not blocked and self.blocked:
            self.get_logger().info('Yol açıldı: çarpışma koruması ileri harekete izin veriyor')
        self.blocked = blocked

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
                    f'v={self.v_out:.2f} w={self.w_out:.2f} '
                    f'obs={"LOST" if self.scan_lost else f"{self.clearance:.2f}"}')
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyNode()
    try:
        rclpy.spin(node)        # callback ve timer'ları çalıştırmaya devam et
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C ya da launch SIGTERM
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
