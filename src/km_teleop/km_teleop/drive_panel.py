"""Kara Muhafız sürüş paneli: klavye ile manuel sürüş, güvenlik komutları ve canlı durum.

Panel sadece /cmd_vel_manual'a yazar; controller'a giden yol her zaman safety_node'dan geçer.
"""

import math
import signal
import sys
import time

from geometry_msgs.msg import Twist
from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtWidgets import (QApplication, QGridLayout, QHBoxLayout, QLabel,
                                         QProgressBar, QPushButton, QSlider, QVBoxLayout,
                                         QWidget)
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

STATUS_STALE_SEC = 1.0   # bu kadar süre /safety/status gelmezse "bağlantı yok" göster

DRIVE_KEYS = {Qt.Key_W, Qt.Key_S, Qt.Key_A, Qt.Key_D}

STYLE = """
QWidget { background: #1e2227; color: #e6e6e6; font-size: 14px; }
QLabel#title { font-size: 20px; font-weight: bold; }
QLabel#badge { border-radius: 6px; padding: 6px 10px; font-weight: bold; }
QLabel#value { font-size: 22px; font-weight: bold; }
QLabel#help { color: #9aa4ad; font-size: 13px; }
QLabel#warn { color: #ffb347; font-weight: bold; }
QPushButton { border-radius: 8px; padding: 10px; font-weight: bold; background: #3a4048; }
QPushButton:hover { background: #4a515b; }
QPushButton#estop { background: #c62828; font-size: 22px; min-height: 64px; }
QPushButton#estop:hover { background: #e53935; }
QPushButton#mission { background: #2e7d32; }
QPushButton#mission:hover { background: #388e3c; }
QProgressBar { border: 1px solid #4a515b; border-radius: 4px; text-align: center; height: 18px; }
QProgressBar::chunk { background: #2e7d32; }
"""


class TeleopNode(Node):
    """ROS tarafı: yayıncılar, abonelik ve servis istemcileri. Arayüzden habersiz."""

    def __init__(self):
        super().__init__('teleop_panel')

        self.declare_parameter('publish_rate_hz', 20.0)    # watchdog için sabit yayın hızı
        self.declare_parameter('max_forward_speed', 1.5)   # hız seviyesi üst sınırı
        self.declare_parameter('max_reverse_speed', 0.5)   # geri vites hızı üst sınırı
        self.declare_parameter('default_speed', 0.6)       # açılıştaki hız seviyesi
        self.declare_parameter('speed_step', 0.1)          # Q/E ile seviye değişimi
        self.declare_parameter('max_steering_angle', 0.47)  # sanal açı, safety ile aynı
        self.declare_parameter('steer_rate', 0.8)          # A/D basılıyken açı değişimi (rad/s)
        self.declare_parameter('steer_return_rate', 1.5)   # bırakınca ortalanma hızı (rad/s)
        self.declare_parameter('wheelbase', 1.10)
        self.p = {name: self.get_parameter(name).value for name in (
            'publish_rate_hz', 'max_forward_speed', 'max_reverse_speed', 'default_speed',
            'speed_step', 'max_steering_angle', 'steer_rate', 'steer_return_rate', 'wheelbase')}

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_manual', 10)
        self.estop_pub = self.create_publisher(Bool, 'safety/estop', 10)
        self.reset_cli = self.create_client(Trigger, 'safety/reset')
        self.mode_cli = self.create_client(SetBool, 'safety/set_mode')
        self.start_cli = self.create_client(Trigger, 'autonomy/start')
        self.stop_cli = self.create_client(Trigger, 'autonomy/stop')
        self.create_subscription(String, 'safety/status', self.status_cb, 10)
        self.create_subscription(String, 'autonomy/status', self.mission_cb, 10)

        self.status = {}             # son durum, örn. {'mode': 'MANUAL', 'estop': 'False', ...}
        self.status_time = None      # duvar saati; safety_node canlı mı diye bakmak için
        self.last_reply = 'Hazır'    # son servis cevabı (ekranda gösterilir)
        self.mission = {}            # son otonomi durumu, örn. {'state': 'SÜR', 'wp': '12/131'}
        self.mission_time = None

    def status_cb(self, msg):
        # "mode=AUTO estop=False cmd=OK v=0.85 w=0.20" -> sözlük
        self.status = dict(item.split('=', 1) for item in msg.data.split())
        self.status_time = time.monotonic()

    def mission_cb(self, msg):
        # "state=SÜR wp=12/131 v=1.00 k=0.05 pitch=0" -> sözlük
        self.mission = dict(item.split('=', 1) for item in msg.data.split())
        self.mission_time = time.monotonic()

    def mission_alive(self):
        return (self.mission_time is not None
                and time.monotonic() - self.mission_time < STATUS_STALE_SEC)

    def safety_alive(self):
        return (self.status_time is not None
                and time.monotonic() - self.status_time < STATUS_STALE_SEC)

    def send(self, v, w):
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.cmd_pub.publish(msg)

    def press_estop(self):
        self.estop_pub.publish(Bool(data=True))
        self.last_reply = 'E-STOP basıldı'
        self.get_logger().warn('Operatör E-STOP bastı')

    def request_reset(self):
        self.call(self.reset_cli, Trigger.Request())

    def request_mode(self, auto):
        self.call(self.mode_cli, SetBool.Request(data=auto))

    def start_mission(self):
        # Operatör görevi başlatır: gerekirse önce AUTO'ya geç (safety: araç durmuş olmalı),
        # mod kabul edilirse görevi başlat. Reddedilirse görev başlamaz.
        def start():
            self.call(self.start_cli, Trigger.Request())
        if self.status.get('mode') == 'AUTO':
            start()
        else:
            self.call(self.mode_cli, SetBool.Request(data=True), on_ok=start)

    def stop_mission(self):
        self.call(self.stop_cli, Trigger.Request())

    def call(self, client, request, on_ok=None):
        # Asenkron çağrı: arayüz cevap beklerken donmaz, cevap gelince reply_cb çalışır.
        if not client.service_is_ready():
            self.last_reply = f'Servis yok: {client.srv_name} (node çalışıyor mu?)'
            self.get_logger().error(self.last_reply)
            return
        future = client.call_async(request)
        future.add_done_callback(lambda f: self.reply_cb(f, on_ok))

    def reply_cb(self, future, on_ok=None):
        result = future.result()
        self.last_reply = ('✔ ' if result.success else '✘ ') + result.message
        # Ekranda görünen cevap log dosyasına da düşsün (ret sebepleri sonradan aranabilsin).
        # İki ayrı satır: rclpy aynı satırdan farklı seviyede log basılmasına izin vermiyor.
        if result.success:
            self.get_logger().info(f'Servis cevabı: {self.last_reply}')
        else:
            self.get_logger().warn(f'Servis cevabı: {self.last_reply}')
        if result.success and on_ok:
            on_ok()                  # zincir: ör. AUTO kabul edildi -> görevi başlat


class DrivePanel(QWidget):
    """Arayüz tarafı: tuşları okur, 20 Hz'de komut üretir, durumu gösterir."""

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.p = node.p
        self.dt = 1.0 / self.p['publish_rate_hz']
        self.held = set()                       # şu an basılı tutulan sürüş tuşları
        self.steer = 0.0                        # direksiyon açısı δ (rad, + = sol)
        self.speed_level = self.p['default_speed']
        self.v_cmd = 0.0

        self.setWindowTitle('Kara Muhafız · Sürüş Paneli')
        self.setStyleSheet(STYLE)
        self.setFocusPolicy(Qt.StrongFocus)     # klavye olayları bu pencereye gelsin
        self.build_ui()

        # Tek zamanlayıcı: ROS callback'lerini işle + komut yayınla + ekranı güncelle.
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(int(self.dt * 1000))

    # ---------- Arayüz kurulumu ----------

    def build_ui(self):
        title = QLabel('KARA MUHAFIZ · Sürüş Paneli')
        title.setObjectName('title')

        self.mode_badge = self.badge()
        self.estop_badge = self.badge()
        self.cmd_badge = self.badge()
        self.link_badge = self.badge()
        self.mission_badge = self.badge()
        badges = QHBoxLayout()
        for b in (self.mode_badge, self.mission_badge, self.estop_badge, self.cmd_badge,
                  self.link_badge):
            badges.addWidget(b)

        self.level_bar = QProgressBar()
        self.level_bar.setRange(0, int(self.p['max_forward_speed'] * 100))
        self.target_label = self.value_label()
        self.actual_label = self.value_label()
        self.steer_slider = QSlider(Qt.Horizontal)
        steer_max = int(self.p['max_steering_angle'] * 100)
        self.steer_slider.setRange(-steer_max, steer_max)
        self.steer_slider.setEnabled(False)      # sadece gösterge
        self.steer_slider.setInvertedAppearance(True)   # + (sol) solda görünsün
        self.steer_label = self.value_label()

        grid = QGridLayout()
        grid.addWidget(QLabel('Hız seviyesi (Q/E)'), 0, 0)
        grid.addWidget(self.level_bar, 0, 1)
        grid.addWidget(QLabel('Panelin istediği'), 1, 0)
        grid.addWidget(self.target_label, 1, 1)
        grid.addWidget(QLabel('Araca giden (safety)'), 2, 0)
        grid.addWidget(self.actual_label, 2, 1)
        grid.addWidget(QLabel('Direksiyon (A/D)'), 3, 0)
        grid.addWidget(self.steer_slider, 3, 1)
        grid.addWidget(self.steer_label, 4, 1)

        estop_btn = self.button('E-STOP  (Boşluk)', self.node.press_estop, 'estop')
        reset_btn = self.button('RESET  (R)', self.node.request_reset)
        self.mode_btn = self.button('MOD DEĞİŞTİR  (M)', self.toggle_mode)
        start_btn = self.button('GÖREVİ BAŞLAT  (G)', self.node.start_mission, 'mission')
        stop_btn = self.button('GÖREVİ DURDUR  (X)', self.node.stop_mission)
        buttons = QHBoxLayout()
        buttons.addWidget(estop_btn, 2)
        buttons.addWidget(reset_btn, 1)
        buttons.addWidget(self.mode_btn, 1)
        mission_row = QHBoxLayout()
        mission_row.addWidget(start_btn, 2)
        mission_row.addWidget(stop_btn, 1)

        self.reply_label = QLabel()
        self.focus_label = QLabel()
        self.focus_label.setObjectName('warn')
        help_label = QLabel('W/S: ileri/geri (basılı tut)   A/D: direksiyon   Q/E: hız seviyesi\n'
                            'Boşluk: E-STOP   R: reset   M: MANUAL/AUTO   G: görevi başlat   '
                            'X: görevi durdur')
        help_label.setObjectName('help')

        layout = QVBoxLayout(self)
        layout.addWidget(title)
        layout.addLayout(badges)
        layout.addLayout(grid)
        layout.addLayout(buttons)
        layout.addLayout(mission_row)
        layout.addWidget(self.reply_label)
        layout.addWidget(self.focus_label)
        layout.addWidget(help_label)
        self.resize(720, 520)

    def badge(self):
        label = QLabel()
        label.setObjectName('badge')
        label.setAlignment(Qt.AlignCenter)
        return label

    def value_label(self):
        label = QLabel()
        label.setObjectName('value')
        return label

    def button(self, text, slot, name=None):
        btn = QPushButton(text)
        if name:
            btn.setObjectName(name)
        # Butonlar odağı çalmasın: yoksa Boşluk tuşu odaktaki butona "tıklar".
        btn.setFocusPolicy(Qt.NoFocus)
        btn.clicked.connect(slot)
        return btn

    # ---------- Klavye ----------

    def keyPressEvent(self, event):
        if event.isAutoRepeat():        # işletim sisteminin sahte tekrarlarını yok say
            return
        key = event.key()
        if key in DRIVE_KEYS:
            self.held.add(key)
        elif key == Qt.Key_Space:
            self.node.press_estop()
        elif key == Qt.Key_R:
            self.node.request_reset()
        elif key == Qt.Key_M:
            self.toggle_mode()
        elif key == Qt.Key_G:
            self.node.start_mission()
        elif key == Qt.Key_X:
            self.node.stop_mission()
        elif key == Qt.Key_E:
            self.change_level(+self.p['speed_step'])
        elif key == Qt.Key_Q:
            self.change_level(-self.p['speed_step'])

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        self.held.discard(event.key())

    def focusOutEvent(self, event):
        # Pencere odağı kaybedince (ör. Gazebo'ya tıklandı) tuş bırakma olayları artık
        # bize gelmez. Tuşları "bırakılmış" sayıyoruz: araç durur.
        self.held.clear()
        super().focusOutEvent(event)

    def change_level(self, delta):
        top = self.p['max_forward_speed']
        self.speed_level = min(top, max(self.p['speed_step'], self.speed_level + delta))

    def toggle_mode(self):
        mode = self.node.status.get('mode')
        if mode is None:
            self.node.last_reply = '✘ Mod bilinmiyor: safety_node durumu gelmiyor'
            return
        self.node.request_mode(mode != 'AUTO')

    # ---------- Döngü ----------

    def tick(self):
        if not rclpy.ok():
            QApplication.quit()
            return
        for _ in range(10):             # birikmiş ROS callback'lerini işle (bekleme yok)
            rclpy.spin_once(self.node, timeout_sec=0.0)

        self.update_steer()
        self.v_cmd = self.compute_speed()
        # Açı -> dönüş hızı: aynı açı her hızda aynı dönüş yarıçapını verir.
        w_cmd = self.v_cmd * math.tan(self.steer) / self.p['wheelbase']
        self.node.send(self.v_cmd, w_cmd)
        self.refresh()

    def compute_speed(self):
        fwd = Qt.Key_W in self.held
        rev = Qt.Key_S in self.held
        if fwd and not rev:
            return self.speed_level
        if rev and not fwd:
            return -min(self.speed_level, self.p['max_reverse_speed'])
        return 0.0                      # hiçbiri ya da ikisi birden: dur

    def update_steer(self):
        left = Qt.Key_A in self.held
        right = Qt.Key_D in self.held
        limit = self.p['max_steering_angle']
        if left != right:               # sadece biri basılı: o yöne dön
            target, rate = (limit if left else -limit), self.p['steer_rate']
        else:                           # hiçbiri ya da ikisi: ortala
            target, rate = 0.0, self.p['steer_return_rate']
        step = rate * self.dt
        self.steer += max(-step, min(step, target - self.steer))

    # ---------- Ekran ----------

    def refresh(self):
        st = self.node.status
        alive = self.node.safety_alive()

        mode = st.get('mode', '?')
        self.set_badge(self.mode_badge, f'MOD: {mode}',
                       '#6a1b9a' if mode == 'AUTO' else '#1565c0')
        estop = st.get('estop') == 'True'
        self.set_badge(self.estop_badge, 'E-STOP AKTİF' if estop else 'E-STOP: kapalı',
                       '#c62828' if estop else '#3a4048')
        cmd_ok = st.get('cmd') == 'OK'
        self.set_badge(self.cmd_badge, 'KOMUT: OK' if cmd_ok else 'KOMUT: YOK (watchdog)',
                       '#2e7d32' if cmd_ok else '#5d4037')
        self.set_badge(self.link_badge, 'safety_node: bağlı' if alive else 'safety_node: YOK',
                       '#2e7d32' if alive else '#c62828')
        mstate = self.node.mission.get('state', '—') if self.node.mission_alive() else '—'
        colors = {'SÜR': '#6a1b9a', 'BİTTİ': '#2e7d32', 'KONUM_YOK': '#c62828'}
        mcolor = colors.get(mstate, '#3a4048')
        wp = self.node.mission.get('wp', '') if mstate == 'SÜR' else ''
        self.set_badge(self.mission_badge, f'GÖREV: {mstate} {wp}'.strip(), mcolor)

        self.level_bar.setValue(int(self.speed_level * 100))
        self.level_bar.setFormat(f'{self.speed_level:.1f} m/s')
        self.target_label.setText(f'{self.v_cmd:+.2f} m/s')
        self.actual_label.setText(f"{st.get('v', '—')} m/s   ω {st.get('w', '—')} rad/s"
                                  if alive else '—')
        self.steer_slider.setValue(int(self.steer * 100))
        side = 'sol' if self.steer > 0.01 else 'sağ' if self.steer < -0.01 else 'orta'
        self.steer_label.setText(f'{self.steer:+.2f} rad ({side})')

        self.reply_label.setText(self.node.last_reply)
        if mode == 'AUTO':
            self.focus_label.setText('AUTO modda: sürüş tuşları etkisiz, E-STOP çalışır')
        elif not self.isActiveWindow():
            self.focus_label.setText('Pencere odakta değil: sürüş devre dışı (tıkla)')
        else:
            self.focus_label.setText('')

    def set_badge(self, label, text, color):
        label.setText(text)
        label.setStyleSheet(f'background: {color};')

    def closeEvent(self, event):
        self.node.send(0.0, 0.0)
        super().closeEvent(event)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
    app = QApplication(sys.argv)
    # Ctrl+C: Qt döngüsünü kapat (Python sinyali QTimer sayesinde 50 ms içinde işlenir).
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    panel = DrivePanel(node)
    panel.show()
    try:
        app.exec_()
    finally:
        if rclpy.ok():
            node.send(0.0, 0.0)          # çıkarken son söz "dur" olsun
        node.destroy_node()
        rclpy.try_shutdown()
