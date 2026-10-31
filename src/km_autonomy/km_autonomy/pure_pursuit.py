"""Pure pursuit yol takibi (ROS'tan bağımsız, testli).

                           ● hedef (rotada Ld kadar ileride)
                         ╱ │
                     ╱     │ y  (hedefin araca göre yanal uzaklığı)
                 ╱  Ld     │
   ══[ARAÇ]══════════════════► araç yönü
   arka dingil

Arka dingilden hedefe giden çember yayının eğriliği: κ = 2·y / Ld².  Dönüş hızı: ω = κ·v.
"""

import math


def nearest_index(points, x, y, start=0, window=None):
    """(x, y)'ye en yakın rota noktası. window verilirse sadece [start, start+window] aranır
    (yılan parkurda yan şeridin noktasına "atlamamak" için)."""
    end = len(points) if window is None else min(len(points), start + window + 1)
    best, best_d = start, math.inf
    for i in range(start, end):
        d = math.hypot(points[i][0] - x, points[i][1] - y)
        if d < best_d:
            best, best_d = i, d
    return best


def lookahead_point(points, start, x, y, lookahead):
    """start'tan itibaren (x, y)'ye en az `lookahead` uzaktaki ilk rota noktası.

    Yoksa son nokta (rotanın sonuna yaklaşıldı)."""
    for i in range(start, len(points)):
        if math.hypot(points[i][0] - x, points[i][1] - y) >= lookahead:
            return i
    return len(points) - 1


def to_vehicle(x, y, yaw, px, py):
    """Dünya noktası (px, py) -> araç çerçevesi (ileri, sol)."""
    dx, dy = px - x, py - y
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def curvature(x, y, yaw, px, py):
    """Arka dingil (x, y, yaw)'dan hedef (px, py)'ye giden yayın eğriliği κ = 2·y_l / L²."""
    xl, yl = to_vehicle(x, y, yaw, px, py)
    d2 = xl * xl + yl * yl
    return 0.0 if d2 < 1e-9 else 2.0 * yl / d2


def speed_profile(kappa, pitch, dist_to_goal, cruise, max_lat_accel, slope_pitch, slope_speed,
                  slowdown_dist, min_speed):
    """Duruma göre hedef hız: en kısıtlayıcı kural kazanır.

    - Viraj: yanal ivme a = v²·|κ| sınırı -> v ≤ √(a_max / |κ|)
    - Eğim: |pitch| > slope_pitch ise v ≤ slope_speed (yokuş/yan eğim)
    - Bitiş: son slowdown_dist metrede doğrusal yavaşla (en az min_speed)
    """
    v = cruise
    if abs(kappa) > 1e-6:
        v = min(v, math.sqrt(max_lat_accel / abs(kappa)))
    if abs(pitch) > slope_pitch:
        v = min(v, slope_speed)
    if dist_to_goal < slowdown_dist:
        v = min(v, max(min_speed, cruise * dist_to_goal / slowdown_dist))
    return v
