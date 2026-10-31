"""Çarpışma koruması hesabı (ROS'tan bağımsız, testli).

Aracın önündeki YOL boyunca (düz giderken şerit, dönerken direksiyonun çizeceği yay) en yakın
engele kalan mesafeyi bulur ve o mesafede durabilecek en yüksek hızı verir.

    düz (κ≈0):            ════════●══►        yay (κ≠0):        ╭──●
                         araç   engel                          ╱
                                                         araç ╱
"""

import math


def path_clearance(points, curvature, half_width, front_x, max_dist):
    """Araç önündeki yol üzerindeki en yakın engele kalan mesafe (m), yoksa inf.

    Args:
        points: [(x, y), ...] engel noktaları, base_link çerçevesinde (x ileri, y sol).
        curvature: κ = 1/R (1/m), + = sola dönüş. ~0 ise düz yol.
        half_width: koridorun yarı genişliği (araç yarı genişliği + pay).
        front_x: aracın burnunun base_link'e göre x'i; mesafe burundan ölçülür.
        max_dist: bu kadar ileriye bakılır.
    """
    best = math.inf
    for x, y in points:
        if abs(curvature) < 1e-3:
            # Düz yol: önde ve şeridin içinde mi?
            if x <= 0.0 or abs(y) > half_width:
                continue
            s = x
        else:
            # Yay: dönme merkezi (0, R). Noktanın yaya yanal uzaklığı ve yay boyunca açısı.
            R = 1.0 / curvature
            lateral = abs(math.hypot(x, y - R) - abs(R))
            if lateral > half_width:
                continue
            theta = math.atan2(x, abs(R) - y * math.copysign(1.0, R))
            if theta <= 0.0:                 # arkada kalıyor
                continue
            s = abs(R) * theta
        d = s - front_x
        # Burnun gerisindeki nokta aracın YANINDADIR (slalomda yanından geçilen koni):
        # durmak onu çözmez, sayarsak araç kilitlenir (31 Ekim ilk otonom koşu bulgusu).
        if 0.0 < d < max_dist:
            best = min(best, d)
    return best


def allowed_speed(clearance, decel, stop_margin):
    """Engele `clearance` kalmışken, `stop_margin` kadar önünde durabilecek en yüksek hız.

    v² = 2·a·d  ->  v = √(2·a·(clearance − stop_margin))
    """
    if math.isinf(clearance):
        return math.inf
    return math.sqrt(2.0 * decel * max(clearance - stop_margin, 0.0))
