"""Pure pursuit testleri.

Çalıştırma (kara_ws içinde):
  PYTHONPATH=src/km_autonomy python3 -m pytest src/km_autonomy/test/test_pure_pursuit.py -v
"""

import math

from km_autonomy.pure_pursuit import (curvature, lookahead_point, nearest_index,
                                      speed_profile, to_vehicle)

LINE = [(float(i), 0.0) for i in range(20)]          # x ekseni boyunca düz rota


def test_to_vehicle_dogrular():
    # araç (1, 1)'de kuzeye (yaw 90°) bakıyor; (1, 3) 2 m önünde, (0, 1) 1 m solunda
    xl, yl = to_vehicle(1, 1, math.pi / 2, 1, 3)
    assert abs(xl - 2) < 1e-9 and abs(yl) < 1e-9
    xl, yl = to_vehicle(1, 1, math.pi / 2, 0, 1)
    assert abs(xl) < 1e-9 and abs(yl - 1) < 1e-9


def test_rotada_duz_giderken_egrilik_sifir():
    assert abs(curvature(3.0, 0.0, 0.0, 5.0, 0.0)) < 1e-9


def test_rotanin_solundaysa_saga_doner():
    # araç rotanın 0.5 m solunda (y=+0.5), rotaya paralel: hedef sağda -> κ < 0 (sağa)
    assert curvature(3.0, 0.5, 0.0, 5.0, 0.0) < 0


def test_rotanin_sagindaysa_sola_doner():
    assert curvature(3.0, -0.5, 0.0, 5.0, 0.0) > 0


def test_egrilik_formulu():
    # hedef araç çerçevesinde (2, 1): κ = 2·1 / (4+1) = 0.4
    assert abs(curvature(0, 0, 0, 2, 1) - 0.4) < 1e-9


def test_cember_uzerindeki_hedef_tam_cember_egriligi():
    # R=3 m sola çember (merkez (0,3)); çember üzerindeki her hedef κ = 1/3 vermeli
    R = 3.0
    for ang in (0.3, 0.6, 1.0):
        px, py = R * math.sin(ang), R * (1 - math.cos(ang))
        assert abs(curvature(0, 0, 0, px, py) - 1 / R) < 1e-9


def test_en_yakin_nokta_pencere_ile():
    pts = [(0, 0), (1, 0), (2, 0), (2, 3), (1, 3), (0, 3)]   # iki paralel şerit (3 m arayla)
    assert nearest_index(pts, 0.1, 2.0) == 5                 # pencere yok: üst şeride atlar
    assert nearest_index(pts, 0.1, 2.0, start=0, window=2) == 0   # pencere: kendi şeridinde


def test_ileri_bakis_noktasi():
    assert lookahead_point(LINE, 0, 0.0, 0.0, 2.5) == 3
    assert lookahead_point(LINE, 0, 0.0, 0.0, 100.0) == len(LINE) - 1   # yoksa son nokta


def test_hiz_profili():
    args = dict(cruise=1.0, max_lat_accel=0.5, slope_pitch=0.14, slope_speed=0.5,
                slowdown_dist=3.0, min_speed=0.2)
    assert speed_profile(0.0, 0.0, 50, **args) == 1.0                       # düz yol
    assert speed_profile(0.45, 0.0, 50, **args) == 1.0                      # √(0.5/0.45)=1.05 > 1
    assert speed_profile(2.0, 0.0, 50, **args) == 0.5                       # √(0.5/2) = 0.5
    assert speed_profile(0.0, 0.3, 50, **args) == 0.5                       # yokuş
    assert abs(speed_profile(0.0, 0.0, 1.5, **args) - 0.5) < 1e-9           # bitişe 1.5 m
    assert speed_profile(0.0, 0.0, 0.1, **args) == 0.2                      # en az min_speed
