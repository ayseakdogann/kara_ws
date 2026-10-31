"""Çarpışma koruması testleri.

Çalıştırma (kara_ws içinde):
  PYTHONPATH=src/km_safety python3 -m pytest src/km_safety/test/test_collision.py -v
"""

import math

from km_safety.collision import allowed_speed, path_clearance

HW, FRONT, MAXD = 0.58, 0.75, 6.0


def clr(points, curv=0.0):
    return path_clearance(points, curv, HW, FRONT, MAXD)


def test_bos_yol():
    assert math.isinf(clr([]))


def test_duz_onde_engel():
    # burundan 2.0 m ileride (base x = 2.75) tam önde
    assert abs(clr([(2.75, 0.0)]) - 2.0) < 1e-9


def test_duz_yanda_engel_yolda_degil():
    # şerit bariyeri gibi: yanda 1.55 m -> koridor dışı
    assert math.isinf(clr([(3.0, 1.55), (3.0, -1.55)]))


def test_arkada_engel_sayilmaz():
    assert math.isinf(clr([(-2.0, 0.0)]))


def test_yandaki_koni_yolu_kapatmaz():
    # Slalom: koni burnun gerisinde, aracın yanında (yanlamasına 0.55 m < koridor). Kilitlememeli.
    assert math.isinf(clr([(0.3, 0.55), (0.6, -0.55)]))


def test_uzak_engel_bakilmaz():
    assert math.isinf(clr([(FRONT + MAXD + 1.0, 0.0)]))


def test_en_yakin_secilir():
    assert abs(clr([(5.0, 0.0), (2.0, 0.2), (3.0, -0.1)]) - (2.0 - FRONT)) < 1e-9


def test_sola_donerken_duz_ondeki_engel_yolda_degil():
    # R = 2.2 m sola dönüş (κ ≈ 0.45, en keskin dönüş). 3 m düz öndeki nokta yayın dışında.
    assert math.isinf(clr([(3.0, 0.0)], curv=1 / 2.2))


def test_sola_donerken_yaydaki_engel_bulunur():
    # Yay üzerinde 60°'deki nokta: (R sin60, R(1-cos60)); yay uzunluğu R·π/3
    R = 2.2
    p = (R * math.sin(math.pi / 3), R * (1 - math.cos(math.pi / 3)))
    assert abs(clr([p], curv=1 / R) - (R * math.pi / 3 - FRONT)) < 1e-6


def test_saga_donus_simetrik():
    R = 2.2
    p = (R * math.sin(math.pi / 3), -R * (1 - math.cos(math.pi / 3)))
    assert abs(clr([p], curv=-1 / R) - (R * math.pi / 3 - FRONT)) < 1e-6


def test_izinli_hiz():
    assert math.isinf(allowed_speed(math.inf, 1.5, 0.4))
    assert allowed_speed(0.3, 1.5, 0.4) == 0.0           # pay içinde: dur
    v = allowed_speed(1.15, 1.5, 0.4)                     # 0.75 m kala durabilecek hız
    assert abs(v - 1.5) < 1e-9                            # √(2·1.5·0.75) = 1.5
    assert abs(v ** 2 / (2 * 1.5) - 0.75) < 1e-9          # o hızdan durma mesafesi = 0.75 m
