"""classify_column testleri: sahneyi matematikle "LiDAR'la tarar", sonucu kontrol eder.

Çalıştırma (kara_ws içinde):  python3 -m pytest src/km_perception/test/test_ground_classifier.py -v
Sahneler gerçek araca göre: LiDAR yerden 0.78 m, 16 katman -15°..+15° (2° aralık).
"""

import math
import random

from km_perception.ground_classifier import classify_column

H = 0.78                                    # LiDAR yüksekliği (ölçülen)
ANGLES = [math.radians(a) for a in range(-15, 16, 2)]
MAX_SLOPE = 35.0
MIN_H = 0.15


def scan(surface, max_range=20.0):
    """Tek bir azimut sütununu tara: her katman ışını için yüzeyle ilk kesişimi bul.

    surface(r) -> o yatay uzaklıktaki yüzey yüksekliği (zemine göre) ya da duvar.
    Basit adımlama ile kesişim aranır (1 cm). Dönen: [(r, z_LiDAR'a göre), ...] alttan üste.
    """
    pts = []
    for a in ANGLES:
        r = 0.0
        while r < max_range:
            r += 0.01
            ray_z = H + r * math.tan(a)      # ışının zemine göre yüksekliği
            if ray_z <= surface(r):
                pts.append((r, ray_z - H))   # LiDAR'a göre z
                break
    return pts


def run(pts):
    return classify_column(pts, H, MAX_SLOPE, MIN_H)


def test_bos_sutun():
    assert classify_column([], H, MAX_SLOPE, MIN_H) == []


def test_duz_zemin_hepsi_zemin():
    pts = scan(lambda r: 0.0)
    assert len(pts) == 7                     # aşağı bakan katmanlar; -1° zemine 44 m'de değer
    assert run(pts) == [False] * len(pts)


def test_gurultulu_duz_zemin():
    rng = random.Random(0)                   # LiDAR gürültüsü 0.01 m, sabit tohum
    pts = [(r, z + rng.gauss(0, 0.01)) for r, z in scan(lambda r: 0.0)]
    assert not any(run(pts))


def test_24_derece_yokus_zemin():
    # Yokuş 2.0 m ileride başlıyor, 24° (parkurdaki en dik yokuş). Hepsi sürülebilir zemin.
    slope = math.tan(math.radians(24))
    pts = scan(lambda r: 0.0 if r < 2.0 else (r - 2.0) * slope)
    assert len(pts) >= 12
    assert not any(run(pts)), 'yokuş engel sanıldı (2D LiDAR hatasının aynısı)'


def koni(mesafe):
    return lambda r: 0.0 if r < mesafe else (0.80 if r < mesafe + 0.3 else -1.0)


def test_uzak_koni_engel():
    # 4 m ileride 0.80 m koni: önündeki zemin noktaları zemin, koninin yüksek kısmı engel
    pts = scan(koni(4.0))
    labels = run(pts)
    assert any(r < 3.99 for r, z in pts), 'senaryo: önce zemin görülmeli'
    for (r, z), engel in zip(pts, labels):
        if r < 3.99:
            assert not engel, f'r={r:.2f} zemin olmalıydı'
        elif z + H > 0.40:
            assert engel, f'r={r:.2f}, yerden {z + H:.2f} m: engel olmalıydı'


def test_yakin_koni_engel():
    # 2 m ileride koni: zemin görünmeden (~2.9 m'den yakın) ilk ışın koniye çarpar.
    # Koninin dibi zemin sayılabilir (bilinen sınır) ama yüksek kısmı mutlaka engel olmalı.
    pts = scan(koni(2.0))
    labels = run(pts)
    yuksek = [e for (r, z), e in zip(pts, labels) if z + H > 0.40]
    assert yuksek and all(yuksek), 'yakın koninin yüksek kısmı engel olmalıydı'


def test_kucuk_tumsek_zemin():
    # 3 m'de 5 cm'lik basamak: dik ama min_obstacle_height'tan alçak -> zemin
    pts = scan(lambda r: 0.0 if r < 3.0 else 0.05)
    assert not any(run(pts))


def test_45_derece_dik_yuzey_engel():
    # 45° (sürülemez) rampa 2 m'de başlıyor: yükseldikçe engel olmalı
    pts = scan(lambda r: 0.0 if r < 2.0 else (r - 2.0))
    labels = run(pts)
    yuksek = [e for (r, z), e in zip(pts, labels) if z + H > 0.35]
    assert yuksek and all(yuksek), '45° yüzeyin yüksek kısmı engel olmalıydı'
