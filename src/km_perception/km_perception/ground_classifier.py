"""Zemin ayırma algoritması (ROS'tan bağımsız, saf Python: testle doğrulanabilir).

3D LiDAR'ın her yatay yönü (azimut) için o yöndeki noktalar alttan üste (en alt katmandan
en üste) sıralı gelir. Her nokta, son ZEMİN noktasına göre ne kadar dik yükseldiğine bakılarak
"zemin" ya da "engel" diye etiketlenir:

    yükseklik (z)
        ▲                          ● engel (dik: 90°'ye yakın)
        │                          ●
        │                ●  ●  ●   ● ← yokuş: eğim 24° < 35° -> zemin
        │      ●   ●   ●
        └──●───────────────────────► yatay uzaklık (r)
        LiDAR'ın altındaki sanal zemin noktası: (0, -sensör_yüksekliği)
"""

import math


def classify_column(points, sensor_height, max_slope_deg, min_obstacle_height):
    """Bir azimut sütunundaki noktaları zemin / engel olarak etiketle.

    Args:
        points: [(r, z), ...] Bu yöndeki noktalar, ALTTAN ÜSTE sıralı (en alt katman önce).
            r: LiDAR'a yatay uzaklık (m, hep >= 0)
            z: LiDAR'a göre yükseklik (m; zemin LiDAR'ın altında olduğu için negatif)
        sensor_height: LiDAR'ın zeminden yüksekliği (m). Başlangıçtaki "son zemin noktası"
            LiDAR'ın tam altındaki zemindir: (0, -sensor_height).
        max_slope_deg: Bu eğimden (derece) dik yükselen nokta engel adayıdır.
            Parkurdaki en dik yokuş 24°, engel yüzeyleri (koni, bariyer) ~70-90°.
        min_obstacle_height: Son zemin noktasından bundan az yükselen nokta, ne kadar dik
            olursa olsun ZEMİN sayılır (gürültü ve küçük tümseklere karşı).

    Returns:
        points ile aynı uzunlukta liste: True = engel, False = zemin.

    Yöntem (her nokta için sırayla):
        1) Son zemin noktasına göre yatay fark dr ve yükseklik farkı dz'yi hesapla.
        2) Eğim = atan2(dz, dr), derece cinsinden.
        3) Eğim < max_slope_deg ise -> ZEMİN, ve bu nokta yeni "son zemin noktası" olur.
        4) Değilse, dz < min_obstacle_height ise -> ZEMİN (küçük tümsek/gürültü), AMA son zemin
           noktası DEĞİŞMEZ. Neden: duvardaki küçük adımlar (ör. 8 cm) tek tek "alçak" görünür;
           her biri son zemini yukarı taşırsa bütün duvar zemin olur ("zincirleme yükselme").
           Güncellemezsek yükseklik farkı birikir ve eşik aşılınca engel bulunur.
        5) Değilse -> ENGEL (son zemin noktası değişmez).

    Bilinen sınır: Engel, LiDAR'ın zemini görmeye başladığı mesafeden (~2.9 m) yakınsa o
    yöndeki ilk nokta doğrudan engele çarpar; tek noktadan "yokuş başı mı, engelin dibi mi"
    ayrılamaz, dip kısmı zemin sayılabilir. Üst kısmı engel bulunur -> mesafe yine doğru.
    """
    labels = []
    ground_r, ground_z = 0.0, -sensor_height    # son zemin noktası: LiDAR'ın tam altı

    for r, z in points:
        dr = r - ground_r
        dz = z - ground_z
        slope = math.degrees(math.atan2(dz, dr))

        if slope < max_slope_deg:
            # Yavaş yükseliyor (düz zemin ya da yokuş): zemin, ve yeni referans bu nokta
            labels.append(False)
            ground_r, ground_z = r, z
        elif dz < min_obstacle_height:
            # Dik ama alçak (tümsek/gürültü): zemin, ama referans TAŞINMAZ
            labels.append(False)
        else:
            # Dik ve yeterince yüksek: engel
            labels.append(True)

    return labels


def ring_and_azimuth(x, y, z, v_min, v_step, h_min, h_step):
    """Bir noktanın hangi katmandan (ring) ve hangi yatay yönden (azimut sütunu) geldiğini bul.

    Gazebo menzil dışı ışınları buluta koymadığı için nokta sırası düzenli değil; katman ve
    sütunu açılardan geri hesaplıyoruz.
    """
    r = math.hypot(x, y)
    ring = round((math.atan2(z, r) - v_min) / v_step)
    col = round((math.atan2(y, x) - h_min) / h_step)
    return ring, col, r
