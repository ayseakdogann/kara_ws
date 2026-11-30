# Kara Muhafız: ROS 2 Otonom Kara Aracı (Teknofest 2025 parkuru)

Verilen Kara Muhafız araç modeli ve 2025 parkuru üzerinde **manuel sürüşten tam otonom parkur
görevine** kadar bütün yazılım: güvenlik kapısı, sürüş paneli, sensör füzyonlu lokalizasyon,
3D LiDAR algısı ve rota takibi.

**Ortam:** Ubuntu 22.04 · ROS 2 Humble · Gazebo Classic 11 · Python (rclpy)

| Sonuç | Değer |
|---|---|
| Tam parkur otonom (resmî başlangıç → bitiş) | **140 s** (simülasyon saati), **129.5 m**, rotadan sapma ort. **0.05 m**, en çok **0.25 m**; bitişte durur |
| Lokalizasyon hatası (dünya koordinatında, 131 m sürüş) | **RMS 0.13 m** (tekerlek odometrisi: 1.65 m) |
| Çarpışma koruması | 1 m/s ile koniye giden araç ~0.35 m kala kendiliğinden durur |
| Güvenlik döngüsü | 50 Hz, watchdog 0.3 s, kilitlenen e-stop, LiDAR kaybında ileri hareket yok |
| Otomatik testler | 28 birim testi (zemin ayırma, çarpışma koruması, pure pursuit) |

---

## 1. Mimari

![Sistem mimarisi](docs/mimari.png)

**Temel kural:** Controller'ın komut girişine **yalnızca `safety_node`** yazar (tek yayıncı,
`ros2 topic info -v` ile doğrulandı). Sürüş paneli ve otonomi, safety_node'un girişlerine
yazar. Hız/ivme/direksiyon sınırları, e-stop, watchdog ve çarpışma koruması bu tek noktada
uygulanır; komutu kim üretirse üretsin araç bu sınırları aşamaz.

### Paketler

| Paket | Görevi |
|---|---|
| `karamuhafiz_base` | **Verilen** araç ve parkur dosyaları. Dokunulmadı (`ORIJINAL_SHA256.txt` ile doğrulanabilir) |
| `km_description` | Araç değişikliği: **sonarlar yerine 3D LiDAR** (`lidar.urdf.xacro`; izinli değişiklik, bkz. §6) |
| `km_bringup` | Launch dosyaları, bütün YAML ayarları, kayıt/oynatma/analiz araçları |
| `km_safety` | `safety_node`: güvenlik kapısı + çarpışma koruması |
| `km_teleop` | `drive_panel`: Qt sürüş paneli (manuel sürüş, e-stop, mod, görev başlatma) |
| `km_localization` | `gps_to_map`: GPS → harita koordinatı |
| `km_perception` | `ground_filter`: 3D LiDAR zemin ayırma → `/scan` |
| `km_autonomy` | `path_follower`: pure pursuit rota takibi + görev durum makinesi |

### Başlıca topic ve servisler

| Ad | Tip | Açıklama |
|---|---|---|
| `/cmd_vel_manual` | `geometry_msgs/Twist` | Panelin komutu (20 Hz) |
| `/cmd_vel_auto` | `geometry_msgs/Twist` | Otonominin komutu (20 Hz) |
| `/ackermann_steering_controller/reference` | `geometry_msgs/TwistStamped` | Controller girişi: **sadece safety_node** (50 Hz) |
| `/safety/status` | `std_msgs/String` | `mode, estop, cmd, v, w, obs` (5 Hz) |
| `/safety/estop` | `std_msgs/Bool` | `true` → e-stop (kilitlenir) |
| `/safety/reset` | `std_srvs/Trigger` | E-stop'u kaldırır (hareket komutu varken reddeder) |
| `/safety/set_mode` | `std_srvs/SetBool` | `true` = AUTO, `false` = MANUAL (sadece araç dururken) |
| `/autonomy/start`, `/autonomy/stop` | `std_srvs/Trigger` | Görevi başlat / durdur |
| `/autonomy/status` | `std_msgs/String` | `state (BEKLE/SÜR/BİTTİ/KONUM_YOK), wp, v, k, pitch` |
| `/lidar/points` | `sensor_msgs/PointCloud2` | 3D LiDAR (10 Hz) |
| `/scan` | `sensor_msgs/LaserScan` | Her yöndeki en yakın **engel** (zemin ayrılmış) |
| `/odometry/filtered` | `nav_msgs/Odometry` | Yerel EKF: `odom → base_footprint` |
| `/odometry/global` | `nav_msgs/Odometry` | Global EKF: `map → odom` (map = Gazebo dünya koordinatları) |

TF ağacı: `map → odom → base_footprint → base_link → sensörler` (REP-105).

---

## 2. Kurulum ve çalıştırma

**Verilen dosyalar:** Araç modeli ve parkur (`urdf/`, `worlds/`, `meshes/`, `model.config`) yarışma
tarafından verilmiştir ve bu depoda paylaşılmaz. Bu dosyaları `src/karamuhafiz_base/` altına
koyun (`package.xml` ve `CMakeLists.txt` depoda). Değiştirilmediklerini doğrulamak için:

```bash
cd ~/kara_ws/src/karamuhafiz_base && sha256sum -c ../../ORIJINAL_SHA256.txt   # 13 dosya: OK
```

```bash
cd ~/kara_ws
colcon build
source install/setup.bash
ros2 launch km_bringup sim.launch.py
```

| Launch argümanı | Varsayılan | Açıklama |
|---|---|---|
| `x`, `y`, `z`, `yaw` | `2.0, -0.5, 0.05, 3.14159` | Başlangıç pozu (dünya koordinatı) |
| `waypoints` | `config/waypoints.yaml` | Otonomi rotası |
| `panel` | `true` | Sürüş panelini aç |
| `lidar` | `true` | `false`: araç verildiği hâliyle (sonarlı, LiDAR'sız; çarpışma koruması kapalı) |
| `gui` | `true` | `false`: Gazebo penceresiz |

### Manuel sürüş (panel)
Panel penceresine tıklayın (klavye odağı):

| Tuş | İşlev |
|---|---|
| **W / S** | İleri / geri (**basılı tut**; bırakınca araç durur) |
| **A / D** | Direksiyon (açı; bırakınca ortalanır) |
| **Q / E** | Hız seviyesi |
| **Boşluk** | **E-STOP** (kilitlenir) |
| **R** | E-stop reset |
| **M** | MANUAL ↔ AUTO (araç dururken) |
| **G / X** | Görevi başlat (gerekirse önce AUTO) / durdur |

### Otonom görev
Panelde **G**, ya da:
```bash
ros2 service call /safety/set_mode std_srvs/srv/SetBool "{data: true}"
ros2 service call /autonomy/start std_srvs/srv/Trigger
```
Araç rotanın **en yakın** noktasından başlar (başlangıç konumu değişse de çalışır), bitişte durur.
Görev sırasında e-stop: **X** (görevi durdur) → **R** (reset) → **G** (devam).

---

## 3. Güvenlik (`km_safety/safety_node`)

| Katman | Davranış | Parametre (`safety.yaml`) |
|---|---|---|
| Girdi doğrulama | NaN/inf içeren komut reddedilir, yok sayılır (watchdog durdurur) | — |
| Mod seçimi | MANUAL'de sadece panel, AUTO'da sadece otonomi dinlenir; diğeri **tamamen yok sayılır** | `set_mode`: araç dururken |
| Watchdog | Seçili kaynaktan komut gelmezse kontrollü (rampalı) duruş. 2. katman: controller `reference_timeout` 0.5 s | `cmd_timeout: 0.3` |
| Hız / ivme | İleri 1.5, geri 0.5 m/s; hızlanma 0.8, frenleme 1.5 m/s² (ölçülen süreyle) | `max_*` |
| Direksiyon | Eğrilik κ = ω/v üzerinden sınır; frende κ korunur (araç aynı yayda durur) | `max_steering_angle: 0.47` |
| E-stop | Anında sıfır, kilitlenir; reset hareket komutu varken reddedilir | — |
| Çarpışma koruması | Yol (düz şerit ya da direksiyonun çizeceği yay) üzerindeki engele göre `v ≤ √(2·a·(d − pay))` | `stop_margin: 0.5`, `corridor_half_width: 0.58` |
| Sensör kaybı | `/scan` 0.5 s gelmezse ileri hareket yok | `scan_timeout: 0.5` |

**Doğrulamalar:** watchdog 0.30 s'de tetikleniyor (log zaman damgaları); güvenlik döngüsü 49.9 Hz
(std 0.4 ms); 0→0.6 m/s 0.75 s, 0.6→0 0.4 s; koniye 1 m/s → ~0.35 m kala durdu; LiDAR node'u
öldürülünce ileri hareket yok; safety_node çöktüğünde controller timeout'u aracı durdurdu;
NaN/inf hız ve dönüş komutlarında araca giden komut 0 kaldı (geçerli komut normal iletildi).

---

## 4. Lokalizasyon

İki EKF (`robot_localization`) + kendi GPS dönüştürücümüz:

| Kaynak | Girdi | Çıktı |
|---|---|---|
| `ekf_local` (3D) | Tekerlek odometrisi (vx, vy=0, ω) + IMU (yönelim, açısal hız) | `odom → base_footprint` (pürüzsüz) |
| `gps_to_map` | `/gps/fix` | `/odometry/gps` (map'te x, y; σ = 0.5 m) |
| `ekf_global` (2D) | Yukarıdakiler + GPS | `map → odom` (kaymaz) |

**`map` = Gazebo dünya koordinatları:** waypoint'ler dünya koordinatında verilebilir; araç farklı
bir yerden başlasa da konumunu doğru bilir (`x:=-5 y:=0` ile doğrulandı).

| 131 m'lik kayıt üzerinde (ground truth ile) | RMS hata | Yön hatası |
|---|---|---|
| Tekerlek odometrisi | 1.65 m | 2.5° |
| `ekf_local` | 0.81 m | 0.0° |
| **`ekf_global`** (mutlak) | **0.13 m** | 0.0° |

Ölçüm: `ros2 launch km_bringup ekf_replay.launch.py` + `ros2 run km_bringup replay_bag.sh <kayıt>`
(`ekf_compare.py` tabloyu üretir).

---

## 5. Algı ve otonomi

**Algı (`ground_filter`):** 3D LiDAR'ın her yönündeki noktalar alttan üste gezilir; son zemin
noktasına göre eğim < 35° ise zemin (parkurdaki en dik yokuş 24°), dik ve 15 cm'den yüksekse
engel. Her yöndeki en yakın engel `/scan`'e yazılır. Yokuşun önünde `/scan` boş (2D LiDAR
yokuşu ~0.9 m'de duvar sanıyordu; ölçüldü); slalom konileri doğru mesafede. ~5 ms/bulut.

**Otonomi (`path_follower`):**
- **Rota:** `config/waypoints.yaml`, 131 nokta (1 m aralık, dünya koordinatı), manuel sürüş
  kaydından `make_waypoints.py` ile üretildi.
- **Pure pursuit:** Arka dingilden `Ld` ilerideki rota noktasına giden yay, κ = 2·y / Ld²
  (`Ld` = 1.5–3.0 m, hıza göre).
- **Hız profili:** seyir 1.0 m/s; virajda v ≤ √(0.5/|κ|); eğim > 8° ise 0.5 m/s; bitişte yavaşlama.
- **Görev durum makinesi:** BEKLE → SÜR → BİTTİ; konum (EKF) 0.5 s kesilirse KONUM_YOK (dur).

---

## 6. Araç değişikliği: sonar → 3D LiDAR

Yazılım liderinin izniyle gerçek araçta **sonarlar çıkarılıp LiDAR takılacak**; simülasyon bunu
yansıtır. `karamuhafiz_base` içindeki verilen dosyaya **dokunulmadı**. Launch (`lidar:=true`) verilen
araç dosyasını okur ve sonar bölümünü (`corner_sonar` makrosu + 6 çağrı) bellekte
`km_description/urdf/lidar.urdf.xacro` ile değiştirir (`sim.launch.py`, `with_lidar`). Değişikliğin
tamamı bu dosyadır; verilen dosya beklenen biçimde değilse launch açık bir hatayla durur.
LiDAR: 3D, 16 katman (±15°), 270°, 0.15–20 m, 10 Hz; gövdenin üstünde, taretin önünde, gövdeye
sabit (yerden ~0.8 m). **Neden 3D:** 2D LiDAR 24° yokuşu duvar sanıyor (simülasyonda ölçüldü).
Orijinal araç: `ros2 launch km_bringup sim.launch.py lidar:=false`.

---

## 7. Kayıtlar ve videolar

```bash
ros2 run km_bringup record_bag.sh <etiket>      # ~/kara_ws/bags/<etiket>_<tarih>/
ros2 bag info <kayıt>
```
| Kayıt | İçerik |
|---|---|
| `manual_2026-10-19_22-39-53` | Manuel sürüş, tam parkur, 210 s, e-stop dahil |
| `auto_2026-11-17_23-36-40` | Otonom görev, tam parkur, güncel kod; 146 s kayıt (140 s hareket), `/autonomy/status` dahil |

Kayıtlar ve videolar boyutları nedeniyle depoda değil, GitHub **Releases → Teslim v1.0**
sayfasındadır (`teslim_rosbag.zip`, `karamuhafiz_otonom.mp4`, `karamuhafiz_manuel.mp4`).

| Video | Süre | İçerik |
|---|---|---|
| `karamuhafiz_otonom.mp4` | 2 dk 52 s | Panelde G ile görev başlar; araç tam parkuru müdahalesiz tamamlar, bitişte durur |
| `karamuhafiz_manuel.mp4` | 3 dk 15 s | Sürüş paneliyle tam parkur; E-STOP ve reset; çarpışma koruması aracı koni önünde iki kez durdurur |

---

## 8. Loglar ve hata ayıklama

Her `ros2 launch` çalıştırması `~/.ros/log/<tarih-saat>/launch.log` dosyasına yazılır. Bütün
node'lar önemli olayları loglar (watchdog, e-stop, reset, mod değişimi, çarpışma koruması,
LiDAR/konum kaybı, görev başlama/bitme, servis cevapları). Son çalıştırmanın uyarı ve hataları:
```bash
ros2 run km_bringup log_ozet.sh        # -a: INFO dahil; ya da bir log klasörü verin
```
"Araç neden durdu?" için ayrıca `/safety/status` (`mode, estop, cmd, obs`) ve
`/autonomy/status` canlı izlenebilir; ikisi de rosbag kayıtlarında vardır.

---

## 9. Testler

```bash
PYTHONPATH=src/km_safety:src/km_perception:src/km_autonomy python3 -m pytest \
  src/km_safety/test/test_collision.py src/km_perception/test/test_ground_classifier.py \
  src/km_autonomy/test/test_pure_pursuit.py -v
```
Algoritmalar (zemin ayırma, çarpışma koridoru, pure pursuit) ROS'tan bağımsız saf Python
modülleridir; testler simülasyon gerektirmez.

---

## 10. Bilinen sınırlamalar

- Simülasyondaki IMU ve GPS gürültüsüz; IMU yön kovaryansı 0 (EKF IMU yönüne tam güvenir).
  GPS'e `gps_to_map` ile gerçekçi belirsizlik (σ = 0.5 m) verildi.
- LiDAR önde ve 270°: arkada ~90° kör nokta; çarpışma koruması sadece ileri harekette.
  Otonomi geri vitese ihtiyaç duymaz.
- LiDAR'a ~1.5 m'den yakın ve ~0.4 m'den alçak nesneler görünmez (parkurda böyle engel yok).
- Rota yoğun waypoint varsayar (1 m); çok seyrek görev noktaları verilirse aralar ara noktalarla
  doldurulmalıdır (düz çizgiler virajda bariyere yaklaşabilir; çarpışma koruması durdurur).
- Gazebo dünyasında GPS orijini (enlem/boylam 0,0) tanımsız olduğu için `navsat_transform`
  çalışmadı; yerine `gps_to_map` yazıldı (GPS dünyaya göre 180° dönük, ölçümle düzeltildi).

---

## 11. Geliştirme notu

Geliştirmede Anthropic'in **Claude Code** yapay zekâ asistanı kod yazımı, test ve dokümantasyonda
kullanıldı. Tasarım kararları
(3D LiDAR seçimi ve konumu, güvenlik kapısı mimarisi, lokalizasyon yaklaşımı) birlikte verildi;
bütün sonuçlar simülasyonda ölçülerek doğrulandı.
