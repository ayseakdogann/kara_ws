#!/usr/bin/env bash
# Sürüş kaydı: ros2 run km_bringup record_bag.sh <etiket>   (ör. manual, auto)
# Kayıt ~/kara_ws/bags/<etiket>_<tarih-saat>/ klasörüne yazılır. Ctrl+C ile durdurulur.
set -euo pipefail

LABEL="${1:-manual}"
OUT_DIR="${HOME}/kara_ws/bags"
NAME="${LABEL}_$(date +%Y-%m-%d_%H-%M-%S)"
mkdir -p "${OUT_DIR}"

TOPICS=(
  /clock                                        # sim zamanı: tekrar oynatma için şart
  /tf /tf_static /joint_states                  # RViz'de aracı yeniden canlandırmak için
  /cmd_vel_manual /cmd_vel_auto                 # operatörün / otonominin İSTEDİĞİ
  /ackermann_steering_controller/reference      # safety_node'un araca GÖNDERDİĞİ
  /safety/status /safety/estop                  # mod, e-stop, watchdog kanıtı
  /ackermann_steering_controller/odometry       # tekerlek odometrisi
  /imu/data /gps/fix                            # EKF girdileri (bag oynatılarak ayarlanacak)
  /ground_truth/state                           # SADECE hata ölçümü için referans
  /scan                                         # LiDAR (algı); sonarlar araçtan çıkarıldı
  /odometry/filtered /odometry/global /odometry/gps   # lokalizasyon çıktıları
  /autonomy/status                              # görev durum makinesi (BEKLE/SÜR/BİTTİ)
)

echo "Kayıt: ${OUT_DIR}/${NAME}  (durdurmak için Ctrl+C)"
# Kamera görüntüleri bilinçli olarak YOK: saniyede onlarca MB eder.
# zstd sıkıştırma (dosya modu): kayıt bitince dosya sıkıştırılır.
exec ros2 bag record --use-sim-time \
  --compression-mode file --compression-format zstd \
  -o "${OUT_DIR}/${NAME}" "${TOPICS[@]}"
