#!/usr/bin/env bash
# Kaydı EKF/lokalizasyon denemeleri için oynatır:
#   ros2 run km_bringup replay_bag.sh ~/kara_ws/bags/ekf_dev_2026-10-19 [hız_çarpanı]
# Kayıttaki /clock BİLEREK oynatılmaz: eski kayıtlarda 10 Hz'di ve sim saatli node'ları
# yavaşlatır. Onun yerine oynatıcı kendi saatini 100 Hz yayınlar (--clock 100).
# /tf de oynatılmaz: odom->base TF'ini test edilen EKF üretecek, çakışmasın.
set -euo pipefail

BAG="${1:?kullanım: replay_bag.sh <kayıt_klasörü> [hız]}"
RATE="${2:-1.0}"

TOPICS=(
  /tf_static /joint_states
  /ackermann_steering_controller/odometry
  /imu/data /gps/fix
  /ground_truth/state
  /cmd_vel_manual /ackermann_steering_controller/reference /safety/status
)

# Sıkıştırılmış kayıtta oynatıcı klasöre açılmış bir .db3 kopyası bırakıyor (~70 MB).
# Oynatmadan önce olmayan .db3 dosyalarını, bitince (Ctrl+C dahil) sil.
shopt -s nullglob
BEFORE=("${BAG}"/*.db3)
cleanup() {
  for f in "${BAG}"/*.db3; do
    [[ " ${BEFORE[*]} " == *" ${f} "* ]] || rm -f "${f}"
  done
}
trap cleanup EXIT

ros2 bag play "${BAG}" --clock 100 --rate "${RATE}" --topics "${TOPICS[@]}"
