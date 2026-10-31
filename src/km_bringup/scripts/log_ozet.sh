#!/usr/bin/env bash
# Son (ya da verilen) ros2 launch çalıştırmasının UYARI ve HATALARINI zaman sırasıyla listeler.
#   ros2 run km_bringup log_ozet.sh            # en son çalıştırma
#   ros2 run km_bringup log_ozet.sh <klasör>   # belirli bir çalıştırma (~/.ros/log/...)
#   ros2 run km_bringup log_ozet.sh -a         # en son çalıştırma, INFO dahil hepsi
# Loglar: ros2 launch her çalıştırmada ~/.ros/log/<tarih-saat-...>/launch.log yazar.
set -euo pipefail

LOG_ROOT="${ROS_LOG_DIR:-${HOME}/.ros/log}"
LEVELS='WARN|ERROR|FATAL'
DIR=""
for arg in "$@"; do
  if [[ "${arg}" == "-a" ]]; then LEVELS='INFO|WARN|ERROR|FATAL'; else DIR="${arg}"; fi
done
if [[ -z "${DIR}" ]]; then
  # launch.log içeren en yeni klasör = son ros2 launch çalıştırması. Tarihi GELECEKTE olan
  # klasörler atlanır: bilgisayarın saati bir ara ileri kaymıştı (31 Ekim), onlar hep
  # "en yeni" görünüyordu.
  DIR="$(find "${LOG_ROOT}" -mindepth 1 -maxdepth 1 -type d ! -newermt "$(date '+%F %T')" \
           -printf '%T@ %p\n' 2>/dev/null | sort -rn | while read -r _ d; do
           [[ -f "${d}/launch.log" ]] && { echo "${d}"; break; }; done)"
fi
LOG="${DIR%/}/launch.log"
[[ -f "${LOG}" ]] || { echo "launch.log bulunamadı: ${DIR:-${LOG_ROOT}}"; exit 1; }

echo "Çalıştırma: ${DIR%/}"
echo "Başlangıç : $(date -d "@$(head -1 "${LOG}" | cut -d' ' -f1 | cut -d. -f1)" '+%d.%m.%Y %H:%M:%S')"
echo "-----------------------------------------------------------------------"
# Node'ların kendi log satırları: [safety_node-4] [WARN] [<zaman>] [safety_node]: mesaj
# + launch'ın kendi hataları: [ERROR] [safety_node-4]: process has died ...
grep -E "\[(${LEVELS})\]" "${LOG}" | sed -E 's/^[0-9.]+ //' || echo "(kayıt yok)"
echo "-----------------------------------------------------------------------"
echo "Özet (seviye ve node başına satır sayısı):"
grep -oE "\[(INFO|WARN|ERROR|FATAL)\] \[[0-9.]+\] \[[a-z0-9_]+\]|\[(ERROR)\] \[[a-z0-9_.]+-[0-9]+\]" \
  "${LOG}" | sed -E 's/\[[0-9.]+\] //' | sort | uniq -c | sort -rn \
  | grep -E "${LEVELS}" || echo "  uyarı/hata yok"
