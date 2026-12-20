#!/bin/bash
# Servo kamera OTOMATIS ke posisi default (PAN_RUMAH / TILT_RUMAH di config.py, mis. pan 115 | tilt 180):
#   - setiap Raspberry Pi MENYALA
#   - sesaat sebelum Raspberry Pi MATI (sudo poweroff / sudo reboot / sudo shutdown)
# Tidak menjalankan program tracking. Motor DC tidak disentuh.
#
#   bash pasang_servo_default.sh          pasang (langsung dijalankan sekali sekarang juga)
#   bash pasang_servo_default.sh hapus    hapus
#   systemctl status servo-default        cek
#   journalctl -u servo-default           lihat pesan
set -e

DIR="$(cd "$(dirname "$0")" && pwd)"
UNIT=/etc/systemd/system/servo-default.service

if [ "$1" = "hapus" ]; then
  sudo systemctl disable --now servo-default 2>/dev/null || true
  sudo rm -f "$UNIT"
  sudo systemctl daemon-reload
  echo "servo-default dihapus"
  exit 0
fi

# ExecStart : saat menyala  -> ke posisi default, tilt tetap menahan kamera
# ExecStop  : saat mati     -> ke posisi default, lalu kedua servo dilepas
sudo tee "$UNIT" > /dev/null <<EOF
[Unit]
Description=Servo kamera ke posisi default saat Pi menyala dan sebelum Pi mati
After=local-fs.target systemd-udevd.service

[Service]
Type=oneshot
RemainAfterExit=yes
WorkingDirectory=$DIR
# jangan tulis __pycache__ sebagai root (folder jadi tidak bisa dihapus user biasa)
Environment=PYTHONDONTWRITEBYTECODE=1
ExecStart=/usr/bin/python3 $DIR/servo_default.py
ExecStop=/usr/bin/python3 $DIR/servo_default.py --lepas
TimeoutStopSec=10

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable servo-default
sudo systemctl restart servo-default
systemctl --no-pager status servo-default | head -n 12
echo
echo "Terpasang. Servo ke posisi default setiap Pi menyala dan sebelum Pi mati."
echo "Posisi default = PAN_RUMAH / TILT_RUMAH di $DIR/config.py"
