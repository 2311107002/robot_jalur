#!/bin/bash
# Robot berjalan OTOMATIS setiap Raspberry Pi dinyalakan (layanan systemd "robot").
# Menggantikan layanan "robot" lama (robot_daun) kalau dulu pernah dipasang.
#
#   bash pasang_otomatis.sh          pasang + jalankan sekarang
#   bash pasang_otomatis.sh hapus    matikan mode otomatis (robot TIDAK jalan sendiri lagi saat Pi menyala)
#
# Setelah terpasang:
#   sudo systemctl stop robot        hentikan robot (motor berhenti, servo ke posisi default)
#   sudo systemctl start robot       jalankan lagi (mulai lagi dari jalur JALUR_MULAI: letakkan robot di titik awal!)
#   sudo systemctl restart robot     setelah mengubah config.py
#   journalctl -u robot -f           lihat pesan program
# Kamera + tombol JEDA / LANJUT: http://<ip-pi>:8080
set -e

DIR="$(cd "$(dirname "$0")" && pwd)"
PY="$HOME/robot_env/bin/python"
UNIT=/etc/systemd/system/robot.service
TUNDA=15        # detik robot diam setelah program siap (waktu meletakkan robot di titik awal jalur)

if [ "$1" = "hapus" ]; then
  sudo systemctl disable --now robot 2>/dev/null || true
  sudo rm -f "$UNIT"
  sudo systemctl daemon-reload
  echo "Mode otomatis dihapus. Jalankan manual: python main.py"
  exit 0
fi

[ -x "$PY" ] || { echo "ERROR: $PY tidak ada (virtual env robot_env dari setup robot_daun)"; exit 1; }

sudo tee "$UNIT" > /dev/null <<EOF
[Unit]
Description=Robot deteksi daun berjalur
After=network-online.target servo-default.service
Wants=network-online.target

[Service]
User=$USER
WorkingDirectory=$DIR
ExecStart=$PY $DIR/main.py --tunda $TUNDA --tunggu-kamera --log auto
Restart=on-failure
RestartSec=5
KillSignal=SIGTERM
TimeoutStopSec=10

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable robot
sudo systemctl restart robot
echo "Terpasang. Robot mulai bergerak $TUNDA detik setelah program siap. Hentikan: sudo systemctl stop robot"
