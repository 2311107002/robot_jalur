#!/bin/bash
# Aktifkan PWM HARDWARE Raspberry Pi 3B+ untuk 2 servo kamera (sekali saja, lalu reboot):
#   GPIO 12 = pin fisik 32 (PWM kanal 0) = servo pan  (bawah)
#   GPIO 13 = pin fisik 33 (PWM kanal 1) = servo tilt (atas)
#   (pin mana untuk pan/tilt diatur di config.py: SERVO_PAN_PIN / SERVO_TILT_PIN)
# Pulsa servo dibuat chip PWM, bukan CPU -> servo tidak gemetar walau YOLO memakai CPU 100 %.
#
#   cd ~/tracking_daun && bash aktifkan_pwm_hw.sh && sudo reboot
set -e

CFG=/boot/firmware/config.txt
[ -f "$CFG" ] || CFG=/boot/config.txt
[ -f "$CFG.sebelum_pwm" ] || sudo cp "$CFG" "$CFG.sebelum_pwm"

echo "== $CFG =="
# hapus overlay PWM lama (kalau ada), lalu pasang pwm-2chan di GPIO 12 & 13 (func=4 = ALT0 = PWM)
sudo sed -i '/^dtoverlay=pwm/d' "$CFG"
printf '\n[all]\ndtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4\n' | sudo tee -a "$CFG" > /dev/null
# audio analog Pi 3 (jack 3,5 mm) memakai blok PWM yang sama -> dimatikan supaya tidak bentrok
sudo sed -i 's/^dtparam=audio=on/dtparam=audio=off/' "$CFG"
grep -q '^dtparam=audio=off' "$CFG" || echo 'dtparam=audio=off' | sudo tee -a "$CFG" > /dev/null
grep -nE '^(dtoverlay=pwm|dtparam=audio)' "$CFG"

echo "== pigpiod dimatikan (tidak dipakai lagi; bisa mengganggu blok PWM) =="
sudo systemctl disable --now pigpiod 2>/dev/null || true

echo "== Hak akses /sys/class/pwm untuk grup gpio (tanpa sudo) =="
sudo tee /etc/udev/rules.d/99-pwm-servo.rules > /dev/null <<'EOF'
SUBSYSTEM=="pwm*", PROGRAM="/bin/sh -c 'chgrp -R gpio /sys/class/pwm/ /sys/devices/platform/soc/*.pwm/ ; chmod -R g+w /sys/class/pwm/ /sys/devices/platform/soc/*.pwm/'"
EOF
sudo usermod -aG gpio "$USER"

echo
echo "Selesai. Servo pan di pin 32 (GPIO 12), servo tilt di pin 33 (GPIO 13), lalu:  sudo reboot"
echo "Setelah reboot, cek:  ls /sys/class/pwm/    (harus ada pwmchip0)"
