"""
CEK KABEL SERVO: servo mana yang benar-benar tersambung ke GPIO 12 dan GPIO 13?

Kecurigaan: kabel servo BAWAH (pan, geleng) dan ATAS (tilt, angguk) tertukar dibanding config.py.
Kalau tertukar, servo pan menerima sudut "rumah" milik tilt (180 = ujung) -> langsung menghadap kiri/kanan
mentok, bergetar dan berdengung, dan perintah "p" malah menggerakkan servo tilt.

Cara kerja (aman untuk kedua servo):
  1. Pulsa GPIO 13 dimatikan, servo di GPIO 12 digoyang 160 <-> 170 derajat 3x  -> kamu jawab servo mana yang bergerak
  2. Pulsa GPIO 12 dimatikan, servo di GPIO 13 digoyang 160 <-> 170 derajat 3x  -> kamu jawab lagi
     (160..170 ada di dalam batas pan 60..170 DAN batas tilt 160..180, jadi tidak ada braket yang membentur)
  3. Program membandingkan jawabanmu dengan config.py, menampilkan nilai servo di config.py proyek lain
     (misalnya tracking_daun) dan, kalau tertukar, menawarkan menukar SERVO_PAN_PIN / SERVO_TILT_PIN di config.py.

  python cek_kabel_servo.py
Jalankan saat TIDAK ada program robot lain yang memakai servo (sudo systemctl stop robot).
"""
import glob
import os
import re
import time
from pathlib import Path

import config as C
from servo import HwPwmServo

HERE = Path(__file__).resolve().parent
GOYANG = (160, 170)


def goyang(gpio, lain):
    """Matikan pulsa servo di `lain`, goyang servo di `gpio`. Servo dibiarkan menyala di 165."""
    lain.lepas()
    s = HwPwmServo(gpio, GOYANG[0])
    time.sleep(0.8)
    for _ in range(3):
        for a in (GOYANG[1], GOYANG[0]):
            s.atur(a)
            time.sleep(0.7)
    s.atur(sum(GOYANG) / 2)
    return s


def tanya(gpio):
    while True:
        j = input(f"  GPIO {gpio}: servo mana yang bergerak?  b = BAWAH (geleng kiri-kanan) | "
                  f"a = ATAS (angguk naik-turun) | n = tidak ada | u = ulangi : ").strip().lower()
        if j in ("b", "a", "n", "u"):
            return j


def nilai_servo(path):
    """Baris pengaturan servo dari sebuah config.py (untuk dibandingkan)."""
    kunci = ("SERVO_PAN_PIN", "SERVO_TILT_PIN", "SERVO_MIN_PULSE", "SERVO_MAX_PULSE", "PAN_RUMAH", "TILT_RUMAH",
             "PAN_BATAS", "TILT_BATAS", "PAN_TAMBAH_KE_KANAN", "TILT_TAMBAH_KE_ATAS")
    out = {}
    try:
        for baris in Path(path).read_text().splitlines():
            m = re.match(r"^(\w+)\s*=\s*([^#\n]*)", baris)
            if m and m.group(1) in kunci:
                out[m.group(1)] = m.group(2).strip()
    except OSError:
        pass
    return out


def tampilkan_config_lain():
    sendiri = (HERE / "config.py").resolve()
    calon = [Path(p).resolve() for p in glob.glob(os.path.expanduser("~/*/config.py"))]
    calon = [p for p in calon if p != sendiri and "SERVO_PAN_PIN" in nilai_servo(p)]
    if not calon:
        return
    ini = nilai_servo(sendiri)
    print("\nPerbandingan pengaturan servo di config.py proyek lain:")
    for p in calon:
        lain = nilai_servo(p)
        beda = [k for k in ini if lain.get(k) != ini[k]]
        print(f"  {p.parent.name}/config.py: " + ("SAMA dengan robot_jalur" if not beda else "BERBEDA:"))
        for k in beda:
            print(f"      {k:22s} {p.parent.name}: {lain.get(k, '(tidak ada)'):14s} robot_jalur: {ini[k]}")


def tukar_pin_config():
    p = HERE / "config.py"
    s = p.read_text()
    (HERE / "config.py.bak").write_text(s)
    pan, tilt = int(C.SERVO_PAN_PIN), int(C.SERVO_TILT_PIN)
    s = re.sub(r"^(SERVO_PAN_PIN\s*=\s*)\d+", lambda m: m.group(1) + str(tilt), s, count=1, flags=re.M)
    s = re.sub(r"^(SERVO_TILT_PIN\s*=\s*)\d+", lambda m: m.group(1) + str(pan), s, count=1, flags=re.M)
    p.write_text(s)
    for f in (HERE / "__pycache__").glob("config.*.pyc"):
        try:
            f.unlink()
        except OSError:
            pass
    print(f"config.py diubah: SERVO_PAN_PIN = {tilt}, SERVO_TILT_PIN = {pan}  (cadangan: config.py.bak)")


def main():
    pan_pin, tilt_pin = int(C.SERVO_PAN_PIN), int(C.SERVO_TILT_PIN)
    print(f"config.py sekarang: SERVO_PAN_PIN = {pan_pin} (harus servo BAWAH), "
          f"SERVO_TILT_PIN = {tilt_pin} (harus servo ATAS)")
    print(f"Tiap servo digoyang {GOYANG[0]} <-> {GOYANG[1]} derajat 3x. Perhatikan servo mana yang bergerak.\n")
    s12 = HwPwmServo(pan_pin, sum(GOYANG) / 2)
    s13 = HwPwmServo(tilt_pin, sum(GOYANG) / 2)
    jawab = {}
    try:
        for gpio, lain_gpio in ((pan_pin, tilt_pin), (tilt_pin, pan_pin)):
            while True:
                print(f"Menggoyang servo di GPIO {gpio} (pulsa GPIO {lain_gpio} dimatikan)...")
                lain = s13 if lain_gpio == tilt_pin else s12
                goyang(gpio, lain)
                j = tanya(gpio)
                if j != "u":
                    jawab[gpio] = j
                    break

        print()
        if jawab[pan_pin] == "b" and jawab[tilt_pin] == "a":
            print("HASIL: kabel SESUAI config.py (pan = bawah, tilt = atas). Kabel tidak tertukar.")
        elif jawab[pan_pin] == "a" and jawab[tilt_pin] == "b":
            print(f"HASIL: kabel TERTUKAR. GPIO {pan_pin} tersambung ke servo ATAS, GPIO {tilt_pin} ke servo BAWAH.")
            print("  Inilah sebabnya servo pan langsung mentok ke samping, bergetar, dan 'p' menggerakkan tilt.")
        else:
            print(f"HASIL tidak lazim: GPIO {pan_pin} -> {jawab[pan_pin]}, GPIO {tilt_pin} -> {jawab[tilt_pin]} "
                  "(b = bawah, a = atas, n = tidak ada).")
            print("  Servo yang tidak bergerak: periksa kabel sinyal, GND bersama, dan daya 5 V servo itu.")
        tampilkan_config_lain()

        if jawab[pan_pin] == "a" and jawab[tilt_pin] == "b":
            print("\nPerbaikan: tukar kabel sinyal di pin fisik 32 dan 33, ATAU tukar angka pin di config.py.")
            if input("Tukar SERVO_PAN_PIN dan SERVO_TILT_PIN di config.py sekarang? (y/n): ").strip().lower() == "y":
                tukar_pin_config()
                pan_pin, tilt_pin = tilt_pin, pan_pin      # untuk langkah akhir di bawah
    except KeyboardInterrupt:
        print("\nDibatalkan.")
    finally:
        # akhir: servo yang dijawab BAWAH ke PAN_RUMAH, yang dijawab ATAS ke TILT_RUMAH (kalau jawabannya jelas)
        peta = {g: j for g, j in jawab.items()}
        bawah = next((g for g, j in peta.items() if j == "b"), None)
        atas = next((g for g, j in peta.items() if j == "a"), None)
        if bawah is not None and atas is not None:
            HwPwmServo(bawah, C.PAN_RUMAH)
            HwPwmServo(atas, C.TILT_RUMAH)
            time.sleep(1.0)
            HwPwmServo(bawah, C.PAN_RUMAH).lepas()     # pan dilepas, tilt tetap menahan kamera
            print(f"Servo bawah (GPIO {bawah}) ke {C.PAN_RUMAH}, servo atas (GPIO {atas}) ke {C.TILT_RUMAH}.")
        else:
            s12.lepas()
            s13.lepas()
            print("Pulsa kedua servo dimatikan.")


if __name__ == "__main__":
    main()
