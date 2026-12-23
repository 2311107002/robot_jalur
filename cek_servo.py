"""
CEK SERVO BERGETAR / BERGESER SENDIRI — mencari penyebabnya, tidak menebak.

  python cek_servo.py             # tahan servo di posisi default 15 detik sambil memantau pulsa PWM
  python cek_servo.py --detik 30
  python cek_servo.py --motor     # sekalian jalankan motor maju-mundur pelan (cek gangguan listrik motor)
  python cek_servo.py --pantau    # HANYA MEMBACA pulsa (servo tidak disentuh) sambil program lain jalan, mis.
                                  # terminal 1: python kalibrasi_servo.py   terminal 2: python cek_servo.py --pantau

Yang diperiksa:
  1. Program / layanan lain yang juga menggerakkan servo (robot lama, tracking_daun, kalibrasi di terminal lain).
  2. Fungsi pin GPIO 12 & 13 (harus PWM).
  3. Pulsa PWM yang BENAR-BENAR keluar ke servo, dibaca 20x per detik dari /sys/class/pwm, sementara program ini
     menahan servo di posisi default:
       - pulsa BERUBAH-UBAH padahal hanya program ini yang memerintah -> ADA PROGRAM LAIN yang ikut menulis
       - pulsa TETAP tapi servo tetap bergetar / bergeser          -> masalah LISTRIK atau SERVO (bukan program)
Jalankan dari folder robot_jalur dengan program robot lain dimatikan.
"""
import argparse
import glob
import os
import subprocess
import time

import config as C
from servo import KANAL_PWM, PanTilt, PWM_ROOT, SERVO_AKTIF

KATA = ("main.py", "tracking_daun", "kalibrasi_servo", "kalibrasi_motor", "servo_default", "uji_scan",
        "test_hw", "robot")


def program_lain():
    out = []
    for p in glob.glob("/proc/[0-9]*/cmdline"):
        pid = int(p.split("/")[2])
        if pid == os.getpid():
            continue
        try:
            cmd = open(p, "rb").read().replace(b"\0", b" ").decode(errors="replace").strip()
        except OSError:
            continue
        if "python" in cmd and any(k in cmd for k in KATA) and "cek_servo" not in cmd:
            out.append((pid, cmd))
    return out


def layanan(nama):
    try:
        return subprocess.run(["systemctl", "is-active", nama], capture_output=True, text=True, timeout=3).stdout.strip()
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return "?"


def fungsi_pin(g):
    for cmd in (["pinctrl", "get", str(g)], ["raspi-gpio", "get", str(g)]):
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=3)
            if r.stdout.strip():
                return r.stdout.strip()
        except (FileNotFoundError, subprocess.TimeoutExpired):
            pass
    return "(pinctrl tidak ada)"


def baca_pwm(kanal):
    d = glob.glob(f"{PWM_ROOT}/pwmchip*/pwm{kanal}")
    if not d:
        return None
    try:
        return int(open(d[0] + "/duty_cycle").read()), open(d[0] + "/enable").read().strip() == "1"
    except (OSError, ValueError):
        return None


def ke_sudut(ns):
    return (ns / 1e9 - C.SERVO_MIN_PULSE) / (C.SERVO_MAX_PULSE - C.SERVO_MIN_PULSE) * 180.0


def pantau(detik):
    """Hanya membaca pulsa yang keluar ke servo (tidak menggerakkan servo), dicetak setiap kali berubah."""
    print("Program yang sedang jalan:")
    for pid, cmd in program_lain() or [(None, "tidak ada")]:
        print(f"   {'PID ' + str(pid) + ': ' if pid else ''}{cmd}")
    print(f"\nMemantau pulsa servo {detik:.0f} detik (servo TIDAK disentuh). Ctrl+C untuk berhenti.")
    print("   waktu | pan (GPIO %d)            | tilt (GPIO %d)" % (C.SERVO_PAN_PIN, C.SERVO_TILT_PIN))
    lama, t0 = None, time.monotonic()
    try:
        while time.monotonic() - t0 < detik:
            baris = []
            for g in (C.SERVO_PAN_PIN, C.SERVO_TILT_PIN):
                v = baca_pwm(KANAL_PWM[g])
                baris.append("tidak terbaca" if v is None else
                             f"{'ON ' if v[1] else 'off'} {v[0] / 1000:5.0f} µs = {ke_sudut(v[0]):5.1f}°")
            if baris != lama:
                print(f"  {time.monotonic() - t0:5.1f}s | {baris[0]:24s} | {baris[1]}", flush=True)
                lama = baris
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    print("\nPan 115° = 1778 µs, tilt 180° = 2500 µs. 'off' = pulsa mati (servo lemas, bisa terputar oleh kabel).")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--detik", type=float, default=15)
    ap.add_argument("--motor", action="store_true", help="jalankan motor maju-mundur pelan selama pemantauan")
    ap.add_argument("--pantau", action="store_true", help="hanya membaca pulsa, servo tidak disentuh")
    a = ap.parse_args()
    if a.pantau:
        pantau(a.detik if a.detik != 15 else 60)
        return

    if not SERVO_AKTIF:
        raise SystemExit("Servo sedang dimatikan (SERVO_AKTIF = False di servo.py). Yang bisa: python cek_servo.py --pantau")

    print("== 1. Program lain yang mungkin menggerakkan servo")
    lain = program_lain()
    for pid, cmd in lain:
        print(f"   PID {pid}: {cmd}")
    if not lain:
        print("   tidak ada")
    for n in ("robot", "servo-default"):
        print(f"   layanan {n}: {layanan(n)}")
    if lain or layanan("robot") == "active":
        print("   -> MATIKAN dulu:  sudo systemctl disable --now robot   dan / atau   kill <PID> di atas, lalu ulangi")

    print("\n== 2. Fungsi pin")
    for nama, g in (("pan", C.SERVO_PAN_PIN), ("tilt", C.SERVO_TILT_PIN)):
        print(f"   {nama} GPIO {g} (kanal PWM {KANAL_PWM.get(g)}): {fungsi_pin(g)}")

    print(f"\n== 3. Servo ditahan di posisi default pan {C.PAN_RUMAH} | tilt {C.TILT_RUMAH}, memantau pulsa "
          f"{a.detik:.0f} detik. PERHATIKAN SERVONYA.")
    pt = PanTilt()
    motor = gerak = None
    if a.motor:
        import gerak as G
        from motor import Motor
        motor = Motor()
        gerak = G.Gerak(motor)
        aksi = []
        for _ in range(int(a.detik // 4) + 1):
            aksi += [G.maju_waktu(1.5, "jelajah"), G.diam(0.5), G.maju_waktu(1.5, "jelajah", mundur=True), G.diam(0.5)]
        gerak.jalankan(*aksi)
        print("   motor maju-mundur pelan (kecepatan jelajah) selama pemantauan")
    harap = {C.SERVO_PAN_PIN: pt.pan.sudut, C.SERVO_TILT_PIN: pt.tilt.sudut}
    catat = {g: [] for g in harap}
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < a.detik:
            for g in harap:
                v = baca_pwm(KANAL_PWM[g])
                if v:
                    catat[g].append(v)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        if gerak:
            gerak.stop()
            gerak.close()
            motor.close()

    print("\n== HASIL")
    ada_lain = False
    for nama, g in (("pan", C.SERVO_PAN_PIN), ("tilt", C.SERVO_TILT_PIN)):
        data = catat[g]
        if not data:
            print(f"   {nama}: pulsa tidak bisa dibaca (PWM hardware belum aktif? jalankan bash aktifkan_pwm_hw.sh)")
            continue
        duty = [d for d, _ in data]
        mati = sum(1 for _, e in data if not e)
        beda = sorted({round(ke_sudut(d)) for d in duty})
        print(f"   {nama}: diperintah {harap[g]:.0f}°, pulsa terbaca {min(duty) / 1000:.0f}-{max(duty) / 1000:.0f} µs "
              f"= sudut {beda[:8]}{' ...' if len(beda) > 8 else ''}, pulsa mati {mati}/{len(data)} kali")
        if len(beda) > 1 or mati:
            ada_lain = True
    print()
    if ada_lain:
        print("KESIMPULAN: pulsa ke servo BERUBAH padahal program ini menahan di satu sudut -> ADA PROGRAM LAIN yang ikut")
        print("            menulis ke servo. Matikan program / layanan di bagian 1, lalu ulangi.")
    else:
        print("KESIMPULAN: pulsa ke servo TETAP (program sudah benar).")
        print("  - Kalau servo TETAP bergetar / bergeser selama tes ini -> masalah LISTRIK atau SERVO:")
        print("      regulator servo sendiri 5-6 V (bukan dari pin 5V Pi), kapasitor 470-1000 µF di dekat servo,")
        print("      GND disatukan di satu titik, kabel sinyal jauh dari kabel motor; coba tukar dengan servo lain.")
        print("      Tilt di 180 (ujung putaran) memang bisa berdengung: coba TILT_RUMAH 177 lewat kalibrasi_servo.py.")
        print("  - Kalau servo DIAM selama tes ini tapi bergetar saat program robot jalan -> ulangi dengan --motor;")
        print("      kalau bergetar hanya saat motor jalan, penyebabnya gangguan listrik motor.")
    pt.close()


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
