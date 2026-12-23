"""
GERAK SERVO SEDERHANA: ke posisi default config.py (atau sudut lain), lalu ditahan. Tanpa kamera, YOLO, motor, web.

  python gerak_servo.py                       # posisi default, tahan sampai Ctrl+C
  python gerak_servo.py 100 50                # pan 100, tilt 50 (dibatasi PAN_BATAS / TILT_BATAS)
  python gerak_servo.py --uji                 # bolak-balik ke ujung batas pan dan tilt
  python gerak_servo.py --driver gpiozero     # pakai PWM SOFTWARE (gpiozero), bukan PWM hardware
  python gerak_servo.py --mati                # LANGSUNG matikan pulsa kedua servo (servo lemas), lalu keluar

Dua driver:
  hw       : PWM HARDWARE lewat /sys/class/pwm (sama dengan robot_jalur & tracking_daun). Butuh aktifkan_pwm_hw.sh.
  gpiozero : PWM SOFTWARE (bisa sedikit bergetar), tidak butuh overlay PWM. Kalau servo bergerak dengan gpiozero tapi
             tidak dengan hw (atau sebaliknya), masalahnya di driver; kalau dua-duanya tidak bergerak, masalahnya di
             kabel / GND / daya servo.
Pin diambil dari config.py (SERVO_PAN_PIN, SERVO_TILT_PIN) kalau ada, kalau tidak GPIO 12 (pan) dan 13 (tilt).
Jangan jalankan bersamaan dengan program robot lain.
"""
import argparse
import glob
import os
import time

try:
    import config as C
    PAN_PIN, TILT_PIN = int(C.SERVO_PAN_PIN), int(C.SERVO_TILT_PIN)
    MIN_PULSE, MAX_PULSE = float(C.SERVO_MIN_PULSE), float(C.SERVO_MAX_PULSE)
    PAN0, TILT0, PAN_BATAS, TILT_BATAS = C.PAN_RUMAH, C.TILT_RUMAH, C.PAN_BATAS, C.TILT_BATAS
except Exception:
    PAN_PIN, TILT_PIN, MIN_PULSE, MAX_PULSE = 12, 13, 0.0005, 0.0025
    PAN0, TILT0, PAN_BATAS, TILT_BATAS = 120, 40, (90, 150), (40, 70)

KANAL = {12: 0, 18: 0, 13: 1, 19: 1}         # GPIO -> kanal PWM hardware


def pulsa_us(sudut):
    return (MIN_PULSE + (MAX_PULSE - MIN_PULSE) * max(0.0, min(180.0, sudut)) / 180.0) * 1e6


# ------------------------------------------------------------------ driver PWM hardware (sysfs)
class ServoHw:
    def __init__(self, gpio):
        if gpio not in KANAL:
            raise SystemExit(f"GPIO {gpio} tidak punya PWM hardware (pakai 12/13/18/19) -> coba --driver gpiozero")
        chip = next((p for p in sorted(glob.glob("/sys/class/pwm/pwmchip*"))
                     if os.path.exists(p + "/npwm") and int(open(p + "/npwm").read()) >= 2), None)
        if chip is None:
            raise SystemExit("PWM hardware belum aktif (tidak ada /sys/class/pwm/pwmchip*). Jalankan:\n"
                             "  bash aktifkan_pwm_hw.sh && sudo reboot      atau coba:  --driver gpiozero")
        self.dir = f"{chip}/pwm{KANAL[gpio]}"
        if not os.path.isdir(self.dir):
            self._tulis(f"{chip}/export", KANAL[gpio])
        for _ in range(60):                    # tunggu hak akses dari udev setelah export
            try:
                open(self.dir + "/period", "w").close()
                break
            except (PermissionError, FileNotFoundError):
                time.sleep(0.05)
        try:
            self._tulis(self.dir + "/enable", 0)
        except OSError:
            pass
        self._tulis(self.dir + "/duty_cycle", 0)
        self._tulis(self.dir + "/period", 20_000_000)          # 50 Hz
        self.gpio = gpio

    @staticmethod
    def _tulis(path, v):
        with open(path, "w") as f:
            f.write(str(int(v)))

    def ke(self, sudut):
        self._tulis(self.dir + "/duty_cycle", pulsa_us(sudut) * 1000)
        self._tulis(self.dir + "/enable", 1)

    def baca(self):
        return int(open(self.dir + "/duty_cycle").read()) / 1000, open(self.dir + "/enable").read().strip() == "1"

    def lepas(self):
        self._tulis(self.dir + "/enable", 0)


# ------------------------------------------------------------------ driver PWM software (gpiozero)
class ServoGpiozero:
    def __init__(self, gpio):
        from gpiozero import Servo
        self.s = Servo(gpio, min_pulse_width=MIN_PULSE, max_pulse_width=MAX_PULSE, frame_width=0.02)
        self.gpio, self.sudut = gpio, None

    def ke(self, sudut):
        self.sudut = max(0.0, min(180.0, sudut))
        self.s.value = self.sudut / 90.0 - 1.0          # gpiozero: -1 = pulsa minimum, +1 = pulsa maksimum

    def baca(self):
        return (pulsa_us(self.sudut) if self.sudut is not None else 0.0), self.s.value is not None

    def lepas(self):
        self.s.detach()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pan", nargs="?", type=float, default=PAN0)
    ap.add_argument("tilt", nargs="?", type=float, default=TILT0)
    ap.add_argument("--driver", choices=["hw", "gpiozero"], default="hw")
    ap.add_argument("--uji", action="store_true", help="bolak-balik supaya terlihat apakah servo bergerak")
    ap.add_argument("--mati", action="store_true", help="langsung matikan pulsa kedua servo lalu keluar")
    a = ap.parse_args()
    if a.mati:
        n = 0
        for p in glob.glob("/sys/class/pwm/pwmchip*/pwm[01]/enable"):
            try:
                with open(p, "w") as f:
                    f.write("0")
                n += 1
            except OSError as e:
                print(f"gagal {p}: {e}  -> coba: sudo python gerak_servo.py --mati")
        print(f"Pulsa {n} kanal servo dimatikan (servo lemas)." if n else "Tidak ada kanal PWM yang aktif.")
        return

    jenis = ServoHw if a.driver == "hw" else ServoGpiozero
    pan, tilt = jenis(PAN_PIN), jenis(TILT_PIN)
    print(f"Driver: {a.driver} | pan GPIO {PAN_PIN} | tilt GPIO {TILT_PIN} | pulsa {MIN_PULSE * 1e6:.0f}-"
          f"{MAX_PULSE * 1e6:.0f} µs untuk 0-180°", flush=True)

    def pindah(p, t, ket=""):
        p = max(min(PAN_BATAS), min(max(PAN_BATAS), p))
        t = max(min(TILT_BATAS), min(max(TILT_BATAS), t))
        pan.ke(p)
        tilt.ke(t)
        (dp, ep), (dt, et) = pan.baca(), tilt.baca()
        print(f"  pan {p:5.1f}° ({dp:4.0f} µs {'ON' if ep else 'off'}) | tilt {t:5.1f}° ({dt:4.0f} µs "
              f"{'ON' if et else 'off'})  {ket}", flush=True)

    try:
        if a.uji:
            print("UJI: perhatikan apakah servo benar-benar bergerak ke tiap posisi (2 detik per posisi)")
            for p, t, ket in ((PAN0, TILT0, "<- posisi default"), (min(PAN_BATAS), TILT0, "<- pan minimum"),
                              (max(PAN_BATAS), TILT0, "<- pan maksimum"), (PAN0, TILT0, "<- pan default lagi"),
                              (PAN0, min(TILT_BATAS), "<- tilt minimum"),
                              (PAN0, max(TILT_BATAS), "<- tilt maksimum"), (PAN0, TILT0, "<- posisi default")):
                pindah(p, t, ket)
                time.sleep(2)
            print(f"Selesai uji, servo ditahan di pan {PAN0} | tilt {TILT0}. Ctrl+C untuk keluar (pulsa dimatikan).")
        else:
            pindah(a.pan, a.tilt, "<- ditahan. Ctrl+C untuk keluar.")
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print()
    finally:
        pan.lepas()                             # selalu dimatikan saat keluar: servo lemas, tidak bergerak sendiri
        tilt.lepas()
        print("Pulsa dimatikan (servo lemas).")

if __name__ == "__main__":
    main()
