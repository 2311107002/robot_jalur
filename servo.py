"""
Dua servo kamera (pan = bawah, tilt = atas) di PWM HARDWARE Raspberry Pi (/sys/class/pwm).
Pulsa dibuat chip PWM, bukan CPU -> servo tidak gemetar walau YOLO memakai CPU 100 %.

  PanTilt(dummy=False)   .geser(dpan, dtilt)   .ke(pan, tilt)   .rumah()   .close()
Semua sudut dalam sudut SERVO 0..180 dan selalu dibatasi ke PAN_BATAS / TILT_BATAS di config.py.
"""
import glob
import os
import time

import config as C

# =============================================================================================================
#  True  = servo digerakkan program (mengikuti daun / mark, lalu kembali ke posisi default).
#  False = program robot TIDAK menyentuh servo sama sekali, hanya lemas.py. Daun dibidik dengan memutar BADAN robot.
SERVO_AKTIF = False
#  POSISI DEFAULT: dipakai saat Raspberry Pi menyala (servo_default.py), saat setiap program mulai dan selesai, dan
#  setiap servo.rumah(). Angkanya dari PAN_RUMAH / TILT_RUMAH di config.py -> ubah di config.py saja.
#  Pengaman: kalau angkanya di luar PAN_BATAS / TILT_BATAS, dipakai batas terdekat supaya braket tidak membentur.
POSISI_PAN = max(min(C.PAN_BATAS), min(max(C.PAN_BATAS), C.PAN_RUMAH))
POSISI_TILT = max(min(C.TILT_BATAS), min(max(C.TILT_BATAS), C.TILT_RUMAH))
if (POSISI_PAN, POSISI_TILT) != (C.PAN_RUMAH, C.TILT_RUMAH):
    print(f"PERINGATAN config.py: PAN_RUMAH {C.PAN_RUMAH} / TILT_RUMAH {C.TILT_RUMAH} di luar batas pan {C.PAN_BATAS}, "
          f"tilt {C.TILT_BATAS} -> dipakai pan {POSISI_PAN}, tilt {POSISI_TILT}. Betulkan di config.py.", flush=True)
# =============================================================================================================

#  Pengaman terakhir: sudut apa pun yang keluar ke pin servo dipaksa di dalam PAN_BATAS / TILT_BATAS.
#  Hanya program kalibrasi yang boleh mematikannya (untuk mencari batas baru).
PAKSA_BATAS = True

PWM_ROOT = "/sys/class/pwm"
KANAL_PWM = {12: 0, 18: 0, 13: 1, 19: 1}     # GPIO -> kanal PWM hardware Pi 3


def _tulis(path, nilai):
    with open(path, "w") as f:
        f.write(str(int(nilai)))


def _cari_pwmchip():
    for p in sorted(glob.glob(f"{PWM_ROOT}/pwmchip*")):
        try:
            if int(open(f"{p}/npwm").read()) >= 2:
                return p
        except (OSError, ValueError):
            pass
    raise RuntimeError("PWM hardware belum aktif (tidak ada /sys/class/pwm/pwmchip* dengan 2 kanal).\n"
                       "  Jalankan sekali:  bash aktifkan_pwm_hw.sh   lalu   sudo reboot")


class HwPwmServo:
    """Satu servo: sudut 0..180 -> pulsa SERVO_MIN_PULSE..SERVO_MAX_PULSE, 50 Hz."""

    def __init__(self, gpio, sudut_awal):
        if gpio not in KANAL_PWM:
            raise RuntimeError(f"GPIO {gpio} tidak bisa PWM hardware. Pakai GPIO 12 dan 13 (pin fisik 32 dan 33).")
        self.gpio = gpio
        chip = _cari_pwmchip()
        self.dir = f"{chip}/pwm{KANAL_PWM[gpio]}"
        if not os.path.isdir(self.dir):
            _tulis(f"{chip}/export", KANAL_PWM[gpio])
        t0 = time.monotonic()
        while True:                               # udev butuh sesaat memberi hak akses setelah export
            try:
                with open(f"{self.dir}/period", "w"):
                    break
            except (PermissionError, FileNotFoundError) as e:
                if time.monotonic() - t0 > 3:
                    raise RuntimeError(f"Tidak bisa menulis {self.dir}/period. Jalankan bash aktifkan_pwm_hw.sh, "
                                       "reboot, lalu coba lagi.") from e
                time.sleep(0.05)
        self.period = 20_000_000                  # 50 Hz dalam nanodetik
        try:
            _tulis(f"{self.dir}/enable", 0)
        except OSError:
            pass
        _tulis(f"{self.dir}/duty_cycle", 0)
        _tulis(f"{self.dir}/period", self.period)
        self.sudut, self.aktif = None, False
        self.atur(sudut_awal)

    def atur(self, a):
        a = max(0.0, min(180.0, float(a)))
        if PAKSA_BATAS:
            a = _batasi(a, C.TILT_BATAS if self.gpio == C.SERVO_TILT_PIN else C.PAN_BATAS)
        self.sudut = a
        ns = (C.SERVO_MIN_PULSE + (C.SERVO_MAX_PULSE - C.SERVO_MIN_PULSE) * a / 180.0) * 1e9
        _tulis(f"{self.dir}/duty_cycle", max(0, min(self.period, ns)))
        if not self.aktif:                         # pulsa menyala lagi setelah lepas()
            _tulis(f"{self.dir}/enable", 1)
            self.aktif = True

    def lepas(self):
        try:
            _tulis(f"{self.dir}/enable", 0)
        except OSError:
            pass
        self.aktif = False


class ServoDummy:
    def __init__(self, gpio, sudut_awal):
        self.sudut, self.aktif = float(sudut_awal), True

    def atur(self, a):
        self.sudut, self.aktif = max(0.0, min(180.0, float(a))), True

    def lepas(self):
        self.aktif = False


class ServoMati:
    """Servo dimatikan (SERVO_AKTIF = False): tidak menyentuh pin, sudut dianggap tetap di posisi awal."""

    def __init__(self, gpio, sudut_awal):
        self.sudut, self.aktif = float(sudut_awal), False

    def atur(self, a):
        pass

    def lepas(self):
        pass


def ke_posisi_awal(pan, tilt, ulang=2, jeda=0.3):
    """Matikan pulsa pan 2x, lalu kirim posisi default 2x (POSISI_PAN / POSISI_TILT).
    pan, tilt = objek HwPwmServo (atau ServoDummy)."""
    for _ in range(ulang):                        # 1) matikan pulsa pan, 2 kali
        pan.lepas()                               # tilt tidak dilepas: selalu ditahan di POSISI_TILT
        time.sleep(jeda)
    for _ in range(ulang):                        # 2) ketik posisi, 2 kali
        tilt.atur(POSISI_TILT)
        time.sleep(jeda)
        pan.atur(POSISI_PAN)
        time.sleep(jeda)


def _batasi(v, batas):
    return max(min(batas), min(max(batas), v))


def goyang_aman(gpio):
    """Dua sudut untuk menggoyang servo di pin itu tanpa keluar dari batas config.py."""
    rumah, batas = ((POSISI_TILT, C.TILT_BATAS) if gpio == C.SERVO_TILT_PIN else (POSISI_PAN, C.PAN_BATAS))
    lain = _batasi(rumah + 10, batas)
    return rumah, lain if lain != rumah else _batasi(rumah - 10, batas)


class PanTilt:
    def __init__(self, dummy=False):
        self.mati = not SERVO_AKTIF and not dummy
        if self.mati:
            self.pan = ServoMati(C.SERVO_PAN_PIN, POSISI_PAN)
            self.tilt = ServoMati(C.SERVO_TILT_PIN, POSISI_TILT)
            self.driver = "TIDAK DISENTUH (hanya lemas.py yang menggerakkan servo)"
            return
        if not dummy:                             # perintah terminal lepas / lemas / p 120 / t 40 / ... (lemas.py)
            try:
                import lemas
                lemas.perintah()
            except ImportError:
                pass
        jenis = ServoDummy if dummy else HwPwmServo
        self.pan = jenis(C.SERVO_PAN_PIN, POSISI_PAN)
        self.tilt = jenis(C.SERVO_TILT_PIN, POSISI_TILT)
        self.driver = "dummy (tidak bergerak)" if dummy else "PWM hardware"
        ke_posisi_awal(self.pan, self.tilt)      # matikan pulsa pan 2x, lalu posisi default 2x

    @property
    def sudut(self):
        return self.pan.sudut, self.tilt.sudut

    def ke(self, pan, tilt):
        """Pindah ke sudut servo (dibatasi). True kalau ada servo yang benar-benar berubah."""
        lama = self.sudut
        self.pan.atur(_batasi(pan, C.PAN_BATAS))
        self.tilt.atur(_batasi(tilt, C.TILT_BATAS))
        return self.sudut != lama

    def geser(self, dpan, dtilt):
        return self.ke(self.pan.sudut + dpan, self.tilt.sudut + dtilt)

    def rumah(self):
        """Ke posisi awal manual (POSISI_PAN / POSISI_TILT di atas), tidak dibatasi PAN_BATAS / TILT_BATAS."""
        lama = self.sudut
        self.pan.atur(POSISI_PAN)
        self.tilt.atur(POSISI_TILT)
        return self.sudut != lama

    def segarkan(self, jeda=0.3):
        """Sama dengan perintah 'lepas' lalu gerak di kalibrasi_servo: pulsa kedua servo dimatikan sebentar,
        lalu dinyalakan lagi SATU PER SATU di sudut yang sama. Servo yang 'macet' setelah program mulai
        (mentok ke kiri, tidak mau pindah) kembali menuruti pulsa. Dipanggil setelah kamera/motor siap."""
        self.pan.lepas()
        self.tilt.lepas()
        time.sleep(jeda)
        self.tilt.atur(self.tilt.sudut)
        time.sleep(jeda)
        self.pan.atur(self.pan.sudut)

    def close(self):
        """Kembali ke posisi default, tunggu servo sampai, lalu pan dilepas."""
        if self.mati:
            return
        self.rumah()
        time.sleep(1.0)
        self.pan.lepas()                          # pan tidak menahan beban -> dilepas
        # tilt menahan berat kamera: pulsa PWM hardware tetap menyala supaya kamera tidak melorot
