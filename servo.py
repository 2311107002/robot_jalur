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
#  SERVO DIMATIKAN. False = program robot TIDAK menggerakkan servo sama sekali: pulsa kedua pin dimatikan dan
#  kamera diam. Daun / mark dibidik dengan memutar BADAN robot. True = servo dipakai lagi seperti dulu.
#  Mengatur posisi kamera secara manual tetap bisa:  python lemas.py manual
SERVO_AKTIF = False
# =============================================================================================================
#  POSISI AWAL MANUAL — ditulis langsung di sini, TIDAK diambil dari PAN_RUMAH / TILT_RUMAH di config.py.
#  Dipakai saat Raspberry Pi menyala (servo_default.py), saat SETIAP program mulai, setiap servo.rumah(), dan
#  saat program selesai. Mau ganti posisi? Ubah dua angka ini saja.
POSISI_PAN = 115
POSISI_TILT = 180
# =============================================================================================================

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


def matikan_pulsa():
    """Matikan pulsa kedua kanal PWM servo (servo lemas). Tidak apa-apa kalau PWM belum pernah aktif."""
    for p in glob.glob(f"{PWM_ROOT}/pwmchip*/pwm[01]/enable"):
        try:
            _tulis(p, 0)
        except OSError as e:
            print(f"PERINGATAN: pulsa servo tidak bisa dimatikan ({p}: {e})", flush=True)


def ke_posisi_awal(pan, tilt, ulang=2, jeda=0.3):
    """Urutan manual: matikan pulsa 2x, lalu kirim pan 115 & tilt 170 2x (angka dari POSISI_PAN / POSISI_TILT).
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


class PanTilt:
    def __init__(self, dummy=False):
        self.mati = not SERVO_AKTIF and not dummy
        if self.mati:
            matikan_pulsa()
            self.pan = ServoMati(C.SERVO_PAN_PIN, POSISI_PAN)
            self.tilt = ServoMati(C.SERVO_TILT_PIN, POSISI_TILT)
            self.driver = "DIMATIKAN (SERVO_AKTIF = False di servo.py)"
            return
        if not dummy:                             # perintah terminal lepas / lemas / p 115 / t 180 / ... (lemas.py)
            try:
                import lemas
                lemas.perintah()
            except ImportError:
                pass
        jenis = ServoDummy if dummy else HwPwmServo
        self.pan = jenis(C.SERVO_PAN_PIN, POSISI_PAN)
        self.tilt = jenis(C.SERVO_TILT_PIN, POSISI_TILT)
        self.driver = "dummy (tidak bergerak)" if dummy else "PWM hardware"
        ke_posisi_awal(self.pan, self.tilt)      # matikan pulsa 2x, lalu pan 115 / tilt 170 dikirim 2x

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
        """Kembali ke posisi awal manual (pan 115 / tilt 170), tunggu servo sampai, lalu pan dilepas."""
        if self.mati:
            matikan_pulsa()
            return
        self.rumah()
        time.sleep(1.0)
        self.pan.lepas()                          # pan tidak menahan beban -> dilepas
        # tilt menahan berat kamera: pulsa PWM hardware tetap menyala supaya kamera tidak melorot
