"""
Driver motor L298N dari GPIO Raspberry Pi (4WD: 2 motor kiri paralel + 2 motor kanan paralel).

  Motor()        -> drive(kiri, kanan) perintah -100..100, close()
  MotorDummy()   -> sama, tanpa hardware (uji program / simulasi)

Perintah kecepatan 1..100 dipetakan ke duty MOTOR_PWM_MIN..100 % (kompensasi zona mati motor TT + beban),
lalu duty-nya dikali MOTOR_SKALA_KIRI / KANAN (koreksi supaya jalan lurus).
Jumper ENA/ENB di L298N harus DILEPAS (EN disambung ke GPIO). GPIO 9/10/11 = SPI: SPI harus mati.
"""
import config as C


def ke_duty(v):
    """Perintah -100..100 -> duty -1..1 dengan kompensasi zona mati. 0 tetap 0."""
    v = max(-100.0, min(100.0, float(v)))
    if abs(v) < 0.5:
        return 0.0
    d = (C.MOTOR_PWM_MIN + (100.0 - C.MOTOR_PWM_MIN) * abs(v) / 100.0) / 100.0
    return d if v > 0 else -d


def duty_kiri_kanan(kiri, kanan):
    """Perintah kiri/kanan -> duty -1..1 setelah koreksi lurus MOTOR_SKALA_KIRI / KANAN.
    Skala dikalikan ke DUTY, bukan ke perintah: di kecepatan rendah hampir semua duty berasal dari MOTOR_PWM_MIN,
    jadi mengalikan perintah (cara lama) hampir tidak mengubah apa pun. Kalau hasilnya lebih dari 100 %, kedua sisi
    dikecilkan bersama supaya perbandingannya tetap (berlaku juga untuk sentakan awal 100 %)."""
    a, b = ke_duty(kiri) * C.MOTOR_SKALA_KIRI, ke_duty(kanan) * C.MOTOR_SKALA_KANAN
    m = max(1.0, abs(a), abs(b))
    return a / m, b / m


class L298NSisi:
    """Satu sisi: dua pin arah (IN) + satu pin enable (EN) PWM."""

    def __init__(self, maju, mundur, enable):
        from gpiozero import DigitalOutputDevice, PWMOutputDevice
        self.fwd = DigitalOutputDevice(maju, initial_value=False)
        self.bwd = DigitalOutputDevice(mundur, initial_value=False)
        self.en = PWMOutputDevice(enable, initial_value=0)
        try:
            self.en.frequency = C.MOTOR_PWM_HZ
        except Exception:
            pass

    def atur(self, d):
        """d = duty -1..1 (sudah dikompensasi)."""
        d = max(-1.0, min(1.0, float(d)))
        if d == 0:
            self.fwd.off()
            self.bwd.off()
            self.en.value = 1.0 if C.MOTOR_REM else 0.0
        elif d > 0:
            self.bwd.off()
            self.fwd.on()
            self.en.value = d
        else:
            self.fwd.off()
            self.bwd.on()
            self.en.value = -d

    def close(self):
        for p in (self.en, self.fwd, self.bwd):
            try:
                p.off()
                p.close()
            except Exception:
                pass


class Motor:
    def __init__(self):
        def sisi(p):
            try:
                return L298NSisi(p["maju"], p["mundur"], p["enable"])
            except Exception as e:
                if "busy" in str(e).lower() or e.__class__.__name__ == "GPIOPinInUse":
                    raise RuntimeError(f"Pin motor {p} sedang dipakai. GPIO 9/10/11 adalah pin SPI: matikan SPI "
                                       "(sudo raspi-config nonint do_spi 1) lalu reboot. Pastikan juga tidak ada "
                                       "program robot lain yang jalan.") from e
                raise
        self.kiri, self.kanan = sisi(C.MOTOR_KIRI), sisi(C.MOTOR_KANAN)
        self.perintah = (0.0, 0.0)
        self.nama = "GPIO L298N"

    def drive(self, kiri, kanan):
        """Perintah -100..100 tiap sisi (kompensasi zona mati + skala kiri/kanan)."""
        self.perintah = (float(kiri), float(kanan))
        a, b = duty_kiri_kanan(kiri, kanan)
        self.kiri.atur(a)
        self.kanan.atur(b)

    def drive_duty(self, kiri, kanan):
        """Duty mentah -1..1 TANPA kompensasi & skala (untuk mencari MOTOR_PWM_MIN)."""
        self.perintah = (kiri * 100, kanan * 100)
        self.kiri.atur(kiri)
        self.kanan.atur(kanan)

    def close(self):
        try:
            self.drive(0, 0)
        finally:
            self.kiri.close()
            self.kanan.close()


class MotorDummy:
    def __init__(self):
        self.perintah = (0.0, 0.0)
        self.nama = "dummy (motor tidak bergerak)"

    def drive(self, kiri, kanan):
        self.perintah = (float(kiri), float(kanan))

    def drive_duty(self, kiri, kanan):
        self.perintah = (kiri * 100, kanan * 100)

    def close(self):
        self.perintah = (0.0, 0.0)
