"""
SISTEM KENDALI ARAH BADAN ROBOT (motor) — P / PI / PID.

Yang dikendalikan: arah badan robot saat MAJU MENDEKATI target (mark, atau daun sebelum diserok).
  error e  = sudut target di gambar kamera (derajat, + = target di kanan), setpoint 0 (target lurus di depan)
  output w = kecepatan belok yang diminta (derajat/detik, + = ke kanan)
  w diubah ke perintah motor memakai hasil ukur putar:  u = w x SPEED_PUTAR / PUTAR_DERAJAT_S
                                                       kiri = dasar + u, kanan = dasar - u
  Jadi KP berarti "derajat/detik belok per derajat error" (1/s) dan tidak perlu disetel ulang
  setiap kali kecepatan motor diukur ulang.

Pilih di config.py:  KENDALI_MODE = "PID" | "PI" | "P" | "TANPA"
  "TANPA" = tanpa sistem kendali: putar badan sekali, lalu maju lurus / selangkah demi selangkah (pembanding)
Servo kamera TIDAK memakai sistem kendali (langkah tetap per kolom, lihat kolom.py).

  kendali/pid.py   kelas PID (P dan PI = PID dengan Ki/Kd = 0), dari robot_daun
Nilai e, P, I, D, u setiap frame tercatat di log_robot.csv (kolom kendali, e_deg, p, i, d, u) untuk laporan.
"""
import config as C

from .pid import PID


def buat_pengendali(mode=None):
    """PID arah badan sesuai KENDALI_MODE, atau None kalau "TANPA"."""
    mode = (mode or C.KENDALI_MODE).upper()
    if mode == "TANPA":
        return None
    if mode not in ("P", "PI", "PID"):
        raise ValueError(f"KENDALI_MODE harus 'P', 'PI', 'PID', atau 'TANPA', bukan {mode!r}")
    kp = C.KP_BELOK_P if mode == "P" else C.KP_BELOK
    ki = 0.0 if mode == "P" else C.KI_BELOK
    kd = C.KD_BELOK if mode == "PID" else 0.0
    ke_w = float(C.PUTAR_DERAJAT_S) / max(float(C.SPEED_PUTAR), 1.0)    # derajat/detik per 1 perintah selisih
    return PID(kp, ki, kd, u_maks=C.BELOK_U_MAKS * ke_w, i_maks=C.BELOK_I_MAKS * ke_w, d_filter=C.BELOK_D_FILTER)


def ke_perintah(w):
    """Kecepatan belok (derajat/detik) -> selisih perintah motor u (kiri = dasar + u, kanan = dasar - u)."""
    u = w * float(C.SPEED_PUTAR) / max(float(C.PUTAR_DERAJAT_S), 1.0)
    return max(-C.BELOK_U_MAKS, min(C.BELOK_U_MAKS, u))
