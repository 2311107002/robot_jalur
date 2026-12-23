"""
PELAKSANA GERAK (thread 100 Hz) + ODOMETRI berbasis waktu.

Loop kamera di Pi 3 hanya beberapa kali per detik. Kalau "maju 50 cm" atau "putar 90°" diatur per frame,
melesetnya bisa puluhan cm/derajat. Karena itu gerakan dijalankan thread ini dengan resolusi 10 ms,
sementara loop kamera tetap bisa menghentikan (stop) atau menjeda (jeda) kapan saja.

Tanpa encoder: jarak = waktu x kecepatan terukur (JELAJAH_CM_S, KERUK_CM_S, BUANG_CM_S, PUTAR_DERAJAT_S).
Pose robot (x, y, arah) dihitung dari perintah itu. Konvensi: arah 0° = sumbu y (depan saat mulai),
arah positif = berputar ke KANAN. x positif = kanan.
"""
import math
import threading
import time
from collections import deque

import config as C

# JALAN - BERHENTI saat menjelajah: motor tidak bisa lebih pelan dari MOTOR_PWM_MIN (di bawah itu macet), jadi robot
# maju sebentar, berhenti supaya kamera melihat gambar yang diam, lalu maju lagi. Berlaku untuk semua gerak "jelajah"
# (jalur, kembali ke jalur, menghindar). Nilai bawaan ini dipakai kalau belum ada di config.py.
for _k, _v in (("JELAJAH_MAJU_S", 0.3),        # lama tiap maju (detik)
               ("JELAJAH_BERHENTI_S", 1.5),    # lama tiap berhenti (detik). 0 = jalan terus seperti dulu
               ("JELAJAH_LANGKAH_CM", 6.0)):   # jarak NYATA satu kali maju (cm)  <-- UKUR: kalibrasi_motor -> langkah 10
    if not hasattr(C, _k):
        setattr(C, _k, _v)
BERHENTI_MAKS_S = 5.0          # paling lama menunggu hasil YOLO sebelum maju lagi

MODE = {   # mode -> (nama kecepatan, nama cm/s)
    "jelajah": ("SPEED_JELAJAH", "JELAJAH_CM_S"),
    "keruk": ("SPEED_KERUK", "KERUK_CM_S"),
    "buang": ("SPEED_BUANG", "BUANG_CM_S"),
}


def _kec(mode):
    s, v = MODE[mode]
    return float(getattr(C, s)), float(getattr(C, v))


def cm_per_detik(perintah):
    """Kecepatan maju (cm/s) untuk perintah 0..100, interpolasi linear dari titik hasil ukur
    (0, 0), (SPEED_JELAJAH, JELAJAH_CM_S), (SPEED_KERUK, KERUK_CM_S), (SPEED_BUANG, BUANG_CM_S)."""
    titik = sorted({(0.0, 0.0), *((float(getattr(C, s)), float(getattr(C, v))) for s, v in MODE.values())})
    p = abs(float(perintah))
    for (x0, y0), (x1, y1) in zip(titik, titik[1:]):
        if p <= x1:
            return y0 + (y1 - y0) * (p - x0) / max(x1 - x0, 1e-6)
    x1, y1 = titik[-1]
    return y1 * p / max(x1, 1e-6)                 # di atas titik ukur terbesar: sebanding


def maju_cm(cm, mode="jelajah"):
    """Aksi maju (cm > 0) / mundur (cm < 0) sejauh |cm|."""
    s, v = _kec(mode)
    arah = 1 if cm >= 0 else -1
    if mode == "jelajah" and C.JELAJAH_BERHENTI_S > 0 and C.JELAJAH_MAJU_S > 0:      # maju - berhenti - maju ...
        return {"nama": f"{'maju' if arah > 0 else 'mundur'} {abs(cm):.0f} cm ({mode})", "kiri": arah * s,
                "kanan": arah * s, "durasi": 1e9, "v": arah * C.JELAJAH_LANGKAH_CM / C.JELAJAH_MAJU_S, "w": 0.0,
                "langkah": True, "sisa": abs(float(cm)), "maju": False, "t_fase": None}
    return {"nama": f"{'maju' if arah > 0 else 'mundur'} {abs(cm):.0f} cm ({mode})", "kiri": arah * s,
            "kanan": arah * s, "durasi": abs(cm) / max(v, 0.1), "v": arah * v, "w": 0.0}


def maju_waktu(detik, mode="keruk", mundur=False):
    s, v = _kec(mode)
    arah = -1 if mundur else 1
    return {"nama": f"{'mundur' if mundur else 'maju'} {detik:.1f} s ({mode})", "kiri": arah * s, "kanan": arah * s,
            "durasi": float(detik), "v": arah * v, "w": 0.0}


def durasi_putar(deg):
    """Lama putar di tempat: derajat / PUTAR_DERAJAT_S + PUTAR_TUNDA_S (waktu motor mulai berputar)."""
    if abs(deg) < 0.5:
        return 0.0
    return abs(deg) / max(float(C.PUTAR_DERAJAT_S), 1.0) + max(0.0, float(getattr(C, "PUTAR_TUNDA_S", 0.0)))


def putar(deg):
    """Aksi putar di tempat. deg > 0 = ke KANAN."""
    s = float(C.SPEED_PUTAR)
    arah = 1 if deg >= 0 else -1
    durasi = durasi_putar(deg)
    w = abs(deg) / durasi if durasi > 0 else 0.0           # odometri: total sudut tepat = deg
    return {"nama": f"putar {'kanan' if arah > 0 else 'kiri'} {abs(deg):.0f}°", "kiri": arah * s, "kanan": -arah * s,
            "durasi": durasi, "v": 0.0, "w": arah * w}


def diam(detik):
    return {"nama": f"diam {detik:.1f} s", "kiri": 0, "kanan": 0, "durasi": float(detik), "v": 0.0, "w": 0.0}


def norm_sudut(a):
    """Sudut ke rentang -180..180."""
    return (a + 180.0) % 360.0 - 180.0


class Gerak:
    def __init__(self, motor, pose=(0.0, 0.0, 0.0), clock=time.monotonic):
        self.motor, self.clock = motor, clock
        self.lock = threading.RLock()
        self.antre = []
        self.aksi = None               # aksi yang sedang jalan
        self.t_akhir = 0.0             # waktu aksi sekarang selesai
        self.sisa_jeda = None          # sisa waktu aksi saat dijeda
        self.jeda_aktif = False
        self.x, self.y, self.th = map(float, pose)
        self._t = clock()
        self._kick_sampai = 0.0
        self._out_lama = (0.0, 0.0)
        self.t_diam = clock()          # waktu terakhir motor berhenti (untuk deteksi yang "segar")
        self.syarat_langkah = None     # fungsi -> True kalau kamera sudah cukup melihat (diisi otak.py)
        self._t_mulai = None           # motor mulai bergerak pada waktu ini (None = sedang diam)
        self._riwayat = deque(maxlen=20)   # (mulai, selesai) gerakan terakhir
        self._jalan = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    # ---------------- perintah
    def jalankan(self, *aksi):
        """Ganti semua gerakan dengan urutan aksi ini."""
        with self.lock:
            self.antre = list(aksi)
            self.aksi = None
            self.sisa_jeda = None

    def kontinu(self, kiri, kanan):
        """Gerak TERUS (sampai stop / jalankan) dengan perintah kiri/kanan yang boleh diganti tiap frame
        (dipakai sistem kendali P/PI/PID). Odometri: maju = rata-rata cm/s kedua sisi (cm_per_detik),
        belok = selisih kiri-kanan, diskalakan dari hasil ukur putar (PUTAR_DERAJAT_S pada SPEED_PUTAR)."""
        kiri, kanan = max(-100.0, min(100.0, float(kiri))), max(-100.0, min(100.0, float(kanan)))
        vk = math.copysign(cm_per_detik(kiri), kiri)
        vn = math.copysign(cm_per_detik(kanan), kanan)
        a = {"nama": f"kendali kiri {kiri:.0f} kanan {kanan:.0f}", "kiri": kiri, "kanan": kanan, "durasi": 1e9,
             "v": (vk + vn) / 2,
             "w": (kiri - kanan) * float(C.PUTAR_DERAJAT_S) / max(2.0 * float(C.SPEED_PUTAR), 1.0),
             "kontinu": True}
        with self.lock:
            if self.aksi is not None and self.aksi.get("kontinu") and not self.antre:
                self.aksi.update(a)               # ganti perintah tanpa memulai aksi baru (tidak ada kick ulang)
            else:
                self.antre, self.aksi, self.sisa_jeda = [], a, None
                self.t_akhir = self.clock() + a["durasi"]

    def stop(self):
        with self.lock:
            self.antre, self.aksi, self.sisa_jeda = [], None, None
        self._kirim(0.0, 0.0)

    def jeda(self):
        with self.lock:
            if self.jeda_aktif:
                return
            self.jeda_aktif = True
            if self.aksi is not None:
                self.sisa_jeda = max(0.0, self.t_akhir - self.clock())
        self._kirim(0.0, 0.0)

    def lanjut(self):
        with self.lock:
            if not self.jeda_aktif:
                return
            self.jeda_aktif = False
            if self.aksi is not None and self.sisa_jeda is not None:
                self.t_akhir = self.clock() + self.sisa_jeda
            self.sisa_jeda = None

    @property
    def sibuk(self):
        with self.lock:
            return self.aksi is not None or bool(self.antre)

    @property
    def nama_aksi(self):
        with self.lock:
            return self.aksi["nama"] if self.aksi else ("jeda" if self.jeda_aktif else "diam")

    def pose(self):
        with self.lock:
            return self.x, self.y, self.th

    def set_pose(self, x, y, th):
        with self.lock:
            self.x, self.y, self.th = float(x), float(y), float(th)

    def bergerak_pada(self, t):
        """True kalau robot sedang bergerak (atau baru saja berhenti) pada waktu t -> gambar saat itu kabur."""
        with self.lock:
            if self._t_mulai is not None and t >= self._t_mulai:
                return True
            return any(a <= t <= b + 0.15 for a, b in self._riwayat)

    # ---------------- thread
    def _langkah(self, now, lama):
        """Satu putaran loop untuk aksi maju - berhenti. Mengembalikan lama (detik) robot bergerak di putaran ini."""
        a = self.aksi
        if a["t_fase"] is None:                                # langkah pertama langsung maju
            a["maju"], a["t_fase"] = True, now + C.JELAJAH_MAJU_S * min(1.0, a["sisa"] / C.JELAJAH_LANGKAH_CM)
            return 0.0
        if a["maju"]:
            gerak = min(lama, max(0.0, a["t_fase"] - (now - lama)))
            a["sisa"] -= abs(a["v"]) * gerak
            if now >= a["t_fase"]:
                a["maju"], a["t_fase"] = False, now
                if a["sisa"] <= 0.5:
                    self.t_akhir = now                         # sampai -> aksi selesai
            return gerak
        diam = now - a["t_fase"]
        cukup = self.syarat_langkah is None or self.syarat_langkah()
        if diam >= C.JELAJAH_BERHENTI_S and (cukup or diam >= BERHENTI_MAKS_S):
            a["t_fase"] = None
        return 0.0

    def _kirim(self, kiri, kanan, boleh_kick=True):
        kiri, kanan = float(kiri), float(kanan)
        now = self.clock()
        lama = self._out_lama
        mulai = any(b != 0 and (a == 0 or (a > 0) != (b > 0)) for a, b in zip(lama, (kiri, kanan)))
        if not boleh_kick:
            self._kick_sampai = 0.0
        elif mulai and C.MOTOR_KICK_S > 0:
            self._kick_sampai = now + C.MOTOR_KICK_S
        if (kiri, kanan) == (0.0, 0.0) and lama != (0.0, 0.0):
            self.t_diam = now
            with self.lock:
                self._riwayat.append((self._t_mulai if self._t_mulai is not None else now, now))
                self._t_mulai = None
        elif (kiri, kanan) != (0.0, 0.0) and lama == (0.0, 0.0):
            self._t_mulai = now
        self._out_lama = (kiri, kanan)
        if now < self._kick_sampai and (kiri, kanan) != (0.0, 0.0):
            # kick: 100 % sebentar ke arah yang sama (melawan gesek statis), odometri tidak terpengaruh
            self.motor.drive(math.copysign(100, kiri) if kiri else 0, math.copysign(100, kanan) if kanan else 0)
        else:
            self.motor.drive(kiri, kanan)

    def _loop(self, dt=0.01):
        while self._jalan:
            now = self.clock()
            with self.lock:
                langkah = now - self._t
                self._t = now
                aktif = self.aksi is not None and not self.jeda_aktif
                # odometri dari aksi yang berjalan
                if aktif and langkah > 0:
                    a = self.aksi
                    if a.get("langkah"):
                        lama = self._langkah(now, langkah)
                    else:
                        lama = min(langkah, max(0.0, self.t_akhir - (now - langkah)))
                    if lama > 0:
                        self.th = norm_sudut(self.th + a["w"] * lama)
                        r = math.radians(self.th)
                        self.x += a["v"] * lama * math.sin(r)
                        self.y += a["v"] * lama * math.cos(r)
                if self.jeda_aktif:
                    out = (0.0, 0.0)
                else:
                    if self.aksi is not None and now >= self.t_akhir:
                        self.aksi = None
                    if self.aksi is None and self.antre:
                        self.aksi = self.antre.pop(0)
                        self.t_akhir = now + self.aksi["durasi"]
                    out = (self.aksi["kiri"], self.aksi["kanan"]) if self.aksi else (0.0, 0.0)
                    if self.aksi and self.aksi.get("langkah") and not self.aksi["maju"]:
                        out = (0.0, 0.0)                       # sedang berhenti melihat
                # putar di tempat (v = 0, w != 0): tanpa kick kecuali MOTOR_KICK_PUTAR (putar singkat jadi kebablasan)
                kick = not (self.aksi and self.aksi.get("w") and not self.aksi.get("v")
                            and not getattr(C, "MOTOR_KICK_PUTAR", True))
            self._kirim(*out, boleh_kick=kick)
            time.sleep(dt)

    def close(self):
        self._jalan = False
        self._thread.join(timeout=1)
        self.motor.drive(0, 0)

