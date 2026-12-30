"""
Sama seperti main.py (jelajah, keruk, hindar, kunci, dekati mark, buang), TANPA rute 9 jalur:
robot menjelajah LURUS ke depan. Sesudah menghindar / menyerok / membuang, robot menghadap arah awal lagi
lalu lanjut lurus. main.py dan file lain tidak diubah.

  python main_lurus.py --tunda 10                # berhenti setelah 300 cm ke depan (perkiraan)
  python main_lurus.py --tunda 10 --jarak 150
  python main_lurus.py --tanpa-motor             # uji aman (Ctrl+C untuk selesai)
Opsi lain sama dengan main.py. Data mentah: data/lurus_<tanggal_jam>.xlsx dan data/lurus_terbaru.xlsx
TIDAK ada sensor tembok: pilih --jarak yang lebih pendek dari ruang kosong di depan robot.
"""
import argparse
import csv
import shutil
import signal
import sys
import time
from pathlib import Path

from openpyxl import Workbook

import gerak as G
import main as utama
from jalur import Jalur, beda_arah

DATA = Path(__file__).resolve().parent / "data"
DASAR = str(DATA / time.strftime("lurus_%Y%m%d_%H%M%S"))


def tabel(nama, kolom):
    f = open(f"{DASAR}_{nama}.csv", "w", newline="", encoding="utf-8", buffering=1)
    w = csv.writer(f)
    w.writerow(kolom)
    return f, w


class JalurLurus(Jalur):
    """Satu garis lurus ke depan. Tidak pernah dianggap menyimpang ke samping."""
    jarak = 300.0

    def __init__(self):
        super().__init__([(1, (0, 0), (0, self.jarak))], 1)

    def posisi(self, x, y):
        return y, self.jarak - y, 0.0


class OtakLurus(utama.Otak):
    def __init__(self, *a, **k):
        DATA.mkdir(exist_ok=True)
        self.selesai, self.t0 = False, time.monotonic()
        self.f_det, self.w_det = tabel("deteksi", ["waktu_s", "state", "label", "confidence", "x1", "y1", "x2",
                                                   "y2", "lebar_gambar", "tinggi_gambar", "jarak_maju_cm"])
        self.f_per, self.w_per = tabel("peristiwa", ["waktu_s", "peristiwa"])
        super().__init__(*a, **k)

    def catat(self, teks):
        super().catat(teks)
        self.w_per.writerow([round(time.monotonic() - self.t0, 2), teks])

    def _mulai_kembali(self):             # tidak ada garis yang dituju: cukup menghadap arah awal lagi
        self.latar.mode = "jelajah"
        self.servo.rumah()
        _, _, th = self.g.pose()
        self.g.jalankan(G.putar(beda_arah(th, 0.0)), G.diam(utama.C.PUTAR_JEDA_S))
        self.tahap = "hadap"
        self.status = "KEMBALI: menghadap arah awal"

    def _mulai_belok(self):               # ujung garis = selesai, tidak belok
        self.g.stop()
        self.selesai = True
        self.catat(f"jarak {JalurLurus.jarak:.0f} cm tercapai -> selesai"
                   + (" (masih membawa daun)" if self.membawa else ""))

    def _belok(self, hasil):
        pass

    def update(self, hasil, gray, t_frame):
        if hasil is not None:
            for label in ("daun", "mark", "Manusia", "Object"):
                for conf, x1, y1, x2, y2 in hasil.get(label, []):
                    self.w_det.writerow([round(hasil["t_frame"] - self.t0, 3), self.state, label,
                                         round(float(conf), 3), round(float(x1)), round(float(y1)),
                                         round(float(x2)), round(float(y2)), hasil["W"], hasil["H"],
                                         round(self.g.pose()[1], 1)])
        super().update(hasil, gray, t_frame)
        if self.selesai:
            raise KeyboardInterrupt       # main.py menutup motor, servo, kamera, dan log dengan rapi


def angka(s):
    for tipe in (int, float):
        try:
            return tipe(s)
        except ValueError:
            pass
    return s


def buat_excel():
    wb = Workbook(write_only=True)
    for sheet, akhiran in (("Data_Frame", "frame"), ("Deteksi", "deteksi"), ("Peristiwa", "peristiwa")):
        sumber = Path(f"{DASAR}_{akhiran}.csv")
        if not sumber.exists():
            continue
        ws = wb.create_sheet(sheet)
        ws.freeze_panes = "A2"
        with open(sumber, newline="", encoding="utf-8") as f:
            for baris in csv.reader(f):
                ws.append([angka(v) for v in baris])
    wb.save(f"{DASAR}.xlsx")
    shutil.copy(f"{DASAR}.xlsx", DATA / "lurus_terbaru.xlsx")
    print(f"Excel tersimpan: {DASAR}.xlsx", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--jarak", type=float, default=300)
    a, sisa = ap.parse_known_args()
    JalurLurus.jarak = a.jarak
    DATA.mkdir(exist_ok=True)
    sys.argv = [sys.argv[0], *sisa, "--log", f"{DASAR}_frame.csv"]
    utama.Jalur, utama.Otak = JalurLurus, OtakLurus
    try:
        utama.main()
    except RuntimeError as e:
        print(f"\nERROR: {e}")
    finally:
        for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(s, signal.SIG_IGN)      # jangan terputus saat menyimpan
        if Path(f"{DASAR}_frame.csv").exists():
            buat_excel()
