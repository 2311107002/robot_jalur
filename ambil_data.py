"""
AMBIL DATA UNTUK LAPORAN — sesuai tabel di percobaan.xlsx. Semua hasil disimpan di folder data_laporan/.

  python ambil_data.py                       # lihat data apa saja yang sudah / belum diambil
  python ambil_data.py komputasi             # tabel Kinerja Komputasi (motor diam, otomatis, ±5 menit)
  python ambil_data.py gerak                 # tabel Kalibrasi gerak (robot maju, kamu ukur dengan meteran)
  python ambil_data.py kendali               # tabel P dan PID: 5 percobaan P + 5 percobaan PID, bergantian.
                                             # tabel, isi paragraf, dan data grafik tampil di terminal
  python ambil_data.py kendali --hasil       # tampilkan lagi hasilnya (robot tidak bergerak)
  python ambil_data.py kendali --baru        # mulai dari nol (data lama dipindah ke folder cadangan, tidak dihapus)
  python ambil_data.py statistik             # tabel Analisis Statistik P dan PID, dihitung dari data kendali (robot tidak bergerak)
  python ambil_data.py ketahanan             # tabel Ketahanan: dipandu dari kondisi ke kondisi, 5 percobaan tiap kondisi
  python ambil_data.py ketahanan redup       # langsung ke satu kondisi (acuan lambat cepat gangguan jarak50 jarak100
                                             # jarak200 redup res2 res3)
  python ambil_data.py ketahanan --hasil     # tampilkan lagi tabel, isi paragraf, dan data diagram batang
  python ambil_data.py ketahanan --baru      # mulai dari nol (data lama dipindah ke folder cadangan)
Lalu:  python olah_data.py                   # hitung semuanya dan isi hasil_percobaan.xlsx

Pilihan tambahan:
  --nomor 3        ulangi percobaan nomor 3 (menggantikan data lama). kendali: tambahkan --mode P atau --mode PID,
                   ketahanan: tulis kondisinya, misalnya  ketahanan redup --nomor 3
  --target daun    kendali: target yang didekati (bawaan mark)
  --conf 0.15      kendali: keyakinan minimal target (bawaan 0.25). Turunkan kalau target tidak terlihat dari jauh
  --coco           kendali: COCO ikut dijalankan seperti di main.py (deteksi jadi lebih lambat). Bawaan: tanpa COCO
Program berhenti di tengah? Jalankan lagi perintah yang sama, percobaan dilanjutkan dari nomor yang belum ada.
Ctrl+C saat robot bergerak = robot berhenti, percobaan itu tidak disimpan. Lihat kamera: http://<ip-pi>:8080
Servo mengikuti SERVO_AKTIF di servo.py. Hentikan dulu program robot lain sebelum mengambil data.
"""
import argparse
import csv
import itertools
import json
import math
import os
import select
import shutil
import signal
import statistics
import sys
import threading
import time
from pathlib import Path

import config as C

HERE = Path(__file__).resolve().parent
DATA = HERE / "data_laporan"
FOTO = DATA / "ketahanan_foto"

# ------------------------------------------------------------------ pengaturan percobaan (ubah SEBELUM mulai)
JUMLAH_UJI = 5                      # ketahanan: percobaan tiap kondisi
JUMLAH_UJI_KENDALI = 5              # kendali: percobaan P dan percobaan PID, masing-masing sebanyak ini
KOMPUTASI_S = 60                    # lama pengukuran tiap keadaan robot (detik)
RESOLUSI = [(320, 240), (640, 480), (160, 120)]                 # baris Resolusi kamera 1, 2, 3
KECEPATAN = {"lambat": 25, "cepat": 75}                         # kecepatan maju menyerok. Sedang = SPEED_KERUK di config.py
FOTO_PER_UJI = 5                    # foto tiap percobaan untuk Precision / Recall
FOTO_GERAK_CM = 25                  # foto bergerak hanya diambil selama 25 cm pertama (sesudah itu daun keluar gambar)
BATAS_BERHASIL_CM = 5               # kendali: berhasil = sampai di dekat target DAN simpangan akhir <= ini
KENDALI_CONF = 0.25                 # kendali: keyakinan minimal target (lebih rendah dari config.py supaya lebih mudah terlihat)
KENDALI_SPEED = 5                   # kendali: kecepatan maju. Lama tiap maju = JELAJAH_MAJU_S, sama dengan saat menjelajah
DEKAT_LANGKAH_MAKS = 8              # kendali: paling banyak sekian kali maju
DEKAT_BESAR = 1.8                   # kendali: berhenti kalau target tampak sekian kali lebih lebar dari awal (50 cm -> ±28 cm)
DEKAT_PUTAR_MAKS = 30               # kendali: putaran badan terbesar tiap langkah (derajat)

JARAK_ACUAN = 40                    # ketahanan: jarak daun di kondisi acuan (cm). Harus di jarak yang pasti terdeteksi
_ACUAN = f"cahaya terang, 1 daun {JARAK_ACUAN} cm di depan kamera, tanpa gangguan"
KONDISI = {   # kode: (nama, yang harus disiapkan, foto diam?, robot dijalankan?, foto bergerak?)
    "acuan": ("Kondisi acuan", _ACUAN, True, True, True),
    "lambat": ("Kecepatan rendah", _ACUAN, False, True, True),
    "cepat": ("Kecepatan tinggi", _ACUAN, False, True, True),
    "gangguan": ("Gangguan", "sama dengan acuan, tapi NYALAKAN gangguannya (misalnya kipas angin)", True, True, False),
    "jarak50": ("Jarak 50 cm", "matikan gangguan, daun dipindah ke 50 cm di depan kamera", True, True, False),
    "jarak100": ("Jarak 1 m", "matikan gangguan, daun dipindah ke 1 m di depan kamera", True, True, False),
    "jarak200": ("Jarak 2 m", "daun dipindah ke 2 m. Robot TIDAK bergerak, hanya foto", True, False, False),
    "redup": ("Cahaya redup", f"daun kembali ke {JARAK_ACUAN} cm, lampu DIREDUPKAN", True, True, False),
    "res2": (f"Resolusi {RESOLUSI[1][0]} x {RESOLUSI[1][1]}", _ACUAN, True, True, False),
    "res3": (f"Resolusi {RESOLUSI[2][0]} x {RESOLUSI[2][1]}", _ACUAN, True, True, False),
}
KEADAAN = [("jelajah", "Menelusuri jalur"), ("kunci", "Mengunci target"), ("dekati", "Mendekati target"),
           ("aman", "Menghindar")]


def _berhenti_rapi(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, _berhenti_rapi)
signal.signal(signal.SIGHUP, _berhenti_rapi)


# ------------------------------------------------------------------ simpan / baca data
def baca_csv(nama):
    try:
        with open(DATA / nama, newline="") as f:
            return list(csv.DictReader(f))
    except FileNotFoundError:
        return []


def tulis_csv(nama, baris):
    """Ditulis ke file sementara dulu, supaya data lama tidak rusak kalau Pi mati mendadak."""
    DATA.mkdir(exist_ok=True)
    p = DATA / nama
    kolom = list(dict.fromkeys(k for b in baris for k in b))
    with open(p.with_suffix(".tmp"), "w", newline="") as f:
        w = csv.DictWriter(f, kolom)
        w.writeheader()
        w.writerows(baris)
        f.flush()
        os.fsync(f.fileno())
    os.replace(p.with_suffix(".tmp"), p)


def simpan_baris(nama, kunci, baris):
    """Tambah satu baris; baris lama dengan kunci yang sama diganti."""
    lama = [b for b in baca_csv(nama) if any(str(b.get(k)) != str(baris[k]) for k in kunci)]
    tulis_csv(nama, lama + [baris])


def baca_json(nama, bawaan):
    try:
        return json.loads((DATA / nama).read_text())
    except FileNotFoundError:
        return bawaan


def tulis_json(nama, isi):
    DATA.mkdir(exist_ok=True)
    p = DATA / nama
    p.with_suffix(".tmp").write_text(json.dumps(isi))
    os.replace(p.with_suffix(".tmp"), p)


def tanya_angka(teks, boleh_kosong=False):
    while True:
        j = input(teks).strip().replace(",", ".")
        if not j and boleh_kosong:
            return None
        try:
            v = float(j)
            if v >= 0:
                return v
        except ValueError:
            pass
        print("  tulis angka, misalnya 12.5")


def tanya_ya(teks):
    while True:
        j = input(teks + " (y/n): ").strip().lower()
        if j in ("y", "n"):
            return j == "y"


def waktu_kini():
    return time.strftime("%Y-%m-%d %H:%M:%S")


# ------------------------------------------------------------------ alat bersama
class Tampilan:
    """Gambar kamera di browser selama percobaan (tanpa YOLO, supaya tidak menambah beban)."""

    def __init__(self, kamera, port):
        self.kamera, self.jalan, self.stream = kamera, True, None
        self.beku = None                                 # gambar tetap yang ditampilkan (kamera tidak dibaca)
        self.kotak = None                                # (box, teks, waktu) target terakhir, digambar di browser
        if port:
            from stream import MjpegStream
            self.stream = MjpegStream(port)
            self.stream.status = "menunggu"
            threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        import cv2
        from kolom import gambar_kolom
        while self.jalan:
            if self.stream.ditonton and self.beku is not None:
                self.stream.update(self.beku)
            elif self.stream.ditonton:
                f = self.kamera.read(lebih_baru_dari=time.monotonic() - 0.2, timeout=0.5)
                if f is not None:
                    f = f.copy()
                    gambar_kolom(f)
                    if self.kotak and time.monotonic() - self.kotak[2] < 2:
                        x1, y1, x2, y2 = (int(v) for v in self.kotak[0])
                        cv2.rectangle(f, (x1, y1), (x2, y2), (0, 0, 255), 2)
                        cv2.putText(f, self.kotak[1], (max(0, x1), max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                                    (0, 0, 255), 1, cv2.LINE_AA)
                    self.stream.update(f)
            time.sleep(0.2)

    def status(self, teks):
        if self.stream:
            self.stream.status = teks

    def close(self):
        self.jalan = False
        time.sleep(0.25)
        if self.stream:
            self.stream.close()


def cpu_waktu():
    a = [int(x) for x in open("/proc/stat").readline().split()[1:9]]
    return sum(a), a[3] + a[4]                       # total, menganggur (idle + iowait)


def ram_mb():
    for b in open("/proc/self/status"):
        if b.startswith("VmRSS"):
            return int(b.split()[1]) / 1024
    return 0.0


# ------------------------------------------------------------------ 1. KINERJA KOMPUTASI
def komputasi(a):
    """Tiap keadaan robot dijalankan dengan model yang sama seperti di robot (MODE di deteksi_latar.py).
    Latensi = lama YOLO untuk satu kali deteksi (semua model di keadaan itu, termasuk pra & pasca proses).
    CPU = pemakaian seluruh core (0-100 %), RAM = memori program ini."""
    import cv2
    from deteksi_latar import DeteksiLatar, Detektor
    from gerak import Gerak
    from kamera import Kamera
    from motor import MotorDummy
    from pelacak import PelacakTemplate
    latar = DeteksiLatar(Detektor())
    kamera = Kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS)
    gerak = Gerak(MotorDummy())                      # thread gerak 100 Hz ikut jalan seperti di robot, motor diam
    pelacak = PelacakTemplate()
    print(f"Motor tidak bergerak. Tiap keadaan diukur {a.detik:.0f} detik. Jangan buka halaman browser selama ini.\n")
    try:
        for mode, nama in KEADAAN:
            latar.mode, t_lama, pakai_template = mode, 0.0, mode == "kunci"
            ms, mentah, n_frame = [], [], 0
            t0 = time.monotonic()
            mulai, cpu0 = None, None
            while True:
                now = time.monotonic()
                if mulai is None and now - t0 >= 5:                       # 5 detik pertama = pemanasan
                    mulai, cpu0, n_frame, ms, mentah = now, cpu_waktu(), 0, [], []
                if mulai is not None and now - mulai >= a.detik:
                    break
                frame = kamera.read(lebih_baru_dari=t_lama)
                if frame is None:
                    raise RuntimeError("frame kamera tidak datang")
                t_lama = kamera.t
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                n_frame += 1
                h = latar.ambil()
                if h is not None and h["mode"] == mode:
                    if mulai is not None and h["t_frame"] >= mulai:
                        ms.append(sum(h["ms"].values()))
                        mentah.append({"keadaan": mode, "t": round(now - mulai, 3), "latensi_ms": round(ms[-1], 1),
                                       **{f"ms_{k}": round(v, 1) for k, v in h["ms"].items()}})
                    if pakai_template:                                    # robot juga mencocokkan template tiap frame
                        H, W = gray.shape
                        pelacak.mulai(h["gray"], (W / 2 - 20, H / 2 - 20, W / 2 + 20, H / 2 + 20))
                if pakai_template and pelacak.aktif:
                    pelacak.cari(gray)
                latar.kirim(frame, kamera.t)
            lama = time.monotonic() - mulai
            tot, idle = (y - x for x, y in zip(cpu0, cpu_waktu()))
            if len(ms) < 2:
                raise RuntimeError(f"{nama}: YOLO hanya menghasilkan {len(ms)} deteksi, perpanjang dengan --detik")
            b = {"keadaan": mode, "nama": nama, "latensi_ms": round(statistics.mean(ms), 1),
                 "latensi_sd": round(statistics.stdev(ms), 1), "fps_deteksi": round(len(ms) / lama, 2),
                 "fps_kamera": round(n_frame / lama, 1), "cpu_persen": round(100 * (1 - idle / max(tot, 1)), 1),
                 "ram_mb": round(ram_mb(), 1), "n": len(ms), "waktu": waktu_kini()}
            simpan_baris("komputasi.csv", ["keadaan"], b)
            tulis_csv("komputasi_mentah.csv", [x for x in baca_csv("komputasi_mentah.csv") if x["keadaan"] != mode] + mentah)
            print(f"  {nama:18s} latensi {b['latensi_ms']:7.1f} ± {b['latensi_sd']:.1f} ms | {b['fps_deteksi']:5.2f} deteksi/s | "
                  f"CPU {b['cpu_persen']:5.1f} % | RAM {b['ram_mb']:.0f} MB   ({len(ms)} deteksi)", flush=True)
    finally:
        latar.close()
        gerak.close()
        kamera.close()


# ------------------------------------------------------------------ 2. KALIBRASI GERAK
def gerak_ukur(a):
    import gerak as G
    from motor import Motor
    pilihan = [("jelajah", "Maju (menelusuri jalur)", C.SPEED_JELAJAH, 3.0),
               ("keruk", "Maju (mengeruk dan membuang)", C.SPEED_KERUK, 3.0),
               ("putar", "Berputar di tempat", C.SPEED_PUTAR, 2.0)]
    ada = {b["gerak"] for b in baca_csv("gerak.csv")}
    print("Robot di LANTAI, baterai penuh. Baris keruk dan putar di tabel sudah terisi, ulangi hanya kalau perlu.")
    for i, (k, nama, v, _) in enumerate(pilihan, 1):
        print(f"  {i}. {nama}, kecepatan {v}" + ("   [sudah ada]" if k in ada else ""))
    j = input("Pilih nomor (Enter = 1): ").strip() or "1"
    if j not in ("1", "2", "3"):
        raise SystemExit("Pilih 1, 2, atau 3")
    kode, nama, v, detik = pilihan[int(j) - 1]
    satuan = "derajat" if kode == "putar" else "cm"
    motor = Motor()
    g = G.Gerak(motor)
    hasil = []
    try:
        for i in range(1, 4):
            input(f"\n[{i}/3] Tandai posisi awal roda depan. Enter = robot {'berputar' if kode == 'putar' else 'maju'} {detik:.0f} detik ")
            time.sleep(1)
            if kode == "putar":
                g.jalankan({"nama": "ukur putar", "kiri": v, "kanan": -v, "durasi": detik, "v": 0.0, "w": 0.0})
            else:
                g.jalankan(G.maju_waktu(detik, kode))
            while g.sibuk:
                time.sleep(0.02)
            hasil.append(tanya_angka(f"      Hasil pengukuran ({satuan}): "))
    finally:
        g.stop()
        g.close()
        motor.close()
    rata = statistics.mean(hasil)
    laju = rata / detik
    simpan_baris("gerak.csv", ["gerak"], {
        "gerak": kode, "perintah": v, "detik": detik, "hasil": round(rata, 1), "laju": round(laju, 2),
        "ulangan": " ".join(f"{h:g}" for h in hasil), "waktu": waktu_kini()})
    print(f"\n{nama}: rata-rata {rata:.1f} {satuan} dalam {detik:.0f} detik = {laju:.1f} {satuan}/s")
    if kode != "putar":
        k = "JELAJAH_CM_S" if kode == "jelajah" else "KERUK_CM_S"
        if tanya_ya(f"Simpan {k} = {laju:.2f} ke config.py? (sekarang {getattr(C, k)})"):
            from kalibrasi_motor import tulis_config
            tulis_config({k: round(laju, 2)})
            print("config.py diperbarui (cadangan config.py.bak)")


# ------------------------------------------------------------------ 3. KENDALI P DAN PID
class Mata:
    """Membaca error arah target dari gambar saat robot diam."""

    def __init__(self, target, latar, kamera, mode_yolo):
        self.target, self.latar, self.kamera, self.mode = target, latar, kamera, mode_yolo
        self.x = None                                        # letak terakhir: target yang sama diikuti terus

    def lihat(self, t_min, batas_s):
        """Rata-rata 2 deteksi dari frame sesudah t_min -> (error derajat, lebar piksel, waktu frame) atau None."""
        from otak import sudut_x
        self.latar.mode = self.mode
        t_lama, baca = t_min, []
        while len(baca) < 2 and time.monotonic() - t_min < batas_s:
            f = self.kamera.read(lebih_baru_dari=t_lama)
            if f is None:
                raise RuntimeError("frame kamera tidak datang")
            t_lama = self.kamera.t
            self.latar.kirim(f, t_lama)
            h = self.latar.ambil()
            if h is None or h["mode"] != self.mode or h["t_frame"] < t_min or not h[self.target]:
                continue
            b = max(h[self.target]) if self.x is None else \
                min(h[self.target], key=lambda k: abs((k[1] + k[3]) / 2 - self.x))
            x = (b[1] + b[3]) / 2
            baca.append((sudut_x(x, h["W"], h["H"]), b[3] - b[1], h["t_frame"], x))
        if not baca:
            return None
        self.x = baca[-1][3]
        return statistics.mean(b[0] for b in baca), statistics.mean(b[1] for b in baca), baca[-1][2]


def gerak_tunggu(g, *aksi):
    """Jalankan aksi sampai selesai -> waktu paling awal gambar boleh dipakai (robot dan kamera sudah diam)."""
    g.jalankan(*aksi)
    while g.sibuk:
        time.sleep(0.005)
    return time.monotonic() + C.JEDA_KAMERA_S


def aksi_putar(arah, detik):
    """Putar di tempat selama 'detik'. arah > 0 = kanan. w diisi supaya gerak.py tidak memberi sentakan awal."""
    v = C.SPEED_PUTAR * (1 if arah > 0 else -1)
    return {"nama": "putar kecil", "kiri": v, "kanan": -v, "durasi": detik, "v": 0.0, "w": math.copysign(1.0, arah)}


def kalibrasi_putar(mata, g):
    """Ukur dengan kamera: motor menyala berapa detik -> badan berputar berapa derajat. -> [[derajat, detik], ...]"""
    print("  Kalibrasi putaran kecil: robot bergoyang kiri-kanan ±1 menit, jangan disentuh.", flush=True)
    r = mata.lihat(time.monotonic(), 10)
    if r is None:
        return None
    e, titik, mati = r[0], [], 0.0
    for ms in range(20, 321, 20):
        ukur, hilang = [], False
        for _ in range(2):
            arah = 1 if e > 0 else -1                        # selalu menuju tengah gambar, supaya target tidak hilang
            r = mata.lihat(gerak_tunggu(g, aksi_putar(arah, ms / 1000)), 5)
            if r is None:                                    # kebablasan sampai target keluar gambar -> putar balik
                hilang = True
                mata.x = None
                r = mata.lihat(gerak_tunggu(g, aksi_putar(-arah, ms / 1000)), 5)
                if r is None:
                    print("  Target hilang saat kalibrasi.")
                    return None
                e = r[0]
                break
            ukur.append((e - r[0]) * arah)
            e = r[0]
        if hilang:
            break
        d = statistics.mean(ukur)
        print(f"    motor {ms:3d} ms -> {koma(d, 1)}°", flush=True)
        if d < 1.0:
            mati = ms / 1000
            continue
        if not titik or d > titik[-1][0] + 0.3:
            titik.append([round(d, 2), ms / 1000])
        if d >= 14:
            break
    if not titik:
        print("  Robot tidak berputar atau putarannya tidak terukur. Cek baterai, dan pastikan robot di lantai.")
        return None
    return [[0.0, min(mati, titik[0][1])]] + titik


def detik_putar(titik, derajat):
    """Lama motor menyala untuk putaran ini, interpolasi dari hasil kalibrasi_putar."""
    d = abs(derajat)
    for (d0, t0), (d1, t1) in zip(titik, titik[1:]):
        if d <= d1:
            return t0 + (t1 - t0) * (d - d0) / (d1 - d0)
    return titik[-1][1] + (d - titik[-1][0]) / max(float(C.PUTAR_DERAJAT_S), 1.0)


def jalan_dekat(mode, mata, g, titik):
    """Uji P / PID dari jarak ±50 cm, langkah demi langkah:
      robot DIAM -> baca error arah -> P / PID menghitung putaran badan -> putar -> maju sebentar -> DIAM -> baca lagi ...
    Kamera hanya dibaca saat robot diam.
    Pengendali dan Kp/Ki/Kd sama dengan otak.py. Satu langkah dihitung 1 detik, jadi output (derajat/detik) = derajat putaran.
    Selesai kalau target tampak DEKAT_BESAR kali lebih lebar (jarak tinggal kira-kira setengahnya).
    -> (ringkasan, log tiap langkah)"""
    import gerak as G
    from kendali import buat_pengendali
    pid = buat_pengendali(mode)
    mata.x = None
    r = mata.lihat(time.monotonic(), 10)
    if r is None:
        return None, []
    e, lebar0, t0 = r
    print(f"  {'langkah':>7} {'t (s)':>7} {'error (°)':>10} {'putar badan (°)':>16}", flush=True)
    log, semua, alasan, besar, t = [], [e], None, 1.0, 0.0
    try:
        for n in range(DEKAT_LANGKAH_MAKS + 1):
            u = max(-DEKAT_PUTAR_MAKS, min(DEKAT_PUTAR_MAKS, pid.update(e, float(n))))
            if besar >= DEKAT_BESAR:
                alasan = "sampai"
            elif n == DEKAT_LANGKAH_MAKS:
                alasan = "langkah habis"
            if n:
                log.append({"t": round(t, 3), "e_deg": round(e, 3), **{k: round(pid.terakhir[k], 3) for k in ("p", "i", "d", "u", "dt")},
                            "putar_deg": 0.0 if alasan else round(u, 2), "besar": round(besar, 2)})
            print(f"  {n:>7} {koma(t, 1):>7} {koma(e, 1, True):>10} {'selesai' if alasan else koma(u, 1, True):>16}", flush=True)
            if alasan:
                break
            v = KENDALI_SPEED
            putar = [aksi_putar(u, detik_putar(titik, u)), G.diam(0.15)] if abs(u) >= 1 else []
            siap = gerak_tunggu(g, *putar, {"nama": "maju selangkah", "kiri": v, "kanan": v, "durasi": C.JELAJAH_MAJU_S,
                                            "v": G.cm_per_detik(v), "w": 0.0})
            r = mata.lihat(siap, 5)
            if r is None:                                    # terlalu dekat / keluar gambar
                alasan = "sampai" if besar >= 1.4 else f"{mata.target} hilang"
                print(f"  {mata.target} sudah tidak terlihat, robot berhenti.")
                break
            e, t, besar = r[0], r[2] - t0, r[1] / max(lebar0, 1.0)
            semua.append(e)
    finally:
        g.stop()
    if len(semua) < 3:
        return None, []
    return {"rmse_deg": round(math.sqrt(statistics.mean(x * x for x in semua)), 3), "waktu_s": round(t, 2),
            "sampai": int(alasan in ("sampai", "langkah habis")), "alasan": alasan, "e_awal": round(semua[0], 3),
            "e_akhir": round(semua[-1], 3), "n_deteksi": len(semua), "dt_rata": round(t / (len(semua) - 1), 2), "reset": 0}, log


def koma(v, n=2, tanda=False):
    """Angka gaya Indonesia (koma desimal), siap disalin ke laporan."""
    v = round(float(v), n) + 0.0                         # + 0.0: jangan menulis -0,0
    return (f"{v:+.{n}f}" if tanda and v else f"{v:.{n}f}").replace(".", ",")


def rata_sd(v, n=2):
    """(rata-rata, simpangan baku sampel) sebagai teks. '-' kalau datanya belum cukup."""
    return koma(statistics.mean(v), n) if v else "-", koma(statistics.stdev(v), n) if len(v) > 1 else "-"


def deret_error(mode, b):
    """[(t, error)] satu percobaan. Titik pertama = error saat robot masih diam (t = 0)."""
    log = baca_csv(f"kendali_log/{mode}_{int(b['nomor']):02d}.csv")
    return [(0.0, float(b["e_awal"]))] + [(max(0.0, float(x["t"])), float(x["e_deg"])) for x in log]


def tampil_kendali():
    """Cetak semua hasil P dan PID di terminal: tabel laporan, isi paragraf, dan data untuk grafik."""
    data = baca_csv("kendali.csv")
    if not data:
        print("Belum ada data kendali. Jalankan: python ambil_data.py kendali")
        return
    per = {m: {int(b["nomor"]): b for b in data if b["mode"] == m} for m in ("P", "PID")}
    nomor = range(1, max([JUMLAH_UJI_KENDALI, *per["P"], *per["PID"]]) + 1)
    kolom = [("P", "rmse_deg", 2), ("PID", "rmse_deg", 2), ("P", "simpangan_cm", 1), ("PID", "simpangan_cm", 1)]
    garis = "+" + "-" * 16 + ("+" + "-" * 14) * 4 + "+"

    def baris(judul, isi):
        print(f"| {judul:<14} " + "".join(f"| {x:>12} " for x in isi) + "|")

    print("\n" + "=" * len(garis) + "\nTABEL 4.4  HASIL PERCOBAAN KENDALI P DAN PID   (catat ke laporan)\n" + garis)
    baris("Percobaan", ["RMSE P (°)", "RMSE PID (°)", "Simp. P (cm)", "Simp.PID(cm)"])
    print(garis)
    for n in nomor:
        baris(str(n), [koma(per[m][n][k], d) if n in per[m] and per[m][n][k] != "" else "-" for m, k, d in kolom])
    print(garis)
    ringkas = [rata_sd([float(b[k]) for b in per[m].values() if b[k] != ""], d) for m, k, d in kolom]
    baris("Rata-rata", [r[0] for r in ringkas])
    baris("Simpangan baku", [r[1] for r in ringkas])
    print(garis)

    print("\nDATA TAMBAHAN TIAP PERCOBAAN")
    print(f"  {'':8}{'error awal':>11}{'error akhir':>13}{'waktu (s)':>11}{'sampai':>8}{'berhasil':>10}")
    for n in nomor:
        for m in ("P", "PID"):
            if n in per[m]:
                b = per[m][n]
                print(f"  {m + ' ' + str(n):8}{koma(b['e_awal'], 1, True) + '°':>11}{koma(b['e_akhir'], 1, True) + '°':>13}"
                      f"{koma(b['waktu_s'], 1):>11}{'ya' if b['sampai'] == '1' else 'tidak':>8}{'ya' if b['berhasil'] == '1' else 'tidak':>10}")

    print("\nISI PARAGRAF DI BAWAH GAMBAR 4.5   (rata-rata besar error, tanpa tanda + / -)")
    for m in ("P", "PID"):
        if not per[m]:
            continue
        awal, kecil, t_kecil, sisa = [], [], [], []
        for b in per[m].values():
            d = deret_error(m, b)
            t, e = min(d, key=lambda x: abs(x[1]))
            awal.append(abs(d[0][1]))
            kecil.append(abs(e))
            t_kecil.append(t)
            sisa.append(abs(d[-1][1]))
        w = [float(b["waktu_s"]) for b in per[m].values() if b["sampai"] == "1"]
        print(f"  Kendali {m} ({len(per[m])} percobaan)\n"
              f"    error awal          : {rata_sd(awal, 1)[0]}°\n"
              f"    turun menjadi       : {rata_sd(kecil, 1)[0]}° dalam {rata_sd(t_kecil, 1)[0]} detik   (error terkecil dan waktunya)\n"
              f"    sisa error          : {rata_sd(sisa, 1)[0]}°   (saat robot berhenti)\n"
              f"    waktu sampai target : {rata_sd(w, 1)[0]} detik\n"
              f"    berhasil            : {sum(b['berhasil'] == '1' for b in per[m].values())} dari {len(per[m])}"
              f"   (sampai dan simpangan <= {BATAS_BERHASIL_CM} cm)")

    print("\nDATA GRAFIK GAMBAR 4.5   (t detik : error derajat)")
    for n in nomor:
        for m in ("P", "PID"):
            if n in per[m]:
                print(f"  {m} {n} | " + " ".join(f"{t:.2f}:{e:.1f}" for t, e in deret_error(m, per[m][n])))
    b = data[-1]
    print(f"  pengaturan | target {b['target']}, kecepatan {b['kecepatan']}, COCO {'ya' if b['yolo'] == 'dekati' else 'tidak'}, conf {b.get('conf', '-')}, cara {b.get('cara', '-')}, "
          + ", ".join(f"{m} Kp {x['kp']} Ki {x['ki']} Kd {x['kd']}" for m in per for x in list(per[m].values())[-1:]))
    print("=" * len(garis))
    print("Untuk grafik: salin semua teks dari TABEL 4.4 sampai baris 'pengaturan', lalu kirim ke Claude.")
    kurang = [f"{m} {n}" for n in range(1, JUMLAH_UJI_KENDALI + 1) for m in ("P", "PID") if n not in per[m]]
    if kurang:
        print("Belum diambil: " + ", ".join(kurang))
    kosong = [f"{m} {n}" for m in per for n, b in per[m].items() if b["simpangan_cm"] == ""]
    if kosong:
        print("Simpangan belum diisi: " + ", ".join(kosong))


def pantau(judul, target, latar, kamera, layar, mode_yolo):
    """Status target tampil terus di satu baris terminal sampai kamu menekan Enter. -> "ok" | "k" (keluar)"""
    from otak import sudut_x
    print(judul, flush=True)
    latar.mode, t_lama, riwayat = mode_yolo, 0.0, []     # riwayat: 4 deteksi terakhir (None = tidak terlihat)
    t0 = time.monotonic()
    siap, saran = False, "tunggu sebentar, YOLO masih membaca gambar"
    while True:
        f = kamera.read(lebih_baru_dari=t_lama)
        if f is None:
            raise RuntimeError("frame kamera tidak datang")
        t_lama = kamera.t
        latar.kirim(f, t_lama)
        h = latar.ambil()
        if h and h["mode"] == mode_yolo and h["t_frame"] >= t0:
            b = max(h[target]) if h[target] else None
            riwayat = (riwayat + [b and (sudut_x((b[1] + b[3]) / 2, h["W"], h["H"]), b[0])])[-4:]
            if b:
                layar.kotak = (b[1:], f"{target} {b[0]:.2f}", time.monotonic())
            lihat = [r for r in riwayat if r]
            if len(lihat) < min(2, len(riwayat)):
                siap, teks = False, f"[BELUM] {target} TIDAK TERLIHAT -> dekatkan"
                saran = f"{target} tidak terlihat kamera. Dekatkan {target} sedikit demi sedikit sampai muncul tulisan [SIAP]"
            else:
                e, siap = statistics.median(r[0] for r in lihat), True
                teks = f"[SIAP] {target} terlihat | arah {koma(e, 1, True)}° | yakin {koma(lihat[-1][1])} -> tekan Enter"
            lebar = max(30, shutil.get_terminal_size((80, 24)).columns - 3)
            print("\r  " + teks[:lebar].ljust(lebar), end="", flush=True)
        if select.select([sys.stdin], [], [], 0)[0]:
            baris = sys.stdin.readline()
            if not baris:
                raise EOFError
            j = baris.strip().lower()
            if j == "k":
                print()
                return j
            if siap:
                print()
                return "ok"
            print(f"\n  BELUM BISA MULAI: {saran}.", flush=True)


def kendali(a):
    if a.hasil:
        tampil_kendali()
        return
    if a.nomor and not a.mode:
        raise SystemExit("Tulis juga modenya, misalnya: python ambil_data.py kendali --mode PID --nomor 3")
    if a.nomor and a.nomor > JUMLAH_UJI_KENDALI:
        raise SystemExit(f"--nomor untuk kendali 1 sampai {JUMLAH_UJI_KENDALI}")
    mode_yolo = "dekati" if a.coco else "kunci"
    if not a.coco:
        C.COCO_MODEL = None
    C.CONF_MARK = C.CONF_DAUN = a.conf                   # hanya untuk uji ini, config.py tidak berubah
    atur = {"target": a.target, "yolo": mode_yolo, "kecepatan": KENDALI_SPEED, "conf": a.conf,
            "cara": "maju-diam"}
    penguat = {"P": (C.KP_BELOK_P, 0, 0), "PID": (C.KP_BELOK, C.KI_BELOK, C.KD_BELOK)}
    baru = a.baru
    for b in baca_csv("kendali.csv"):
        sama = all(str(b.get(k)) == str(v) for k, v in atur.items()) and "e_akhir" in b and \
            tuple(float(b[k]) for k in ("kp", "ki", "kd")) == tuple(map(float, penguat[b["mode"]]))
        if not sama and not baru:
            if input("Data yang sudah ada diambil dengan cara / pengaturan lain, jadi tidak bisa digabung.\n"
                     "Enter = mulai dari nol (data lama disimpan di folder cadangan), k = keluar: ").strip().lower() == "k":
                return
            baru = True
    if baru and (DATA / "kendali.csv").exists():
        cadangan = DATA / time.strftime("kendali_lama_%Y%m%d_%H%M%S")
        cadangan.mkdir(parents=True)
        for nama in ("kendali.csv", "kendali_log", "putar_kecil.json"):
            if (DATA / nama).exists():
                os.replace(DATA / nama, cadangan / nama)
        print(f"Data lama dipindah ke {cadangan}")
    from deteksi_latar import DeteksiLatar, Detektor
    from gerak import Gerak
    from kamera import Kamera
    from motor import Motor
    print(f"KENDALI P DAN PID | target {a.target} | maju-diam, kecepatan {KENDALI_SPEED} | P: Kp {C.KP_BELOK_P} | "
          f"PID: Kp {C.KP_BELOK}, Ki {C.KI_BELOK}, Kd {C.KD_BELOK}")
    print(f"""
Siapkan di lantai (posisi SAMA untuk semua percobaan, beri tanda lakban):
  - {a.target} ±50 cm di depan kamera, digeser ±10 cm ke samping (arah di terminal kira-kira 10°)
Gerak robot: DIAM dan lihat - putar sedikit - maju {koma(C.JELAJAH_MAJU_S, 1)} detik - DIAM dan lihat lagi ..., sampai ±25-30 cm dari {a.target}.
Simpangan = jarak samping {a.target} ke garis tengah robot setelah berhenti (cm, selalu positif, diukur dengan penggaris).
Berhasil = sampai di dekat target dan simpangan paling banyak {BATAS_BERHASIL_CM} cm.
""")
    latar = DeteksiLatar(Detektor())
    kamera = Kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS)

    class GerakHalus(Gerak):                             # 250 Hz: putaran kecil butuh ketelitian beberapa milidetik
        def _loop(self, dt=0.004):
            super()._loop(dt)
    motor = Motor()
    g = GerakHalus(motor)
    layar = Tampilan(kamera, a.stream)
    mata = Mata(a.target, latar, kamera, mode_yolo)
    titik = baca_json("putar_kecil.json", None)
    try:
        while not titik:
            if pantau(f"KALIBRASI: letakkan {a.target} ±50 cm LURUS di depan robot, robot di lantai. Enter = mulai, k = keluar",
                      a.target, latar, kamera, layar, mode_yolo) == "k":
                return
            mata.x = None
            titik = kalibrasi_putar(mata, g)
            if titik:
                tulis_json("putar_kecil.json", titik)
                print(f"  Kalibrasi selesai.\n\nSekarang geser {a.target} ±10 cm ke samping, lalu beri tanda lakban.\n")
        while True:
            data = baca_csv("kendali.csv")
            ada = {m: {int(b["nomor"]) for b in data if b["mode"] == m} for m in ("P", "PID")}
            if a.nomor:
                mode, no = a.mode, a.nomor
            else:
                kurang = [(n, m) for n in range(1, JUMLAH_UJI_KENDALI + 1) for m in (("P", "PID") if n % 2 else ("PID", "P"))
                          if n not in ada[m] and a.mode in (None, m)]
                if not kurang:
                    print("Semua percobaan kendali sudah lengkap.")
                    break
                no, mode = kurang[0]                     # P dan PID bergantian: baterai melemah dirasakan keduanya
            layar.status(f"{mode} percobaan {no}")
            if pantau(f"[{mode} {no}/{JUMLAH_UJI_KENDALI}] Kembalikan robot ke tanda awal. Enter = mulai, k = keluar",
                      a.target, latar, kamera, layar, mode_yolo) == "k":
                break
            time.sleep(1)
            try:
                r, log = jalan_dekat(mode, mata, g, titik)
            except KeyboardInterrupt:
                g.stop()
                print("\n  Dihentikan, percobaan ini tidak disimpan.")
                continue
            if r is None:
                print(f"  {a.target} terlalu cepat hilang dari kamera. Percobaan tidak disimpan, ulangi.\n")
                continue
            print(f"  {r['alasan']} | RMSE {koma(r['rmse_deg'])}° | {koma(r['waktu_s'], 1)} s | error {koma(r['e_awal'], 1, True)}° -> "
                  f"{koma(r['e_akhir'], 1, True)}° | {r['n_deteksi']}x lihat")
            s = tanya_angka(f"  Simpangan akhir {a.target} dalam cm (Enter = tidak bisa diukur): ", True)
            if input("  Enter = simpan, u = ulangi (hanya kalau salah pasang / terganggu): ").strip().lower() == "u":
                continue
            r.update(simpangan_cm="" if s is None else s,
                     berhasil=int(bool(r["sampai"]) and s is not None and s <= BATAS_BERHASIL_CM))
            (DATA / "kendali_log").mkdir(parents=True, exist_ok=True)
            tulis_csv(f"kendali_log/{mode}_{no:02d}.csv", log)
            kp, ki, kd = penguat[mode]
            simpan_baris("kendali.csv", ["mode", "nomor"], {
                "mode": mode, "nomor": no, **r, **atur, "kp": kp, "ki": ki, "kd": kd,
                "batas_cm": BATAS_BERHASIL_CM, "waktu": waktu_kini()})
            print(f"  Tersimpan: {'BERHASIL' if r['berhasil'] else 'GAGAL'}\n")
            if a.nomor:
                break
    finally:
        g.stop()
        layar.close()
        g.close()
        motor.close()
        latar.close()
        kamera.close()
        tampil_kendali()


# ------------------------------------------------------------------ 3b. ANALISIS STATISTIK (tanpa scipy)
ALFA = 0.05


def uji_shapiro(x):
    """Nilai p uji kenormalan Shapiro-Wilk (Royston 1995), 3 sampai 11 data. Semua data sama -> 0 (dianggap tidak normal)."""
    x, n, nd = sorted(x), len(x), statistics.NormalDist()
    rata = statistics.mean(x)
    ss = sum((v - rata) ** 2 for v in x)
    if ss < 1e-12:
        return 0.0
    if n == 3:
        a = [-math.sqrt(0.5), 0.0, math.sqrt(0.5)]
    else:
        m = [nd.inv_cdf((i - 0.375) / (n + 0.25)) for i in range(1, n + 1)]
        mm, u = sum(v * v for v in m), 1 / math.sqrt(n)

        def poli(c, v):
            return sum(k * v ** i for i, k in enumerate(c))
        an = poli([m[-1] / math.sqrt(mm), 0.221157, -0.147981, -2.071190, 4.434685, -2.706056], u)
        if n > 5:
            an1 = poli([m[-2] / math.sqrt(mm), 0.042981, -0.293762, -1.752461, 5.682633, -3.582633], u)
            phi = (mm - 2 * m[-1] ** 2 - 2 * m[-2] ** 2) / (1 - 2 * an ** 2 - 2 * an1 ** 2)
            a = [-an, -an1] + [v / math.sqrt(phi) for v in m[2:-2]] + [an1, an]
        else:
            phi = (mm - 2 * m[-1] ** 2) / (1 - 2 * an ** 2)
            a = [-an] + [v / math.sqrt(phi) for v in m[1:-1]] + [an]
    w = min(1.0, sum(k * v for k, v in zip(a, x)) ** 2 / ss)
    if n == 3:
        return max(0.0, 6 / math.pi * (math.asin(math.sqrt(w)) - math.asin(math.sqrt(0.75))))
    if w >= 1.0:
        return 1.0
    g = -2.273 + 0.459 * n
    if math.log(1 - w) >= g:
        return 0.0
    y = -math.log(g - math.log(1 - w))
    mu = 0.5440 - 0.39978 * n + 0.025054 * n ** 2 - 0.0006714 * n ** 3
    sd = math.exp(1.3822 - 0.77857 * n + 0.062767 * n ** 2 - 0.0020322 * n ** 3)
    return 1 - nd.cdf((y - mu) / sd)


def uji_welch(a, b):
    """(t, derajat bebas, p dua sisi) uji t Welch, Persamaan (4.1)."""
    va, vb = statistics.variance(a) / len(a), statistics.variance(b) / len(b)
    t = (statistics.mean(a) - statistics.mean(b)) / math.sqrt(va + vb)
    db = (va + vb) ** 2 / (va ** 2 / (len(a) - 1) + vb ** 2 / (len(b) - 1))
    # p = luas dua ekor distribusi t; dengan x = tan(q).akar(db) integralnya terbatas, dihitung dengan aturan Simpson
    q0, n = math.atan(abs(t) / math.sqrt(db)), 2000
    h = (math.pi / 2 - q0) / n
    f = [max(0.0, math.cos(q0 + i * h)) ** (db - 1) for i in range(n + 1)]
    luas = h / 3 * (f[0] + f[-1] + 4 * sum(f[1:-1:2]) + 2 * sum(f[2:-1:2]))
    return t, db, min(1.0, 2 * luas * math.exp(math.lgamma((db + 1) / 2) - math.lgamma(db / 2)) / math.sqrt(math.pi))


def uji_mann_whitney(a, b):
    """(U, p dua sisi) Mann-Whitney eksak: semua kemungkinan pembagian data dihitung, jadi tepat walau ada nilai kembar."""
    semua = list(a) + list(b)
    rang = [sum(v < x for v in semua) + (sum(v == x for v in semua) + 1) / 2 for x in semua]
    tengah = len(a) * (len(semua) + 1) / 2
    nyata = abs(sum(rang[:len(a)]) - tengah)
    kasus = [abs(sum(c) - tengah) >= nyata - 1e-9 for c in itertools.combinations(rang, len(a))]
    return sum(rang[:len(a)]) - len(a) * (len(a) + 1) / 2, sum(kasus) / len(kasus)


def uji_fisher(ya1, n1, ya2, n2):
    """Nilai p dua sisi uji eksak Fisher untuk jumlah berhasil ya1 dari n1 dan ya2 dari n2."""
    k, n = ya1 + ya2, n1 + n2
    pel = {i: math.comb(n1, i) * math.comb(n2, k - i) / math.comb(n, k) for i in range(max(0, k - n2), min(k, n1) + 1)}
    return min(1.0, sum(p for p in pel.values() if p <= pel[ya1] * (1 + 1e-7)))


def statistik(a):
    data = baca_csv("kendali.csv")
    per = {m: sorted((b for b in data if b["mode"] == m), key=lambda b: int(b["nomor"])) for m in ("P", "PID")}
    if min(len(per["P"]), len(per["PID"])) < 3:
        raise SystemExit(f"Data belum cukup (P {len(per['P'])}, PID {len(per['PID'])}, minimal 3). "
                         "Ambil dulu: python ambil_data.py kendali")
    for m in per:                                        # simpangan yang tadi dilewati, ditanya di sini lalu disimpan
        for b in per[m]:
            if b["simpangan_cm"] == "":
                v = tanya_angka(f"Simpangan {m} {b['nomor']} belum diisi. Ketik dalam cm (Enter = memang tidak diukur): ", True)
                if v is not None:
                    b["simpangan_cm"] = str(v)
                    b["berhasil"] = str(int(b["sampai"] == "1" and v <= float(b["batas_cm"])))
                    simpan_baris("kendali.csv", ["mode", "nomor"], b)
    nilai_p = lambda p: "< 0,001" if p < 0.001 else koma(p, 3)
    putusan = lambda p: "signifikan" if p < ALFA else "tidak signifikan"
    baris, rinci, hasil = [], [], {}
    for judul, k, sampai, d in (("RMSE (°)", "rmse_deg", False, 2), ("Simpangan akhir (cm)", "simpangan_cm", False, 1),
                                ("Waktu penyelesaian (s)", "waktu_s", True, 1)):
        x, y = ([float(b[k]) for b in per[m] if b[k] != "" and (not sampai or b["sampai"] == "1")] for m in ("P", "PID"))
        rx, ry = (koma(statistics.mean(v), d) if v else "-" for v in (x, y))
        if min(len(x), len(y)) < 3:
            baris.append([judul, rx, ry, "-", "-", "data kurang"])
            continue
        px, py = uji_shapiro(x), uji_shapiro(y)
        rinci.append(f"  {judul:23} Shapiro-Wilk P p = {nilai_p(px)} (n={len(x)}), PID p = {nilai_p(py)} (n={len(y)}) -> "
                     + ("normal" if min(px, py) >= ALFA else "tidak normal"))
        if min(px, py) >= ALFA:
            t, db, p = uji_welch(x, y)
            uji = "Welch"
            rinci.append(f"  {'':23} t = {koma(t, 3)}, derajat bebas = {koma(db, 2)}")
        else:
            u, p = uji_mann_whitney(x, y)
            uji = "Mann-Whitney"
            rinci.append(f"  {'':23} U = {koma(u, 1)}")
        hasil[k] = (statistics.mean(x), statistics.mean(y), p)
        baris.append([judul, rx, ry, uji, nilai_p(p), putusan(p)])
    n = {m: (sum(b["berhasil"] == "1" for b in per[m]), len(per[m])) for m in per}
    p = uji_fisher(*n["P"], *n["PID"])
    baris.append(["Tingkat keberhasilan (%)", *(koma(100 * i / j, 0) for i, j in n.values()), "Fisher", nilai_p(p), putusan(p)])
    lebar = [24, 7, 7, 13, 8, 17]
    garis = "+" + "+".join("-" * (w + 2) for w in lebar) + "+"
    print("\nTABEL 4.5  HASIL ANALISIS STATISTIK KENDALI P DAN PID   (catat ke laporan)\n" + garis)
    for i, b in enumerate([["Metrik", "P", "PID", "Uji", "Nilai p", "Kesimpulan"]] + baris):
        print("| " + " | ".join(f"{v:<{w}}" for v, w in zip(b, lebar)) + " |" + ("\n" + garis if i == 0 else ""))
    print(garis + "\n\nRINCIAN UJI   (normal kalau kedua p >= 0,05)")
    print("\n".join(rinci))
    print(f"  Berhasil: P {n['P'][0]} dari {n['P'][1]}, PID {n['PID'][0]} dari {n['PID'][1]}. "
          "Waktu hanya dari percobaan yang sampai di target.")
    rp, rpid, p = hasil["rmse_deg"]
    ubah = 100 * (rpid - rp) / rp
    print(f"\nISI PARAGRAF DI BAWAH TABEL 4.5\n  nilai p RMSE       : {nilai_p(p)}\n  perbedaan RMSE     : {putusan(p)}\n"
          f"  perubahan RMSE     : {'turun' if ubah < 0 else 'naik'} {koma(abs(ubah), 1)}% terhadap P\n"
          f"  I dan D memperbaiki: {'terbukti' if p < ALFA and ubah < 0 else 'belum terbukti'}")
    kp = {m: {b["kp"] for b in per[m]} for m in per}
    if {float(v) for v in kp["P"]} != {float(v) for v in kp["PID"]}:
        print(f"  CATATAN: Kp P ({', '.join(kp['P'])}) dan Kp PID ({', '.join(kp['PID'])}) berbeda, "
              "jadi selisihnya bukan hanya karena I dan D.")


# ------------------------------------------------------------------ 4. KETAHANAN (ROBUSTNESS)
def pemakai_kamera():
    """Program lain yang sedang memegang webcam: ['PID 123: python main.py', ...]"""
    hasil = []
    for p in Path("/proc").glob("[0-9]*"):
        try:
            if int(p.name) != os.getpid() and any(os.readlink(x).startswith("/dev/video") for x in (p / "fd").iterdir()):
                hasil.append(f"PID {p.name}: " + (p / "cmdline").read_text().replace("\0", " ").strip())
        except OSError:                                  # program sudah selesai, atau milik root
            pass
    return hasil


def buka_kamera(w, h):
    """Webcam kadang belum siap dibuka lagi sesaat setelah ditutup -> dicoba berulang.
    None = tetap gagal dan kamu memilih melewati."""
    from kamera import Kamera
    while True:
        for coba in range(5):
            try:
                return Kamera(C.CAMERA_INDEX, w, h, C.CAMERA_FPS)
            except RuntimeError:
                print(f"  Kamera belum bisa dibuka, dicoba lagi ({coba + 1}/5) ...", flush=True)
                time.sleep(3)
        print("  KAMERA TETAP TIDAK BISA DIBUKA.")
        for x in pemakai_kamera():
            print(f"    Sedang dipakai program lain -> {x}")
        print("    1) Di terminal lain: sudo systemctl stop robot\n    2) Cabut kabel USB kamera, tunggu 5 detik, pasang lagi")
        if input("  Enter = coba lagi, l = lewati: ").strip().lower() == "l":
            return None


def tutup_kamera(kamera):
    with kamera.lock:                                    # jangan ditutup saat kamera sedang mengambil gambar
        kamera.jalan = False
        kamera.close()


def tanya_jumlah(teks, maks, bawaan):
    """Bilangan bulat 0..maks. Enter = bawaan (None = harus diisi)."""
    while True:
        j = input(teks).strip()
        if not j and bawaan is not None:
            return bawaan
        if j.isdigit() and int(j) <= maks:
            return int(j)
        print(f"    tulis angka 0 sampai {maks}")


def info_kondisi(kode):
    """Keterangan yang hanya kamu yang tahu (lux, jenis gangguan). Ditanya sekali, lalu disimpan."""
    info = baca_json("ketahanan_info.json", {})
    if kode in ("acuan", "redup") and kode not in info:
        info[kode] = tanya_angka(f"  Berapa lux cahaya {'terang' if kode == 'acuan' else 'redup'}? Ukur di dekat daun dengan "
                                 "aplikasi lux meter di HP (Enter = belum diukur): ", True)
        if info[kode] is None:
            del info[kode]
    elif kode == "gangguan" and kode not in info:
        while not (j := input("  Jenis gangguan (misalnya: angin dari kipas): ").strip()):
            pass
        info[kode] = j
    tulis_json("ketahanan_info.json", info)


def jalan_daun(latar, kamera, g, servo, kumpulkan):
    """Kunci daun (robot diam) -> putar badan kalau perlu -> menyerok, memakai otak.py yang asli, lalu berhenti.
    -> (urutan selesai?, keterangan, foto saat bergerak)"""
    import cv2
    from jalur import Jalur
    from otak import Otak
    from pelacak import PelacakTemplate
    jalur = Jalur()
    g.set_pose(*jalur.awal, jalur.arah)
    g.jeda()                                             # Otak selalu mulai dengan berjalan di jalur -> ditahan
    otak = Otak(g, servo, jalur, latar, PelacakTemplate())
    otak._mulai_kembali = otak._mulai_hindar = lambda: None        # di percobaan ini urutan berhenti di sini
    g.stop()
    otak._masuk("KUNCI", target="daun")
    g.lanjut()
    foto, t_lama, t0, t_maju = [], 0.0, time.monotonic(), None
    batas = FOTO_GERAK_CM / max(float(C.KERUK_CM_S), 1.0)          # lama menempuh FOTO_GERAK_CM
    try:
        while otak.state in ("KUNCI", "KERUK"):
            frame = kamera.read(lebih_baru_dari=t_lama)
            if frame is None:
                raise RuntimeError("frame kamera tidak datang")
            t_lama = kamera.t
            if kumpulkan and otak.state == "KERUK" and g.nama_aksi.startswith("maju") and g.bergerak_pada(t_lama):
                t_maju = t_maju or t_lama
                if t_lama - t_maju <= batas:
                    foto.append(frame.copy())
            otak.update(latar.ambil(), cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), t_lama)
            if not (kumpulkan and otak.state == "KERUK"):    # saat menyerok YOLO istirahat, supaya fotonya lebih rapat
                latar.kirim(frame, t_lama)
            if time.monotonic() - t0 > 60:
                return False, "lebih dari 60 detik", []
    finally:
        g.stop()
        g.syarat_langkah = None
    ket = otak.peristiwa[-1][1].split("] ", 1)[-1].split("   (x ")[0].split(" -> ")[0] if otak.peristiwa else ""
    if len(foto) > FOTO_PER_UJI:                         # diambil merata sepanjang gerakan
        foto = [foto[round(i * (len(foto) - 1) / (FOTO_PER_UJI - 1))] for i in range(FOTO_PER_UJI)]
    return otak.total_keruk > 0, ket, foto


def periksa_foto(kode, no, jenis, foto, det, layar):
    """YOLO memeriksa tiap foto, hasilnya tampil di browser, lalu kamu menyatakan mana yang benar.
    Di tempat uji hanya ada SATU daun. -> dict tp, fp, fn"""
    import cv2
    import numpy as np
    FOTO.mkdir(parents=True, exist_ok=True)
    for f in FOTO.glob(f"{kode}_{no:02d}_{jenis}_*.jpg"):          # sisa percobaan yang diulang
        f.unlink()
    lembar, total = np.full((3 * 270, 2 * 320, 3), 40, np.uint8), 0
    for i, f in enumerate(foto):
        cv2.imwrite(str(FOTO / f"{kode}_{no:02d}_{jenis}_{i + 1}.jpg"), f, [cv2.IMWRITE_JPEG_QUALITY, 95])
        kotak = det(f, "kunci")["daun"]
        total += len(kotak)
        sk = 320 / f.shape[1]
        g = cv2.resize(f, (320, round(f.shape[0] * sk)))[:240]
        for q, x1, y1, x2, y2 in kotak:
            cv2.rectangle(g, (int(x1 * sk), int(y1 * sk)), (int(x2 * sk), int(y2 * sk)), (40, 200, 40), 2)
            cv2.putText(g, f"{q:.2f}", (int(x1 * sk), max(12, int(y1 * sk) - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (40, 200, 40), 1, cv2.LINE_AA)
        y, x = 270 * (i // 2), 320 * (i % 2)
        lembar[y + 28:y + 28 + g.shape[0], x:x + 320] = g
        cv2.putText(lembar, f"foto {i + 1}: {len(kotak)} kotak", (x + 6, y + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1, cv2.LINE_AA)
    n = len(foto)
    layar.beku = lembar
    nama = "diam" if jenis == "diam" else "bergerak"
    print(f"  Foto {nama}: YOLO menemukan {total} kotak daun di {n} foto. Lihat fotonya di browser.")
    ada = n
    if jenis != "diam":
        ada = tanya_jumlah(f"    Di berapa foto daunnya terlihat olehmu? (0-{n}, Enter = {n}): ", n, n)
    maks = min(total, ada)
    tp = 0
    if maks:
        tp = tanya_jumlah(f"    Berapa kotak yang benar-benar di daun? (0-{maks}, Enter = {maks}): ", maks, maks)
    layar.beku = None
    return {"tp": tp, "fp": total - tp, "fn": ada - tp}


def hitung_ketahanan():
    """{kode: baris percobaan}"""
    d = baca_csv("ketahanan.csv")
    return {k: [b for b in d if b.get("kode") == k] for k in KONDISI}


def tampil_ketahanan():
    """Cetak Tabel 4.6, isi paragraf, dan data untuk diagram batang."""
    from motor import ke_duty
    per, info = hitung_ketahanan(), baca_json("ketahanan_info.json", {})
    if not any(per.values()):
        print("Belum ada data ketahanan. Jalankan: python ambil_data.py ketahanan")
        return

    def lux(k):
        return f"{info[k]:g} lux" if k in info else "... lux"

    def pwm(v):
        return f"PWM {100 * ke_duty(v):.0f}%"
    isi = [("Pencahayaan", f"Terang ({lux('acuan')})", "acuan", "diam"), ("", f"Redup ({lux('redup')})", "redup", "diam"),
           ("Jarak target", f"{JARAK_ACUAN} cm", "acuan", "diam"), ("", "50 cm", "jarak50", "diam"), ("", "1 m", "jarak100", "diam"), ("", "2 m", "jarak200", "diam"),
           *(("Resolusi kamera" if not i else "", f"{w} x {h}", k, "diam")
             for i, ((w, h), k) in enumerate(zip(RESOLUSI, ("acuan", "res2", "res3")))),
           ("Gangguan", str(info.get("gangguan", "...")), "gangguan", "diam"),
           ("Kecepatan", pwm(KECEPATAN["lambat"]) + " (rendah)", "lambat", "gerak"),
           ("", pwm(C.SPEED_KERUK) + " (sedang)", "acuan", "gerak"), ("", pwm(KECEPATAN["cepat"]) + " (tinggi)", "cepat", "gerak")]
    lebar = [15, 26, 9, 6, 8]
    garis = "+" + "+".join("-" * (w + 2) for w in lebar) + "+"
    print("\nTABEL 4.6  HASIL PENGUJIAN KETAHANAN SISTEM   (catat ke laporan)\n" + garis)
    print("| " + " | ".join(f"{v:<{w}}" for v, w in zip(["Faktor", "Variasi", "Precision", "Recall", "Berhasil"], lebar)) + " |\n" + garis)
    data, recall = [], {}
    for faktor, nama, k, jenis in isi:
        tp, fp, fn = (sum(int(b[f"{x}_{jenis}"]) for b in per[k] if b.get(f"{x}_{jenis}", "") != "") for x in ("tp", "fp", "fn"))
        pr, re = (tp / (tp + fp) if tp + fp else None), (tp / (tp + fn) if tp + fn else None)
        jalan = [b for b in per[k] if b["berhasil"] != ""]
        ok = f"{sum(b['berhasil'] == '1' for b in jalan)}/{len(jalan)}" if jalan else "-"
        recall[k, jenis] = re
        nilai = ["-" if v is None else koma(v, 2) for v in (pr, re)] + [ok]
        print("| " + " | ".join(f"{v[:w]:<{w}}" for v, w in zip([faktor, nama] + nilai, lebar)) + " |")
        data.append(f"  {nama} | {' | '.join(nilai)} | TP {tp} FP {fp} FN {fn}")
    print(garis)
    print(f"  Terang, {JARAK_ACUAN} cm, dan resolusi pertama memakai percobaan yang sama (kondisi acuan). PWM sedang = foto bergerak acuan.\n"
          "  '-' di Precision = YOLO tidak menemukan kotak sama sekali.")
    print("\nISI PARAGRAF DI BAWAH GAMBAR 4.6")
    r = ["-" if recall[k, "diam"] is None else koma(recall[k, "diam"], 2) for k in ("acuan", "redup", "gangguan")]
    print(f"  recall terang -> redup : {r[0]} menjadi {r[1]}\n  gangguan               : {info.get('gangguan', '-')} (recall {r[2]})\n"
          f"  dampak yang diamati    : {info.get('dampak', '-')}")
    print("\nDATA DIAGRAM BATANG GAMBAR 4.6   (variasi | precision | recall | berhasil | jumlah kotak)")
    print("\n".join(data))
    print("  keterangan gagal: " + ("; ".join(f"{k} {b['nomor']}: {b['keterangan']}" for k in per for b in per[k]
                                             if b["berhasil"] == "0") or "tidak ada"))
    print("=" * len(garis) + "\nUntuk diagram batang: salin semua teks dari TABEL 4.6 sampai sini, lalu kirim ke Claude.")
    kurang = [f"{k} {len(per[k])}/{JUMLAH_UJI}" for k in KONDISI if len(per[k]) < JUMLAH_UJI]
    if kurang:
        print("Belum lengkap: " + ", ".join(kurang))


def pindah_data_lama():
    """Data pertama diambil dengan acuan 50 cm. Baris acuan menjadi baris 'Jarak 50 cm'; lambat / cepat harus diulang di
    jarak acuan yang baru. Salinan data lama tetap disimpan."""
    lama = baca_csv("ketahanan.csv")
    if not lama or "tp_diam" not in lama[0] or all(b.get("jarak") for b in lama):
        return
    shutil.copy(DATA / "ketahanan.csv", DATA / time.strftime("ketahanan_50cm_%Y%m%d_%H%M%S.csv"))
    baru = []
    for b in lama:
        if b.get("jarak") or b["kode"] not in ("acuan", "lambat", "cepat"):
            baru.append({**b, "jarak": b.get("jarak") or "-"})
        elif b["kode"] == "acuan":
            baru.append({**b, "kode": "jarak50", "jarak": 50, "tp_gerak": "", "fp_gerak": "", "fn_gerak": ""})
            for f in FOTO.glob(f"acuan_{int(b['nomor']):02d}_diam_*.jpg"):
                f.rename(f.with_name(f.name.replace("acuan", "jarak50")))
    tulis_csv("ketahanan.csv", baru)
    print(f"Data acuan yang lama (50 cm) dipakai untuk baris 'Jarak 50 cm'. Acuan sekarang {JARAK_ACUAN} cm.\n"
          "Kecepatan rendah dan tinggi diulang, supaya jaraknya sama dengan acuan.")


def ketahanan(a):
    if a.hasil:
        tampil_ketahanan()
        return
    if a.kode and a.kode not in KONDISI:
        raise SystemExit(f"Kondisi tidak dikenal: {a.kode}. Pilihan: {', '.join(KONDISI)}")
    if a.nomor and not a.kode:
        raise SystemExit("Tulis juga kondisinya, misalnya: python ambil_data.py ketahanan redup --nomor 3")
    lama = baca_csv("ketahanan.csv")
    if lama and (a.baru or "tp_diam" not in lama[0]):
        cadangan = DATA / time.strftime("ketahanan_lama_%Y%m%d_%H%M%S")
        cadangan.mkdir(parents=True)
        for nama in ("ketahanan.csv", "ketahanan_info.json", "ketahanan_foto.json", "ketahanan_foto"):
            if (DATA / nama).exists():
                os.replace(DATA / nama, cadangan / nama)
        print(f"Data lama dipindah ke {cadangan}")
    pindah_data_lama()
    from deteksi_latar import DeteksiLatar, Detektor
    from gerak import Gerak, cm_per_detik
    from motor import Motor
    from servo import PanTilt
    C.COCO_MODEL = None                                  # hanya daun yang diuji
    jarak = C.KERUK_S * C.KERUK_CM_S                     # jarak menyerok dibuat sama untuk semua kecepatan
    laju = {k: cm_per_detik(v) for k, v in KECEPATAN.items()}
    laju["sedang"], sedang = C.KERUK_CM_S, C.SPEED_KERUK
    asli = (C.FRAME_W, C.FRAME_H)
    det = Detektor()
    latar = DeteksiLatar(det)
    per = hitung_ketahanan()                             # langsung dibuka di resolusi yang dibutuhkan pertama kali
    awal = a.kode or next((k for k in KONDISI if len(per[k]) < JUMLAH_UJI), "acuan")
    C.FRAME_W, C.FRAME_H = RESOLUSI[{"res2": 1, "res3": 2}.get(awal, 0)]
    kamera = buka_kamera(C.FRAME_W, C.FRAME_H)
    if kamera is None:
        raise SystemExit("Kamera belum bisa dipakai. Data yang sudah tersimpan aman.")
    motor = Motor()
    g = Gerak(motor)
    servo = PanTilt()
    layar = Tampilan(kamera, a.stream)
    print(f"""
KETAHANAN: {len(KONDISI)} kondisi x {JUMLAH_UJI} percobaan. Boleh berhenti kapan saja, nanti dilanjutkan dari yang belum ada.
  - Letakkan SATU daun saja. Pastikan daun terlihat OLEHMU di gambar browser, walaupun YOLO belum tentu menemukannya.
  - Beri tanda lakban untuk posisi robot, {JARAK_ACUAN} cm, 50 cm, 1 m, dan 2 m. Tiap percobaan putar atau ganti daunnya, jaraknya tetap.
  - Jangan cari posisi yang 'terdeteksi'. Tidak terdeteksi juga data.
  - Robot diam saat mendeteksi, lalu maju menyerok ±{jarak:.0f} cm. Kosongkan lantai di depannya.""")
    lewati = set()
    try:
        while True:
            per = hitung_ketahanan()
            kode = a.kode or next((k for k in KONDISI if k not in lewati and len(per[k]) < JUMLAH_UJI), None)
            if kode is None:
                print("\nSemua kondisi sudah selesai." if not lewati else "\nSelesai. Kondisi yang dilewati belum diambil.")
                break
            nama, siapkan, foto_diam, jalan, foto_gerak = KONDISI[kode]
            print(f"\n=== {nama.upper()} ({list(KONDISI).index(kode) + 1} dari {len(KONDISI)}) ===\n  Siapkan: {siapkan}")
            info_kondisi(kode)
            # ---- pengaturan kondisi ini
            C.SPEED_KERUK = KECEPATAN.get(kode, sedang)
            C.KERUK_CM_S = laju[kode if kode in KECEPATAN else "sedang"]
            C.KERUK_S = jarak / max(C.KERUK_CM_S, 1.0)
            w, h = RESOLUSI[{"res2": 1, "res3": 2}.get(kode, 0)]
            if (w, h) != (C.FRAME_W, C.FRAME_H):
                layar.beku = kamera.read()                       # tampilan tidak membaca kamera selama diganti
                time.sleep(0.8)
                tutup_kamera(kamera)
                time.sleep(2)
                print(f"  Mengganti resolusi kamera ke {w} x {h} ...", flush=True)
                baru = buka_kamera(w, h)
                if baru is None:                                 # kembali ke resolusi awal untuk kondisi lain
                    lewati.update(("res2", "res3"))
                    w, h = RESOLUSI[0]
                    baru = buka_kamera(w, h)
                    if baru is None:
                        raise SystemExit("Kamera belum bisa dipakai. Data yang sudah tersimpan aman.")
                C.FRAME_W, C.FRAME_H = w, h
                kamera = layar.kamera = baru
                layar.beku = None
                if kode in lewati:
                    if a.kode:
                        break
                    continue
            f = kamera.read()
            if f is None or (f.shape[1], f.shape[0]) != (w, h):
                print(f"  Kamera tidak bisa {w} x {h} (yang keluar: {'tidak ada' if f is None else f'{f.shape[1]} x {f.shape[0]}'}). "
                      "Kondisi ini dilewati. Ganti RESOLUSI di ambil_data.py.")
                if a.kode:
                    break
                lewati.add(kode)
                continue
            keluar = False
            while not keluar:
                ada = {int(b["nomor"]) for b in hitung_ketahanan()[kode]}
                sisa = [a.nomor] if a.nomor else [n for n in range(1, JUMLAH_UJI + 1) if n not in ada]
                if not sisa:
                    break
                no = sisa[0]
                layar.status(f"{nama} percobaan {no}")
                j = input(f"\n[{nama} {no}/{JUMLAH_UJI}] Letakkan robot dan daun. Enter = mulai, l = lewati kondisi ini, k = keluar: ").strip().lower()
                if j in ("k", "l"):
                    lewati.add(kode)
                    keluar = True
                    continue
                time.sleep(1)
                diam, gerak, ok, alasan = [], [], None, ""
                try:
                    if foto_diam:
                        for _ in range(FOTO_PER_UJI):
                            f = kamera.read(lebih_baru_dari=time.monotonic())
                            if f is None:
                                raise RuntimeError("frame kamera tidak datang")
                            diam.append(f.copy())
                            time.sleep(0.3)
                    if jalan:
                        ok, alasan, gerak = jalan_daun(latar, kamera, g, servo, foto_gerak)
                except KeyboardInterrupt:
                    g.stop()
                    print("\n  Dihentikan, percobaan ini tidak disimpan.")
                    continue
                berhasil = ""
                if jalan:
                    print(f"  Robot: {'selesai menyerok' if ok else 'TIDAK menyerok (' + alasan + ')'}")
                    berhasil = int(tanya_ya("  Daunnya benar-benar terserok?")) if ok else 0
                    if ok and not berhasil:
                        alasan = "daun tidak terserok"
                while latar.sibuk:                       # model dipakai bergantian dengan thread deteksi
                    time.sleep(0.05)
                b = {"kode": kode, "nomor": no, "jarak": {"jarak50": 50, "jarak100": 100, "jarak200": 200}.get(kode, JARAK_ACUAN),
                     "berhasil": berhasil, "keterangan": "" if berhasil == 1 else alasan}
                for jenis, foto in (("diam", diam), ("gerak", gerak)):
                    r = periksa_foto(kode, no, jenis, foto, det, layar) if foto else {"tp": "", "fp": "", "fn": ""}
                    b.update({f"{x}_{jenis}": v for x, v in r.items()})
                if foto_gerak and not gerak:
                    print("  Robot tidak maju, jadi tidak ada foto bergerak di percobaan ini.")
                if input("  Enter = simpan, u = ulangi (hanya kalau salah pasang / terganggu): ").strip().lower() == "u":
                    continue
                simpan_baris("ketahanan.csv", ["kode", "nomor"], {**b, "waktu": waktu_kini()})
                print("  Tersimpan." + ("" if berhasil == "" else " BERHASIL" if berhasil else " GAGAL"))
                if a.nomor:
                    keluar = True
            info = baca_json("ketahanan_info.json", {})
            if kode == "gangguan" and "dampak" not in info and len(hitung_ketahanan()[kode]) >= JUMLAH_UJI:
                dampak = input("\n  Dampak gangguan yang kamu lihat (misalnya: daun bergeser sehingga serokan meleset): ").strip()
                if dampak:
                    tulis_json("ketahanan_info.json", {**info, "dampak": dampak})
            if a.kode or (keluar and j == "k"):
                break
    finally:
        g.stop()
        layar.close()
        g.close()
        motor.close()
        latar.close()
        servo.close()
        kamera.close()
        (C.FRAME_W, C.FRAME_H), C.SPEED_KERUK = asli, sedang
        tampil_ketahanan()


# ------------------------------------------------------------------ ringkasan
def daftar():
    print(__doc__.split("\n\n")[0].strip() + "\n\nDATA YANG SUDAH ADA:")
    k = {b["keadaan"] for b in baca_csv("komputasi.csv")}
    print(f"  1. komputasi   {len(k)}/4 keadaan robot")
    print(f"  2. gerak       {'jelajah sudah diukur' if any(b['gerak'] == 'jelajah' for b in baca_csv('gerak.csv')) else 'jelajah BELUM diukur'}")
    d = baca_csv("kendali.csv")
    print("  3. kendali     " + ", ".join(f"{m} {sum(b['mode'] == m for b in d)}/{JUMLAH_UJI_KENDALI}" for m in ("P", "PID")))
    print("  4. ketahanan")
    for kode, b in hitung_ketahanan().items():
        print(f"       {kode:11s} {len(b)}/{JUMLAH_UJI} percobaan")
    print("\nCara pakai: python ambil_data.py -h")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tabel", nargs="?", choices=["komputasi", "gerak", "kendali", "statistik", "ketahanan"])
    ap.add_argument("kode", nargs="?", help="kondisi ketahanan")
    ap.add_argument("--detik", type=float, default=KOMPUTASI_S)
    ap.add_argument("--mode", choices=["P", "PID"])
    ap.add_argument("--nomor", type=int)
    ap.add_argument("--target", choices=["mark", "daun"], default="mark")
    ap.add_argument("--coco", action="store_true", help="kendali: jalankan COCO juga, seperti di main.py")
    ap.add_argument("--tanpa-coco", action="store_true", help=argparse.SUPPRESS)      # sekarang sudah bawaan
    ap.add_argument("--conf", type=float, default=KENDALI_CONF, help="kendali: keyakinan minimal target")
    ap.add_argument("--hasil", action="store_true", help="kendali / ketahanan: tampilkan hasil saja, robot tidak bergerak")
    ap.add_argument("--baru", action="store_true", help="kendali / ketahanan: mulai dari nol, data lama dipindah ke cadangan")
    ap.add_argument("--stream", type=int, default=8080, metavar="PORT")
    a = ap.parse_args()
    if a.nomor is not None and not 1 <= a.nomor <= JUMLAH_UJI:
        raise SystemExit(f"--nomor harus 1 sampai {JUMLAH_UJI}")
    if a.tabel is None:
        daftar()
        return
    try:
        {"komputasi": komputasi, "gerak": gerak_ukur, "kendali": kendali, "statistik": statistik, "ketahanan": ketahanan}[a.tabel](a)
    except (KeyboardInterrupt, EOFError):
        print("\nBerhenti. Data yang sudah tersimpan aman.")


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
