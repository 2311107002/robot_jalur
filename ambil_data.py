"""
AMBIL DATA UNTUK LAPORAN — sesuai tabel di percobaan.xlsx. Semua hasil disimpan di folder data_laporan/.

  python ambil_data.py                       # lihat data apa saja yang sudah / belum diambil
  python ambil_data.py komputasi             # tabel Kinerja Komputasi (motor diam, otomatis, ±5 menit)
  python ambil_data.py gerak                 # tabel Kalibrasi gerak (robot maju, kamu ukur dengan meteran)
  python ambil_data.py kendali               # tabel P dan PID: 5 percobaan P + 5 percobaan PID, bergantian.
                                             # tabel, isi paragraf, dan data grafik tampil di terminal
  python ambil_data.py kendali --hasil       # tampilkan lagi hasilnya (robot tidak bergerak)
  python ambil_data.py kendali --baru        # mulai dari nol (data lama dipindah ke folder cadangan, tidak dihapus)
  python ambil_data.py ketahanan             # daftar variasi tabel Robustness
  python ambil_data.py ketahanan terang      # 10 percobaan untuk satu variasi
  python ambil_data.py anotasi               # tandai letak daun / mark yang SEBENARNYA di foto (di browser)
Lalu:  python olah_data.py                   # hitung semuanya dan isi hasil_percobaan.xlsx

Pilihan tambahan:
  --nomor 3        ulangi percobaan nomor 3 (menggantikan data lama). kendali: tambahkan --mode P atau --mode PID
  --target daun    kendali: target yang didekati (bawaan mark)
  --conf 0.15      kendali: keyakinan minimal target (bawaan 0.25). Turunkan kalau target tidak terlihat dari jauh
  --coco           kendali: COCO ikut dijalankan seperti di main.py (deteksi jadi lebih lambat). Bawaan: tanpa COCO
  --tanpa-jalan    ketahanan: hanya foto untuk Precision / Recall, robot tidak bergerak
Program berhenti di tengah? Jalankan lagi perintah yang sama, percobaan dilanjutkan dari nomor yang belum ada.
Ctrl+C saat robot bergerak = robot berhenti, percobaan itu tidak disimpan. Lihat kamera: http://<ip-pi>:8080
Servo mengikuti SERVO_AKTIF di servo.py. Hentikan dulu program robot lain sebelum mengambil data.
"""
import argparse
import base64
import csv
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
JUMLAH_UJI = 10                     # ketahanan: percobaan tiap variasi
JUMLAH_UJI_KENDALI = 5              # kendali: percobaan P dan percobaan PID, masing-masing sebanyak ini
KOMPUTASI_S = 60                    # lama pengukuran tiap keadaan robot (detik)
RESOLUSI = [(320, 240), (640, 480), (160, 120)]                 # baris Resolusi kamera 1, 2, 3
KECEPATAN = {"rendah": 10, "sedang": 20, "tinggi": 40}          # SPEED_DEKATI untuk baris Kecepatan
FOTO_PER_UJI = 5                    # foto tiap percobaan untuk Precision / Recall
BATAS_BERHASIL_CM = 5               # kendali: berhasil = sampai di dekat target DAN simpangan akhir <= ini
KENDALI_CONF = 0.25                 # kendali: keyakinan minimal target (lebih rendah dari config.py supaya lebih mudah terlihat)
KENDALI_SPEED = 5                   # kendali: kecepatan maju. Lama tiap maju = JELAJAH_MAJU_S, sama dengan saat menjelajah
DEKAT_LANGKAH_MAKS = 8              # kendali: paling banyak sekian kali maju
DEKAT_BESAR = 1.8                   # kendali: berhenti kalau target tampak sekian kali lebih lebar dari awal (50 cm -> ±28 cm)
DEKAT_PUTAR_MAKS = 30               # kendali: putaran badan terbesar tiap langkah (derajat)

VARIASI = {   # kode: (faktor, keterangan yang harus disiapkan, robot dijalankan?)
    "terang": ("Pencahayaan", "lampu terang, daun ±1 m di depan kamera", True),
    "redup": ("Pencahayaan", "lampu diredupkan, daun di tempat yang sama", True),
    "jarak50": ("Jarak target", "daun 50 cm dari kamera", True),
    "jarak100": ("Jarak target", "daun 1 m dari kamera", True),
    "jarak200": ("Jarak target", "daun 2 m dari kamera (hanya foto, sesuai tabel)", False),
    "res1": ("Resolusi kamera", f"{RESOLUSI[0][0]} x {RESOLUSI[0][1]}, daun ±1 m", True),
    "res2": ("Resolusi kamera", f"{RESOLUSI[1][0]} x {RESOLUSI[1][1]}, daun ±1 m", True),
    "res3": ("Resolusi kamera", f"{RESOLUSI[2][0]} x {RESOLUSI[2][1]}, daun ±1 m", True),
    "gangguan": ("Gangguan", "pasang gangguannya (mis. kipas angin), daun ±1 m", True),
    "pwm_rendah": ("Kecepatan", f"kecepatan mendekat {KECEPATAN['rendah']}, daun ±1 m", True),
    "pwm_sedang": ("Kecepatan", f"kecepatan mendekat {KECEPATAN['sedang']}, daun ±1 m", True),
    "pwm_tinggi": ("Kecepatan", f"kecepatan mendekat {KECEPATAN['tinggi']}, daun ±1 m", True),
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
            if self.stream.ditonton:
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


# ------------------------------------------------------------------ 4. KETAHANAN (ROBUSTNESS)
def info_variasi(kode):
    """Keterangan yang hanya kamu yang tahu (lux, jenis gangguan). Ditanya sekali, lalu disimpan."""
    info = baca_json("ketahanan_info.json", {})
    if kode in ("terang", "redup") and kode not in info:
        info[kode] = tanya_angka(f"Berapa lux pencahayaan {kode}? (ukur dengan aplikasi lux meter di HP, di dekat daun): ")
    elif kode == "gangguan" and kode not in info:
        while not (j := input("Jenis gangguan (mis. angin dari kipas): ").strip()):
            pass
        info[kode] = j
    elif kode.startswith("pwm_"):
        from motor import ke_duty
        info[kode] = [KECEPATAN[kode[4:]], round(100 * ke_duty(KECEPATAN[kode[4:]]))]
    elif kode.startswith("res"):
        info[kode] = list(RESOLUSI[int(kode[3]) - 1])
    tulis_json("ketahanan_info.json", info)


def jalan_daun(latar, kamera, g, servo, kumpulkan):
    """Kunci daun -> dekati -> keruk memakai otak.py yang asli, lalu berhenti (tidak kembali ke jalur).
    -> (berhasil menyelesaikan urutan?, keterangan, foto saat bergerak)"""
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
    foto, t_lama, t0 = [], 0.0, time.monotonic()
    try:
        while otak.state in ("KUNCI", "KERUK"):
            frame = kamera.read(lebih_baru_dari=t_lama)
            if frame is None:
                raise RuntimeError("frame kamera tidak datang")
            t_lama = kamera.t
            if kumpulkan and otak.state == "KERUK" and g.bergerak_pada(t_lama) and g.nama_aksi.startswith(("kendali", "maju")):
                foto.append((otak.tahap == "pid", frame.copy()))
            otak.update(latar.ambil(), cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), t_lama)
            latar.kirim(frame, t_lama)
            if time.monotonic() - t0 > 60:
                return False, "lebih dari 60 detik", []
    finally:
        g.stop()
        g.syarat_langkah = None
    ket = otak.peristiwa[-1][1].split("] ", 1)[-1].split("   (x ")[0].split(" -> ")[0]
    mendekat = [f for p, f in foto if p]
    foto = mendekat if len(mendekat) >= FOTO_PER_UJI else [f for _, f in foto]
    if len(foto) > FOTO_PER_UJI:                         # diambil merata sepanjang gerakan
        foto = [foto[round(i * (len(foto) - 1) / (FOTO_PER_UJI - 1))] for i in range(FOTO_PER_UJI)]
    return otak.total_keruk > 0, "halangan terdeteksi" if otak.state == "HINDAR" else ket, foto


def simpan_foto(kode, no, foto, det, bergerak):
    """Foto asli disimpan, hasil YOLO-nya dicatat. Letak yang sebenarnya (gt) diisi lewat 'anotasi'."""
    import cv2
    FOTO.mkdir(parents=True, exist_ok=True)
    baru = []
    for i, f in enumerate(foto, 1):
        nama = f"{kode}_{no:02d}_{i}.jpg"
        cv2.imwrite(str(FOTO / nama), f, [cv2.IMWRITE_JPEG_QUALITY, 95])
        h = det(f, "kunci")
        baru.append({"file": nama, "kode": kode, "uji": no, "grup": f"{kode}_{no:02d}" + (f"_{i}" if bergerak else ""),
                     "w": f.shape[1], "h": f.shape[0], "gt": None,
                     "pred": [[k, *map(float, d)] for k in ("daun", "mark") for d in h[k]]})
    semua = [x for x in baca_json("ketahanan_foto.json", []) if (x["kode"], x["uji"]) != (kode, no)] + baru
    tulis_json("ketahanan_foto.json", semua)
    return baru


def ketahanan(a):
    if not a.kode:
        n = hitung_ketahanan()
        print("Pilih satu variasi:  python ambil_data.py ketahanan <kode>\n")
        for k, (faktor, ket, jalan) in VARIASI.items():
            print(f"  {k:11s} {n[k][0]:2d}/{JUMLAH_UJI} percobaan | {faktor:16s} {ket}")
        return
    if a.kode not in VARIASI:
        raise SystemExit(f"Kode tidak dikenal: {a.kode}. Pilihan: {', '.join(VARIASI)}")
    kode = a.kode
    faktor, ket, jalan = VARIASI[kode]
    jalan = jalan and not a.tanpa_jalan
    bergerak = kode.startswith("pwm_")
    if bergerak and not jalan:
        raise SystemExit("Variasi kecepatan harus dijalankan: fotonya diambil saat robot bergerak.")
    info_variasi(kode)
    if bergerak:
        C.SPEED_DEKATI = KECEPATAN[kode[4:]]
    if kode.startswith("res"):
        C.FRAME_W, C.FRAME_H = RESOLUSI[int(kode[3]) - 1]

    from deteksi_latar import DeteksiLatar, Detektor
    from gerak import Gerak
    from kamera import Kamera
    from motor import Motor, MotorDummy
    from servo import PanTilt
    det = Detektor()
    latar = DeteksiLatar(det)
    kamera = Kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS)
    f = kamera.read()
    if f is None or (f.shape[1], f.shape[0]) != (C.FRAME_W, C.FRAME_H):
        kamera.close()
        raise SystemExit(f"Kamera tidak bisa {C.FRAME_W}x{C.FRAME_H} (yang keluar: "
                         f"{'tidak ada' if f is None else f'{f.shape[1]}x{f.shape[0]}'}). Ganti RESOLUSI di ambil_data.py")
    motor = Motor() if jalan else MotorDummy()
    g = Gerak(motor)
    servo = PanTilt()
    layar = Tampilan(kamera, a.stream)
    print(f"\n{faktor.upper()} — {ket}\n{C.FRAME_W}x{C.FRAME_H}, kecepatan mendekat {C.SPEED_DEKATI}. Tiap percobaan: "
          + ("robot menyerok sambil difoto." if bergerak else f"{FOTO_PER_UJI} foto" + (", lalu robot menyerok." if jalan else "."))
          + "\nGeser daun sedikit ke tempat lain tiap percobaan, jaraknya tetap. Jangan berdiri di depan kamera.\n")
    try:
        while True:
            ada = {int(b["uji"]) for b in baca_csv("ketahanan.csv") if b["kode"] == kode}
            sisa = [a.nomor] if a.nomor else [n for n in range(1, JUMLAH_UJI + 1) if n not in ada]
            if not sisa:
                print(f"{kode}: {JUMLAH_UJI} percobaan sudah lengkap. Jangan lupa: python ambil_data.py anotasi")
                break
            no = sisa[0]
            layar.status(f"{kode} percobaan {no}")
            if input(f"[{kode} {no}/{JUMLAH_UJI}] Letakkan daun. Enter = mulai, k = keluar: ").strip().lower() == "k":
                break
            time.sleep(1)
            foto, ok, alasan = [], None, ""
            try:
                if not bergerak:
                    for _ in range(FOTO_PER_UJI):
                        f = kamera.read(lebih_baru_dari=time.monotonic())
                        if f is None:
                            raise RuntimeError("frame kamera tidak datang")
                        foto.append(f.copy())
                        time.sleep(0.3)
                if jalan:
                    ok, alasan, foto_gerak = jalan_daun(latar, kamera, g, servo, bergerak)
                    foto = foto_gerak if bergerak else foto
            except KeyboardInterrupt:
                g.stop()
                print("\n  Dihentikan, percobaan ini tidak disimpan.")
                continue
            if jalan:
                print(f"  Robot: {'urutan selesai' if ok else 'BATAL'} ({alasan})")
                berhasil = tanya_ya("  Daun benar-benar terserok?") if ok else False
            if input("  Enter = simpan, u = ulangi percobaan ini: ").strip().lower() == "u":
                continue
            while latar.sibuk:                           # model dipakai bergantian dengan thread deteksi
                time.sleep(0.05)
            baru = simpan_foto(kode, no, foto, det, bergerak)
            simpan_baris("ketahanan.csv", ["kode", "uji"], {
                "kode": kode, "uji": no, "berhasil": int(berhasil) if jalan else "", "keterangan": alasan,
                "foto": len(baru), "waktu": waktu_kini()})
            print(f"  Tersimpan: {len(baru)} foto, YOLO melihat target di {sum(bool(x['pred']) for x in baru)} foto"
                  + (f", {'BERHASIL' if berhasil else 'GAGAL'}" if jalan else "") + "\n")
            if a.nomor:
                break
    finally:
        g.stop()
        layar.close()
        g.close()
        motor.close()
        latar.close()
        servo.close()
        kamera.close()


def hitung_ketahanan():
    """{kode: (percobaan, foto, foto belum dianotasi)}"""
    uji, foto = baca_csv("ketahanan.csv"), baca_json("ketahanan_foto.json", [])
    return {k: (sum(b["kode"] == k for b in uji), sum(x["kode"] == k for x in foto),
                sum(x["kode"] == k and x["gt"] is None for x in foto)) for k in VARIASI}


# ------------------------------------------------------------------ 5. ANOTASI di browser
HALAMAN_ANOTASI = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Anotasi foto</title>
<style>body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}
canvas{width:100%;max-width:900px;background:#000;touch-action:none;cursor:crosshair}
button{font-size:18px;padding:10px 16px;margin:4px;border:0;border-radius:8px;color:#fff;background:#455a64}
#daun.a{background:#2e7d32}#mark.a{background:#c62828}#simpan{background:#1565c0}#st{margin:8px;font-size:16px}
small{color:#aaa}</style></head><body><div id="st">memuat...</div>
<div><button id="daun" class="a">daun</button><button id="mark">mark</button><button id="hapus">hapus kotak terakhir</button>
<button id="simpan">SIMPAN &rarr; berikutnya</button></div><canvas id="c"></canvas>
<p><small>Tarik kotak pas di tepi SETIAP daun dan mark yang terlihat olehmu. Tidak ada satu pun? Langsung SIMPAN.<br>
Hasil YOLO sengaja tidak ditampilkan supaya penandaanmu tidak terpengaruh.</small></p>
<script>
const $=i=>document.getElementById(i),c=$('c'),g=c.getContext('2d');let k='daun',b=[],im=null,d=null,mulai=null,now=null;
const W={daun:'#00e676',mark:'#ff5252'};
async function cmd(o){return (await fetch('/cmd',{method:'POST',body:JSON.stringify(o)})).json()}
function gbr(){if(!im)return;g.drawImage(im,0,0,c.width,c.height);const s=c.width/d.w;g.lineWidth=2;g.font='16px sans-serif';
 for(const x of b.concat(mulai&&now?[[k,...rapi()]]:[])){g.strokeStyle=g.fillStyle=W[x[0]];
 g.strokeRect(x[1]*s,x[2]*s,(x[3]-x[1])*s,(x[4]-x[2])*s);g.fillText(x[0],x[1]*s+3,Math.max(16,x[2]*s-4))}}
function rapi(){return [Math.min(mulai[0],now[0]),Math.min(mulai[1],now[1]),Math.max(mulai[0],now[0]),Math.max(mulai[1],now[1])]}
function pos(e){const r=c.getBoundingClientRect();return [Math.min(d.w,Math.max(0,(e.clientX-r.left)/r.width*d.w)),
 Math.min(d.h,Math.max(0,(e.clientY-r.top)/r.height*d.h))]}
function muat(r){if(r.error){$('st').textContent='ERROR: '+r.error;return}d=r;b=[];im=null;
 if(r.selesai){$('st').textContent='SELESAI, semua foto sudah ditandai. Tekan Ctrl+C di terminal, lalu: python olah_data.py';g.clearRect(0,0,c.width,c.height);return}
 $('st').textContent=r.judul+'  |  sisa '+r.sisa;const i=new Image();i.onload=()=>{c.width=900;c.height=Math.round(900*r.h/r.w);im=i;gbr()};i.src=r.gambar}
c.onpointerdown=e=>{if(!im)return;mulai=now=pos(e);c.setPointerCapture(e.pointerId)};
c.onpointermove=e=>{if(mulai){now=pos(e);gbr()}};
c.onpointerup=()=>{if(!mulai)return;const r=rapi();if(r[2]-r[0]>2&&r[3]-r[1]>2)b.push([k,...r]);mulai=null;gbr()};
for(const n of ['daun','mark'])$(n).onclick=()=>{k=n;$('daun').className=n=='daun'?'a':'';$('mark').className=n=='mark'?'a':''};
$('hapus').onclick=()=>{b.pop();gbr()};
$('simpan').onclick=async()=>{if(!im)return;im=null;muat(await cmd({aksi:'simpan',grup:d.grup,kotak:b}))};
cmd({aksi:'ambil'}).then(muat);
</script></body></html>""".encode()


def anotasi(a):
    from stream import MjpegStream
    if a.ulang:                                          # tandai ulang satu variasi
        d = baca_json("ketahanan_foto.json", [])
        for x in d:
            if x["kode"] == a.ulang:
                x["gt"] = None
        tulis_json("ketahanan_foto.json", d)
    if not baca_json("ketahanan_foto.json", []):
        raise SystemExit("Belum ada foto. Ambil dulu: python ambil_data.py ketahanan <kode>")

    def berikut():
        belum = [x for x in baca_json("ketahanan_foto.json", []) if x["gt"] is None]
        if not belum:
            return {"selesai": True}
        x = belum[0]
        b64 = base64.b64encode((FOTO / x["file"]).read_bytes()).decode()
        return {"grup": x["grup"], "w": x["w"], "h": x["h"], "sisa": len({y["grup"] for y in belum}),
                "judul": f"{x['kode']} percobaan {x['uji']}", "gambar": "data:image/jpeg;base64," + b64}

    def perintah(d):
        if d.get("aksi") == "simpan":
            semua = baca_json("ketahanan_foto.json", [])
            kotak = [[str(k[0]), *(round(float(v), 1) for v in k[1:5])] for k in d["kotak"] if k[0] in ("daun", "mark")]
            for x in semua:
                if x["grup"] == d["grup"]:               # robot diam: 5 foto satu percobaan = letak daun yang sama
                    x["gt"] = kotak
            tulis_json("ketahanan_foto.json", semua)
        return berikut()

    s = MjpegStream(a.stream or 8080, halaman=HALAMAN_ANOTASI, perintah=perintah)
    s.status = "anotasi"
    print("Buka alamat di atas di laptop, tandai daun dan mark di tiap foto. Ctrl+C kalau sudah selesai.")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print(f"\nBelum ditandai: {sum(x['gt'] is None for x in baca_json('ketahanan_foto.json', []))} foto")
    finally:
        s.close()


# ------------------------------------------------------------------ ringkasan
def daftar():
    print(__doc__.split("\n\n")[0].strip() + "\n\nDATA YANG SUDAH ADA:")
    k = {b["keadaan"] for b in baca_csv("komputasi.csv")}
    print(f"  1. komputasi   {len(k)}/4 keadaan robot")
    print(f"  2. gerak       {'jelajah sudah diukur' if any(b['gerak'] == 'jelajah' for b in baca_csv('gerak.csv')) else 'jelajah BELUM diukur'}")
    d = baca_csv("kendali.csv")
    print("  3. kendali     " + ", ".join(f"{m} {sum(b['mode'] == m for b in d)}/{JUMLAH_UJI_KENDALI}" for m in ("P", "PID")))
    print("  4. ketahanan")
    for kode, (uji, foto, belum) in hitung_ketahanan().items():
        print(f"       {kode:11s} {uji:2d}/{JUMLAH_UJI} percobaan" + (f", {belum} dari {foto} foto belum dianotasi" if belum else ""))
    print("\nCara pakai: python ambil_data.py -h")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tabel", nargs="?", choices=["komputasi", "gerak", "kendali", "ketahanan", "anotasi"])
    ap.add_argument("kode", nargs="?", help="variasi ketahanan")
    ap.add_argument("--detik", type=float, default=KOMPUTASI_S)
    ap.add_argument("--mode", choices=["P", "PID"])
    ap.add_argument("--nomor", type=int)
    ap.add_argument("--target", choices=["mark", "daun"], default="mark")
    ap.add_argument("--coco", action="store_true", help="kendali: jalankan COCO juga, seperti di main.py")
    ap.add_argument("--tanpa-coco", action="store_true", help=argparse.SUPPRESS)      # sekarang sudah bawaan
    ap.add_argument("--conf", type=float, default=KENDALI_CONF, help="kendali: keyakinan minimal target")
    ap.add_argument("--hasil", action="store_true", help="kendali: tampilkan hasil saja, robot tidak bergerak")
    ap.add_argument("--baru", action="store_true", help="kendali: mulai dari nol, data lama dipindah ke cadangan")
    ap.add_argument("--tanpa-jalan", action="store_true")
    ap.add_argument("--ulang", metavar="KODE", choices=list(VARIASI), help="anotasi: tandai ulang satu variasi")
    ap.add_argument("--stream", type=int, default=8080, metavar="PORT")
    a = ap.parse_args()
    if a.nomor is not None and not 1 <= a.nomor <= JUMLAH_UJI:
        raise SystemExit(f"--nomor harus 1 sampai {JUMLAH_UJI}")
    if a.tabel is None:
        daftar()
        return
    try:
        {"komputasi": komputasi, "gerak": gerak_ukur, "kendali": kendali, "ketahanan": ketahanan, "anotasi": anotasi}[a.tabel](a)
    except (KeyboardInterrupt, EOFError):
        print("\nBerhenti. Data yang sudah tersimpan aman.")


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
