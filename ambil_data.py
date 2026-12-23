"""
AMBIL DATA UNTUK LAPORAN — sesuai tabel di percobaan.xlsx. Semua hasil disimpan di folder data_laporan/.

  python ambil_data.py                       # lihat data apa saja yang sudah / belum diambil
  python ambil_data.py komputasi             # tabel Kinerja Komputasi (motor diam, otomatis, ±5 menit)
  python ambil_data.py gerak                 # tabel Kalibrasi gerak (robot maju, kamu ukur dengan meteran)
  python ambil_data.py kendali               # tabel P dan PID: 10 percobaan P + 10 percobaan PID, bergantian
  python ambil_data.py ketahanan             # daftar variasi tabel Robustness
  python ambil_data.py ketahanan terang      # 10 percobaan untuk satu variasi
  python ambil_data.py anotasi               # tandai letak daun / mark yang SEBENARNYA di foto (di browser)
Lalu:  python olah_data.py                   # hitung semuanya dan isi hasil_percobaan.xlsx

Pilihan tambahan:
  --nomor 3        ulangi percobaan nomor 3 (menggantikan data lama). kendali: tambahkan --mode P atau --mode PID
  --target daun    kendali: target yang didekati (bawaan mark)
  --tanpa-coco     kendali: YOLO lebih cepat, COCO tidak dijalankan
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
import signal
import statistics
import threading
import time
from pathlib import Path

import config as C

HERE = Path(__file__).resolve().parent
DATA = HERE / "data_laporan"
FOTO = DATA / "ketahanan_foto"

# ------------------------------------------------------------------ pengaturan percobaan (ubah SEBELUM mulai)
JUMLAH_UJI = 10                     # percobaan tiap mode / variasi (sesuai tabel)
KOMPUTASI_S = 60                    # lama pengukuran tiap keadaan robot (detik)
RESOLUSI = [(320, 240), (640, 480), (160, 120)]                 # baris Resolusi kamera 1, 2, 3
KECEPATAN = {"rendah": 30, "sedang": 50, "tinggi": 70}          # kecepatan menyerok untuk baris Kecepatan
FOTO_PER_UJI = 5                    # foto tiap percobaan untuk Precision / Recall
BATAS_BERHASIL_CM = 10              # kendali: berhasil = sampai di target DAN simpangan akhir <= ini
KENDALI_MAKS_S = 25                 # kendali: lebih lama dari ini -> gagal
KENDALI_HILANG_S = 4                # kendali: target tidak terlihat selama ini -> gagal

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
    "pwm_rendah": ("Kecepatan", f"kecepatan menyerok {KECEPATAN['rendah']}, daun ±1 m", True),
    "pwm_sedang": ("Kecepatan", f"kecepatan menyerok {KECEPATAN['sedang']}, daun ±1 m", True),
    "pwm_tinggi": ("Kecepatan", f"kecepatan menyerok {KECEPATAN['tinggi']}, daun ±1 m", True),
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
        if port:
            from stream import MjpegStream
            self.stream = MjpegStream(port)
            self.stream.status = "menunggu"
            threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        from kolom import gambar_kolom
        while self.jalan:
            if self.stream.ditonton:
                f = self.kamera.read(lebih_baru_dari=time.monotonic() - 0.2, timeout=0.5)
                if f is not None:
                    f = f.copy()
                    gambar_kolom(f)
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
def jalan_kendali(mode, target, latar, kamera, g, mode_yolo):
    """Robot maju mendekati target dengan P atau PID, perhitungannya sama dengan otak.py.
    -> (ringkasan, log tiap deteksi)"""
    from kendali import buat_pengendali, ke_perintah
    from otak import sudut_x
    pid = buat_pengendali(mode)
    latar.mode, log = mode_yolo, []
    dasar = C.SPEED_DEKATI

    def deteksi(t_min, t_lama):
        f = kamera.read(lebih_baru_dari=t_lama)
        if f is None:
            raise RuntimeError("frame kamera tidak datang")
        latar.kirim(f, kamera.t)
        h = latar.ambil()
        if h is None or h["mode"] != mode_yolo or h["t_frame"] < t_min:
            return None, kamera.t
        return h, kamera.t

    t_siap, t_lama = time.monotonic(), 0.0               # robot diam: target harus terlihat dulu
    while True:
        h, t_lama = deteksi(t_siap, t_lama)
        if h and h[target]:
            break
        if time.monotonic() - t_siap > 10:
            return None, []
    t0 = t_lihat = time.monotonic()
    alasan, reset, hilang = None, 0, False
    g.kontinu(dasar, dasar)
    try:
        while alasan is None:
            h, t_lama = deteksi(t0, t_lama)
            now = time.monotonic()
            if h and h[target]:
                _, x1, y1, x2, y2 = max(h[target], key=lambda k: k[4])
                if y2 >= C.MARK_Y_DEKAT * h["H"]:
                    alasan = "sampai"
                e = sudut_x((x1 + x2) / 2, h["W"], h["H"])
                w = pid.update(e, h["t_frame"])
                u = ke_perintah(w)
                if len(log) and pid.terakhir["dt"] == 0:
                    reset += 1                               # I dan D dimulai ulang karena jarak antar deteksi terlalu lama
                if alasan is None:
                    g.kontinu(dasar + u, dasar - u)
                log.append({"t": round(h["t_frame"] - t0, 3), "e_deg": round(e, 3), **{
                    k: round(pid.terakhir[k], 3) for k in ("p", "i", "d", "u", "dt")},
                    "u_motor": round(u, 2), "kiri": round(dasar + u, 2), "kanan": round(dasar - u, 2),
                    "y_bawah": round(y2 / h["H"], 3)})
                t_lihat, hilang = now, False
            elif now - t_lihat > C.KENDALI_TARGET_HILANG_S and not hilang:
                pid.reset()                                  # sama dengan otak.py: koreksi dinolkan, maju lurus
                g.kontinu(dasar, dasar)
                hilang = True
            if alasan is None and now - t_lihat > KENDALI_HILANG_S:
                alasan = "target hilang"
            if alasan is None and now - t0 > KENDALI_MAKS_S:
                alasan = "terlalu lama"
    finally:
        g.stop()
    waktu = time.monotonic() - t0
    if not log:
        return None, []
    dt = [b["t"] - a["t"] for a, b in zip(log, log[1:])]
    return {"rmse_deg": round(math.sqrt(statistics.mean(x["e_deg"] ** 2 for x in log)), 3), "waktu_s": round(waktu, 2),
            "sampai": int(alasan == "sampai"), "alasan": alasan, "e_awal": log[0]["e_deg"], "n_deteksi": len(log),
            "dt_rata": round(statistics.mean(dt), 2) if dt else "", "reset": reset}, log


def kendali(a):
    from deteksi_latar import DeteksiLatar, Detektor
    from gerak import Gerak
    from kamera import Kamera
    from motor import Motor
    if a.nomor and not a.mode:
        raise SystemExit("Tulis juga modenya, misalnya: python ambil_data.py kendali --mode PID --nomor 3")
    mode_yolo = "kunci" if a.tanpa_coco else "dekati"
    if a.tanpa_coco and C.COCO_MODEL:
        C.COCO_MODEL = None
    lama = baca_csv("kendali.csv")
    beda = {(b["target"], b["yolo"]) for b in lama} - {(a.target, mode_yolo)}
    if beda:
        raise SystemExit(f"Data yang sudah ada memakai pengaturan lain {sorted(beda)}. P dan PID harus diuji dengan "
                         "pengaturan yang sama: pakai pilihan yang sama, atau pindahkan data_laporan/kendali.csv dulu.")
    print(f"KENDALI P DAN PID | target {a.target} | kecepatan {C.SPEED_DEKATI} | P: Kp {C.KP_BELOK_P} | "
          f"PID: Kp {C.KP_BELOK}, Ki {C.KI_BELOK}, Kd {C.KD_BELOK}")
    print(f"""
Siapkan di lantai (HARUS SAMA untuk semua percobaan, beri tanda lakban):
  - posisi dan arah awal robot
  - {a.target} sekitar 150-200 cm di depan, digeser ±30 cm ke samping (supaya kendali punya error untuk dikoreksi)
Berhasil = sampai di target dan simpangan akhir paling banyak {BATAS_BERHASIL_CM} cm.
""")
    latar = DeteksiLatar(Detektor())
    kamera = Kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS)
    motor = Motor()
    g = Gerak(motor)
    layar = Tampilan(kamera, a.stream)
    try:
        while True:
            data = baca_csv("kendali.csv")
            ada = {m: {int(b["nomor"]) for b in data if b["mode"] == m} for m in ("P", "PID")}
            if a.nomor:
                mode, no = a.mode, a.nomor
            else:
                kurang = [(n, m) for n in range(1, JUMLAH_UJI + 1) for m in (("P", "PID") if n % 2 else ("PID", "P"))
                          if n not in ada[m] and a.mode in (None, m)]
                if not kurang:
                    print("Semua percobaan kendali sudah lengkap. Lanjut: python olah_data.py")
                    break
                no, mode = kurang[0]                     # P dan PID bergantian: baterai melemah dirasakan keduanya
            layar.status(f"{mode} percobaan {no}")
            j = input(f"[{mode} {no}/{JUMLAH_UJI}] Kembalikan robot ke tanda awal. Enter = mulai, k = keluar: ").strip().lower()
            if j == "k":
                break
            time.sleep(1)
            try:
                r, log = jalan_kendali(mode, a.target, latar, kamera, g, mode_yolo)
            except KeyboardInterrupt:
                g.stop()
                print("\n  Dihentikan, percobaan ini tidak disimpan.")
                continue
            if r is None:
                print(f"  {a.target} tidak terlihat dari posisi awal. Robot tidak dijalankan, cek kamera di browser.")
                continue
            print(f"  {r['alasan']} | RMSE {r['rmse_deg']:.2f}° | {r['waktu_s']:.1f} s | error awal {r['e_awal']:+.1f}° | "
                  f"{r['n_deteksi']} deteksi, jarak antar deteksi {r['dt_rata']} s")
            if r["n_deteksi"] > 2 and r["reset"] >= (r["n_deteksi"] - 1) / 2:
                print("  PERINGATAN: deteksi terlalu lambat, bagian I dan D terus dimulai ulang, jadi PID bekerja seperti P.\n"
                      "              Pindahkan data_laporan/kendali.csv, lalu ulangi dari awal dengan --tanpa-coco")
            s = tanya_angka(f"  Simpangan akhir: jarak samping {a.target} ke garis tengah robot (cm, Enter = tidak bisa diukur): ", True)
            if input("  Enter = simpan, u = ulangi percobaan ini: ").strip().lower() == "u":
                continue
            r.update(simpangan_cm="" if s is None else s,
                     berhasil=int(bool(r["sampai"]) and s is not None and s <= BATAS_BERHASIL_CM))
            (DATA / "kendali_log").mkdir(parents=True, exist_ok=True)
            tulis_csv(f"kendali_log/{mode}_{no:02d}.csv", log)
            simpan_baris("kendali.csv", ["mode", "nomor"], {
                "mode": mode, "nomor": no, **r, "target": a.target, "yolo": mode_yolo, "kecepatan": C.SPEED_DEKATI,
                "kp": C.KP_BELOK_P if mode == "P" else C.KP_BELOK, "ki": 0 if mode == "P" else C.KI_BELOK,
                "kd": 0 if mode == "P" else C.KD_BELOK, "batas_cm": BATAS_BERHASIL_CM, "waktu": waktu_kini()})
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
        from gerak import cm_per_detik
        v = cm_per_detik(KECEPATAN[kode[4:]])                    # jarak serok tetap sama, hanya kecepatannya berbeda
        C.KERUK_S, C.KERUK_CM_S, C.SPEED_KERUK = C.KERUK_S * C.KERUK_CM_S / v, v, KECEPATAN[kode[4:]]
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
    print(f"\n{faktor.upper()} — {ket}\n{C.FRAME_W}x{C.FRAME_H}, kecepatan menyerok {C.SPEED_KERUK} selama {C.KERUK_S:.1f} s. Tiap percobaan: "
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
    print("  3. kendali     " + ", ".join(f"{m} {sum(b['mode'] == m for b in d)}/{JUMLAH_UJI}" for m in ("P", "PID")))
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
    ap.add_argument("--tanpa-coco", action="store_true")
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
