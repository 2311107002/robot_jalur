"""
UJI DETEKSI: daun, mark, dan benda COCO (Manusia, kursi, tas, ...). Hanya kamera + YOLO.
Motor TIDAK bergerak dan servo TIDAK disentuh (posisi kamera diatur sebelumnya: python lemas.py manual).

  python uji_deteksi.py                    # daun + mark + COCO, lihat di browser: http://<ip-pi>:8080
  python uji_deteksi.py --tanpa-coco       # daun + mark saja (lebih cepat)
  python uji_deteksi.py --semua-coco       # tampilkan semua 80 benda COCO, bukan hanya yang dihindari robot
  python uji_deteksi.py --model cari       # model kecil yang dipakai saat menjelajah (bawaan: utama, saat mengunci)
  python uji_deteksi.py --conf 0.25        # ambang keyakinan lain (bawaan dari config.py)
  python uji_deteksi.py --gambar foto.jpg  # uji satu foto, hasilnya disimpan sebagai foto_hasil.jpg
Ctrl+C untuk berhenti: ringkasan tiap kelas (jumlah gambar, rata-rata keyakinan) dicetak.

Warna kotak: hijau = daun, merah = mark, ungu = Manusia, oranye = benda yang dihindari robot, abu-abu = COCO lainnya.
Yang digambar adalah frame yang sama dengan yang diperiksa YOLO, jadi kotak selalu pas dengan gambarnya.
"""
import argparse
import signal
import time
from pathlib import Path

import cv2

import config as C
from deteksi import NcnnYolo
from kamera import Kamera
from kolom import gambar_kolom, kolom_dari_x, kolom_tengah

HERE = Path(__file__).resolve().parent
HIJAU, MERAH, UNGU, ORANYE, ABU = (40, 200, 40), (0, 0, 255), (255, 0, 200), (0, 165, 255), (170, 170, 170)


def _berhenti_rapi(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, _berhenti_rapi)
signal.signal(signal.SIGHUP, _berhenti_rapi)


class Penguji:
    def __init__(self, a):
        folder = C.MODEL_DIR if a.model == "utama" or not C.MODEL_CARI_DIR else C.MODEL_CARI_DIR
        self.conf = {"daun": a.conf or C.CONF_DAUN, "mark": a.conf or C.CONF_MARK}
        self.conf_coco = a.conf or C.CONF_COCO
        self.daun = NcnnYolo(HERE / folder, C.THREADS)
        self.coco = None if a.tanpa_coco or not C.COCO_MODEL else NcnnYolo(HERE / C.COCO_MODEL, C.THREADS)
        self.kelas_coco = None
        if self.coco and not a.semua_coco:
            self.kelas_coco = [k for k, v in self.coco.names.items() if v == "person" or v in C.COCO_OBJECT_CLASSES]
        print(f"Model daun/mark: {folder} | COCO: "
              + ("mati" if not self.coco else "semua kelas" if a.semua_coco else "Manusia + benda yang dihindari robot"),
              flush=True)

    def __call__(self, frame):
        """-> [(nama, keyakinan, warna, (x1, y1, x2, y2))]"""
        out = []
        for k, s, *b in self.daun(frame, min(self.conf.values()), C.IOU_NMS):
            nama = self.daun.names[k]
            if s >= self.conf.get(nama, 0):
                out.append((nama, s, HIJAU if nama == "daun" else MERAH, b))
        if self.coco:
            for k, s, *b in self.coco(frame, self.conf_coco, C.IOU_NMS, classes=self.kelas_coco):
                nama = self.coco.names[k]
                if nama == "person":
                    out.append(("Manusia", s, UNGU, b))
                else:
                    out.append((nama, s, ORANYE if nama in C.COCO_OBJECT_CLASSES else ABU, b))
        return out

    def waktu(self):
        return f"daun/mark {self.daun.last_ms:.0f} ms" + (f" | COCO {self.coco.last_ms:.0f} ms" if self.coco else "")


def letak(b, W, H):
    k, t = kolom_dari_x((b[0] + b[2]) / 2, W, H), kolom_tengah()
    return "KIRI" if k < t else "KANAN" if k > t else "TENGAH"


def teks_hasil(dets, W, H):
    return ", ".join(f"{n} {s:.2f} {letak(b, W, H)}" for n, s, _, b in sorted(dets, key=lambda d: -d[1])) or "tidak ada"


def gambar(frame, dets, baris):
    s = 640 / frame.shape[1] if frame.shape[1] < 640 else 1.0
    out = cv2.resize(frame, None, fx=s, fy=s, interpolation=cv2.INTER_LINEAR) if s != 1.0 else frame.copy()
    gambar_kolom(out, y_atas=0)
    for nama, skor, warna, b in dets:
        x1, y1, x2, y2 = (int(v * s) for v in b)
        cv2.rectangle(out, (x1, y1), (x2, y2), warna, 2)
        t = f"{nama} {skor:.2f}"
        (tw, th), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
        y = y1 if y1 > th + 8 else min(out.shape[0], y1 + th + 8)
        x = max(0, min(x1, out.shape[1] - tw - 6))
        cv2.rectangle(out, (x, y - th - 8), (x + tw + 6, y), warna, -1)
        cv2.putText(out, t, (x + 3, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA)
    atas = cv2.copyMakeBorder(out, 26 * len(baris) + 6, 0, 0, 0, cv2.BORDER_CONSTANT, value=(0, 0, 0))
    for i, t in enumerate(baris):
        cv2.putText(atas, t, (8, 21 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1, cv2.LINE_AA)
    return atas


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", choices=["utama", "cari"], default="utama")
    ap.add_argument("--tanpa-coco", action="store_true", help="daun + mark saja")
    ap.add_argument("--semua-coco", action="store_true", help="semua 80 kelas COCO")
    ap.add_argument("--conf", type=float, default=None, help="ambang keyakinan 0..1")
    ap.add_argument("--gambar", default=None, help="uji satu foto")
    ap.add_argument("--source", default=None, help="file video (bawaan: webcam)")
    ap.add_argument("--stream", type=int, default=8080, metavar="PORT")
    a = ap.parse_args()

    if a.gambar:
        frame = cv2.imread(a.gambar)
        if frame is None:
            raise SystemExit(f"Foto tidak bisa dibuka: {a.gambar}")
        uji = Penguji(a)
        dets = uji(frame)
        H, W = frame.shape[:2]
        print(f"{teks_hasil(dets, W, H)}   ({uji.waktu()})")
        hasil = str(Path(a.gambar).with_suffix("")) + "_hasil.jpg"
        cv2.imwrite(hasil, gambar(frame, dets, [uji.waktu()]))
        print(f"Disimpan: {hasil}")
        return

    stream = None
    if a.stream:
        from stream import MjpegStream
        stream = MjpegStream(a.stream)
        stream.status = "memuat model YOLO..."
    uji = Penguji(a)
    kamera = Kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS, a.source)
    print("Motor dan servo tidak disentuh. Ctrl+C untuk berhenti.", flush=True)
    n, catat, lama, t_lama, fps = 0, {}, None, time.monotonic(), 0.0
    try:
        while True:
            frame = kamera.read(lebih_baru_dari=t_lama)
            if frame is None:
                if a.source:
                    break
                print("PERINGATAN: frame kamera tidak datang", flush=True)
                continue
            dets = uji(frame)
            n += 1
            H, W = frame.shape[:2]
            for nama in {d[0] for d in dets}:
                r = catat.setdefault(nama, [0, 0.0])
                r[0] += 1
                r[1] += max(d[1] for d in dets if d[0] == nama)
            now = time.monotonic()
            f = 1.0 / max(now - t_lama, 1e-3)
            fps, t_lama = (0.8 * fps + 0.2 * f if fps else f), now
            ringkas = sorted((d[0], letak(d[3], W, H)) for d in dets)
            if ringkas != lama:                               # terminal: hanya dicetak kalau hasilnya berubah
                print(f"[{n:4d}] {teks_hasil(dets, W, H)}", flush=True)
                lama = ringkas
            if stream:
                stream.status = teks_hasil(dets, W, H)
                if stream.ditonton:
                    stream.update(gambar(frame, dets, [f"{fps:.1f} gambar/detik | {uji.waktu()}"]))
    except KeyboardInterrupt:
        pass
    finally:
        kamera.close()
        if stream:
            stream.close()
        print(f"\nRINGKASAN dari {n} gambar:")
        for nama, (k, s) in sorted(catat.items(), key=lambda x: -x[1][0]):
            print(f"  {nama:14s} terdeteksi di {k:4d} gambar ({100 * k / max(n, 1):3.0f} %), rata-rata keyakinan {s / k:.2f}")
        if not catat:
            print("  tidak ada yang terdeteksi")


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
