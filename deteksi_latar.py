"""
DETEKSI DI THREAD TERPISAH: daun + mark (model custom) dan Manusia + Object (COCO).

Loop utama tidak pernah menunggu YOLO (ratusan ms di Pi 3): ia mengirim frame kalau pekerja sedang
menganggur, lalu tetap jalan. Hasil diambil begitu selesai, lengkap dengan WAKTU frame itu diambil, supaya
otak.py tahu apakah hasil itu sudah "segar" (diambil setelah robot / servo berhenti bergerak).

Mode (diatur otak.py sesuai keadaan robot):
  "jelajah" : model cari (kecil, cepat) untuk daun+mark  + COCO untuk halangan
  "kunci"   : model utama untuk daun+mark saja (robot diam, servo mengunci)
  "dekati"  : model utama untuk mark                  + COCO (robot mendekati mark)
  "aman"    : COCO saja (menghindar)
NCNN melepas kunci Python (GIL) saat menghitung, jadi loop utama tetap berjalan selama YOLO bekerja.
"""
import threading
import time
from pathlib import Path

import cv2

import config as C
from deteksi import NcnnYolo

HERE = Path(__file__).resolve().parent
MODE = {"jelajah": ("cari", True), "kunci": ("utama", False), "dekati": ("utama", True), "aman": (None, True)}


def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u > 0 else 0.0


class Detektor:
    """Model custom (daun, mark) utama + cari, dan COCO. Mengembalikan dict daftar kotak per label."""

    def __init__(self, threads=None):
        th = int(threads or C.THREADS)
        self.utama = NcnnYolo(HERE / C.MODEL_DIR, th)
        self.cari = self.utama
        if getattr(C, "MODEL_CARI_DIR", None):
            if (HERE / C.MODEL_CARI_DIR / "model.ncnn.param").exists():
                self.cari = NcnnYolo(HERE / C.MODEL_CARI_DIR, th)
            else:
                print(f"PERINGATAN: {C.MODEL_CARI_DIR} tidak ada -> menjelajah memakai model utama", flush=True)
        self.coco = None
        if getattr(C, "COCO_MODEL", None):
            if (HERE / C.COCO_MODEL / "model.ncnn.param").exists():
                self.coco = NcnnYolo(HERE / C.COCO_MODEL, th)
            else:
                print(f"PERINGATAN: {C.COCO_MODEL} tidak ada -> TIDAK ADA penghindaran halangan!", flush=True)
        for m, nama in ((self.utama, "MODEL_DIR"), (self.cari, "MODEL_CARI_DIR")):
            if "daun" not in m.names.values() or "mark" not in m.names.values():
                raise RuntimeError(f"{nama} harus punya kelas 'daun' dan 'mark' (sekarang: {list(m.names.values())})")
        self.id_daun = {id(m): next(k for k, v in m.names.items() if v == "daun") for m in (self.utama, self.cari)}
        self.id_mark = {id(m): next(k for k, v in m.names.items() if v == "mark") for m in (self.utama, self.cari)}
        if self.coco:
            names = self.coco.names
            self.coco_person = next(k for k, v in names.items() if v == "person")
            tdk = set(C.COCO_OBJECT_CLASSES) - set(names.values())
            if tdk:
                raise RuntimeError(f"Nama kelas COCO tidak dikenal di COCO_OBJECT_CLASSES: {tdk}")
            self.coco_obj = [k for k, v in names.items() if v in C.COCO_OBJECT_CLASSES]

    def __call__(self, frame, mode="jelajah"):
        jenis, pakai_coco = MODE[mode]
        h = {"daun": [], "mark": [], "Manusia": [], "Object": [], "ms": {}}
        if jenis:
            m = self.cari if jenis == "cari" else self.utama
            idd, idm = self.id_daun[id(m)], self.id_mark[id(m)]
            conf = min(C.CONF_DAUN, C.CONF_MARK)
            for c, s, *b in m(frame, conf, C.IOU_NMS, classes=[idd, idm]):
                if c == idd and s >= C.CONF_DAUN:
                    h["daun"].append((s, *b))
                elif c == idm and s >= C.CONF_MARK:
                    h["mark"].append((s, *b))
            h["ms"][jenis] = m.last_ms
        if pakai_coco and self.coco:
            for c, s, *b in self.coco(frame, C.CONF_COCO, C.IOU_NMS, classes=[self.coco_person] + self.coco_obj):
                label = "Manusia" if c == self.coco_person else "Object"
                if label == "Object" and any(_iou(b, mk[1:]) > 0.3 for mk in h["mark"]):
                    continue                          # mark (botol) kadang terbaca benda COCO -> buang
                h[label].append((s, *b))
            h["ms"]["coco"] = self.coco.last_ms
        # daun di sekitar mark = tumpukan yang sudah dibuang -> diabaikan
        f = float(getattr(C, "ABAIKAN_DAUN_DEKAT_MARK", 1.0))
        if f > 0 and h["mark"]:
            def dekat_mark(d):
                cx, cy = (d[1] + d[3]) / 2, (d[2] + d[4]) / 2
                for _, x1, y1, x2, y2 in h["mark"]:
                    mw, mh = x2 - x1, y2 - y1
                    if x1 - f * mw <= cx <= x2 + f * mw and y1 <= cy <= y2 + f * mh:
                        return True
                return False
            h["daun"] = [d for d in h["daun"] if not dekat_mark(d)]
        return h


class DeteksiLatar:
    def __init__(self, detektor):
        self.det = detektor
        self.mode = "jelajah"
        self._cv = threading.Condition()
        self._tugas = None
        self._hasil = None
        self._jalan = True
        self.sibuk = False
        self.ms = {}
        threading.Thread(target=self._loop, daemon=True).start()

    def kirim(self, frame, t_frame):
        """Mulai deteksi pada frame ini kalau sedang menganggur. True kalau diterima."""
        with self._cv:
            if self.sibuk:
                return False
            self.sibuk = True
            self._tugas = (frame, t_frame, self.mode)
            self._cv.notify()
        return True

    def ambil(self):
        """Hasil baru (dict) atau None. Kunci: daun, mark, Manusia, Object (list (conf, x1, y1, x2, y2)),
        t_frame, mode, gray (gambar abu-abu frame itu, untuk template), W, H."""
        with self._cv:
            h, self._hasil = self._hasil, None
        return h

    def _loop(self):
        while True:
            with self._cv:
                while self._tugas is None and self._jalan:
                    self._cv.wait()
                if not self._jalan:
                    return
                frame, t_frame, mode = self._tugas
                self._tugas = None
            try:
                h = self.det(frame, mode)
            except Exception as e:                    # jangan sampai thread mati diam-diam
                print("ERROR deteksi:", e, flush=True)
                h = {"daun": [], "mark": [], "Manusia": [], "Object": [], "ms": {}}
            h.update(t_frame=t_frame, mode=mode, gray=cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY),
                     H=frame.shape[0], W=frame.shape[1], t_selesai=time.monotonic())
            with self._cv:
                for k, v in h["ms"].items():
                    self.ms[k] = 0.7 * self.ms[k] + 0.3 * v if k in self.ms else v
                self._hasil = h
                self.sibuk = False

    def close(self):
        with self._cv:
            self._jalan = False
            self._cv.notify()
