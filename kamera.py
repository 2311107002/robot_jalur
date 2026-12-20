"""
Webcam USB (Logitech C270) dibaca terus di thread sendiri: read() selalu memberi frame TERBARU.
Tanpa ini, OpenCV menyimpan frame lama di antrean dan servo bereaksi pada gambar yang sudah basi.

  python kamera.py      # cek webcam terbuka + FPS asli
"""
import glob
import os
import re
import threading
import time

import cv2

BUKAN_KAMERA = ("bcm2835", "rpivid", "unicam", "pispbe", "rp1-cfe")   # perangkat video bawaan Pi, bukan webcam


def _daftar():
    out = []
    for d in glob.glob("/sys/class/video4linux/video*"):
        m = re.search(r"video(\d+)$", d)
        try:
            nama = open(os.path.join(d, "name")).read().strip()
        except OSError:
            nama = "?"
        if m and not nama.lower().startswith(BUKAN_KAMERA):
            out.append(int(m.group(1)))
    return sorted(out)


def buka(index, w, h, fps=30):
    for i in [index] + [i for i in _daftar() if i != index]:
        cap = cv2.VideoCapture(i, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            continue
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        for _ in range(10):
            ok, f = cap.read()
            if ok and f is not None:
                print(f"Kamera: /dev/video{i} {f.shape[1]}x{f.shape[0]}", flush=True)
                if i != index:
                    print(f"  (CAMERA_INDEX={index} gagal; isi CAMERA_INDEX = {i} di config.py)", flush=True)
                return cap
        cap.release()
    raise RuntimeError("Webcam tidak bisa dibuka. Cek kabel USB (lsusb), izin (sudo usermod -aG video $USER), "
                       "atau program lain yang memakai kamera (sudo fuser -v /dev/video*).")


class Kamera:
    def __init__(self, index, w, h, fps=30, sumber=None):
        self.file = sumber is not None
        self.cap = cv2.VideoCapture(str(sumber)) if self.file else buka(index, w, h, fps)
        self.t, self.jalan = 0.0, True
        self.lock = threading.Lock()
        # file video dibaca secepat FPS aslinya (seperti webcam), bukan secepat mungkin
        self.jeda_file = 1.0 / (self.cap.get(cv2.CAP_PROP_FPS) or 30.0) if self.file else 0.0
        if not self.file:
            threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.jalan:
            with self.lock:
                ok = self.cap.grab()              # ambil saja (murah); decode hanya saat read()
                if ok:
                    self.t = time.monotonic()
            time.sleep(0.001 if ok else 0.05)

    def read(self, lebih_baru_dari=0.0, timeout=2.0):
        """Frame yang diambil SETELAH waktu lebih_baru_dari (mis. setelah servo selesai bergerak)."""
        if self.file:
            tunggu = self.t + self.jeda_file - time.monotonic()
            if tunggu > 0:
                time.sleep(tunggu)
            ok, f = self.cap.read()
            self.t = time.monotonic()
            return f if ok else None
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self.lock:
                if self.t > lebih_baru_dari:
                    ok, f = self.cap.retrieve()
                    if ok and f is not None:
                        return f
            time.sleep(0.005)
        return None

    def close(self):
        self.jalan = False
        self.cap.release()


if __name__ == "__main__":
    import config as C
    k = Kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS)
    n, t0, t = 0, time.monotonic(), 0.0
    while time.monotonic() - t0 < 5:
        if k.read(t) is not None:
            n, t = n + 1, k.t
    print(f"FPS webcam: {n / 5:.1f}")
    k.close()
