"""
Pelacak ringan di antara deteksi YOLO: TEMPLATE MATCHING (cv2.matchTemplate, tanpa model AI).

  YOLO menemukan daun  -> potongan gambar daun disimpan sebagai TEMPLATE
  frame berikutnya     -> template dicari hanya di sekitar posisi terakhir (jendela pencarian kecil)
  skor kemiripan < TEMPLATE_SKOR_MIN -> daun dianggap hilang, frame berikutnya YOLO dipakai lagi

Di Pi 3 satu pencarian hanya beberapa milidetik (YOLO ratusan milidetik), jadi posisi daun bisa diperbarui
jauh lebih sering. Template tidak diubah-ubah di antara deteksi YOLO supaya kotak tidak "melantur" pelan-pelan.
"""
import cv2

import config as C


class PelacakTemplate:
    def __init__(self):
        self.template = None
        self.box = None          # (x1, y1, x2, y2) posisi terakhir
        self.skor = 0.0

    @property
    def aktif(self):
        return self.template is not None

    def mulai(self, gray, box):
        """Simpan template dari kotak daun hasil YOLO."""
        H, W = gray.shape[:2]
        x1, y1, x2, y2 = (int(round(v)) for v in box)
        x1, y1, x2, y2 = max(0, x1), max(0, y1), min(W, x2), min(H, y2)
        if x2 - x1 < C.TEMPLATE_UKURAN_MIN or y2 - y1 < C.TEMPLATE_UKURAN_MIN:
            self.hentikan()                       # daun terlalu kecil di gambar: template tidak bisa dipercaya
            return False
        self.template = gray[y1:y2, x1:x2].copy()
        if float(self.template.std()) < 6.0:      # gambar polos (tanpa tekstur): template matching tidak bisa dipercaya
            self.hentikan()
            return False
        self.box, self.skor = (x1, y1, x2, y2), 1.0
        return True

    def hentikan(self):
        self.template, self.box, self.skor = None, None, 0.0

    def cari(self, gray, radius=None):
        """Cari template di sekitar posisi terakhir. Mengembalikan kotak baru atau None (hilang).
        radius: jarak pencarian (piksel); bawaan TEMPLATE_RADIUS_PX."""
        if self.template is None:
            return None
        H, W = gray.shape[:2]
        th, tw = self.template.shape[:2]
        x1, y1, x2, y2 = self.box
        m = int(C.TEMPLATE_RADIUS_PX if radius is None else radius)
        sx1, sy1 = max(0, x1 - m), max(0, y1 - m)
        sx2, sy2 = min(W, x2 + m), min(H, y2 + m)
        if sx2 - sx1 < tw or sy2 - sy1 < th:      # daun sudah keluar dari tepi gambar
            self.hentikan()
            return None
        hasil = cv2.matchTemplate(gray[sy1:sy2, sx1:sx2], self.template, cv2.TM_CCOEFF_NORMED)
        _, skor, _, (px, py) = cv2.minMaxLoc(hasil)
        self.skor = float(skor)
        if skor < C.TEMPLATE_SKOR_MIN:
            self.hentikan()
            return None
        self.box = (sx1 + px, sy1 + py, sx1 + px + tw, sy1 + py + th)
        return self.box
