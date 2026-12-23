"""
5 KOLOM VERTIKAL + 1 KOTAK TENGAH (logika dari tracking_daun, dipakai otak.py, main.py, kalibrasi_servo.py).

  | kolom 1 | kolom 2 | kolom 3 | kolom 4 | kolom 5 |
  |  luar   |  dalam  | [kotak] |  dalam  |  luar   |

  Tahap 1: daun di kolom 1/2/4/5 -> HANYA pan bergerak ke arah kolom tengah
           (kolom luar: LANGKAH_KOLOM_LUAR derajat, kolom dalam: LANGKAH_KOLOM_DALAM derajat)
  Tahap 2: daun di kolom 3 -> pan (LANGKAH_HALUS) dan tilt (LANGKAH_DERAJAT) menggeser daun ke KOTAK TENGAH
  Daun di dalam kotak tengah -> TERKUNCI. Besar langkah tetap per kolom: TANPA sistem kendali P/PID.
"""
import cv2

import config as C


# --- 3 KOTAK KERUK: daun yang masuk ke sini langsung diserok (maju lurus, tanpa mengunci / mendekat dulu).
# Nilai bawaan ini dipakai kalau belum ada di config.py.
for _k, _v in (("KERUK_LANGSUNG", True),       # False = cara lama: kunci di kotak tengah, dekati, baru serok
               ("KERUK_KOLOM", (2, 4)),        # kotak dari kolom 2 sampai kolom 4
               ("KERUK_ZONA_ATAS", 0.35)):     # tepi atas kotak (0 = atas gambar, 1 = bawah). Tepi bawah = bawah gambar
    if not hasattr(C, _k):
        setattr(C, _k, _v)


def di_kolom_keruk(box, W, H):
    a, b = C.KERUK_KOLOM
    return a <= kolom_dari_x((box[0] + box[2]) / 2, W, H) <= b


def di_kotak_keruk(box, W, H):
    """Titik tengah box (x1, y1, x2, y2) ada di dalam 3 kotak keruk?"""
    return di_kolom_keruk(box, W, H) and (box[1] + box[3]) / 2 >= C.KERUK_ZONA_ATAS * H


def zona(W, H):
    """(lebar_kolom, jumlah_kolom, kotak_tengah (x1, y1, x2, y2))."""
    n = int(getattr(C, "JUMLAH_KOLOM", 5))
    lk = W / n
    kw = lk * float(getattr(C, "KOTAK_TENGAH_LEBAR", 0.6))
    kh = H * float(getattr(C, "KOTAK_TENGAH_TINGGI", 0.30))
    return lk, n, (W / 2 - kw / 2, H / 2 - kh / 2, W / 2 + kw / 2, H / 2 + kh / 2)


def kolom_dari_x(x, W, H):
    lk, n, _ = zona(W, H)
    return min(n, max(1, int(x // lk) + 1))


def kolom_tengah():
    return int(getattr(C, "JUMLAH_KOLOM", 5)) // 2 + 1


def tentukan_langkah(box, W, H):
    """box (x1, y1, x2, y2) -> (dpan, dtilt, keterangan, kolom, jenis_langkah)."""
    x1, y1, x2, y2 = box
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    lk, n, (kx1, ky1, kx2, ky2) = zona(W, H)
    kol, tengah = kolom_dari_x(cx, W, H), kolom_tengah()
    arah_kanan = 1.0 if C.PAN_TAMBAH_KE_KANAN else -1.0
    arah_atas = 1.0 if C.TILT_TAMBAH_KE_ATAS else -1.0
    if kol != tengah:                                        # tahap 1: pan saja
        jauh = abs(kol - tengah) >= 2
        step = float(C.LANGKAH_KOLOM_LUAR if jauh else C.LANGKAH_KOLOM_DALAM)
        dpan = step * arah_kanan * (1 if kol > tengah else -1)
        sisi = "kanan" if kol > tengah else "kiri"
        return dpan, 0.0, f"kolom {kol} ({sisi} {'jauh' if jauh else 'dekat'}) -> kolom tengah", kol, \
            ("luar" if jauh else "dalam")
    dpan = dtilt = 0.0                                       # tahap 2: ke kotak tengah
    ket = []
    if cx > kx2:
        dpan = float(C.LANGKAH_HALUS) * arah_kanan
        ket.append("kanan")
    elif cx < kx1:
        dpan = -float(C.LANGKAH_HALUS) * arah_kanan
        ket.append("kiri")
    if cy < ky1:                                             # sumbu y gambar bertambah ke BAWAH
        dtilt = float(C.LANGKAH_DERAJAT) * arah_atas
        ket.append("atas")
    elif cy > ky2:
        dtilt = -float(C.LANGKAH_DERAJAT) * arah_atas
        ket.append("bawah")
    if ket:
        return dpan, dtilt, f"kolom tengah -> kotak tengah ({'-'.join(ket)})", kol, "halus"
    return 0.0, 0.0, "TERKUNCI di kotak tengah", kol, "kunci"


def gambar_kolom(frame, kol_aktif=None, terkunci=False, y_atas=0, garis_halangan=None):
    """Garis 5 kolom, nomor kolom, kotak keruk (atau kotak tengah). frame sudah dalam ukuran tampilan.
    terkunci True -> semua kotak hijau; daftar nomor kolom -> hanya kotak di kolom itu yang hijau."""
    h, w = frame.shape[:2]
    lk, n, (kx1, ky1, kx2, ky2) = zona(w, h)
    tengah = kolom_tengah()
    if kol_aktif is not None:
        cv2.rectangle(frame, (int((kol_aktif - 1) * lk), y_atas + 1), (int(kol_aktif * lk) - 1, h - 1),
                      (0, 220, 255), 2)
    for k in range(1, n):
        tebal = 2 if k in (tengah - 1, tengah) else 1
        cv2.line(frame, (int(k * lk), y_atas), (int(k * lk), h), (200, 200, 200), tebal)
    for k in range(1, n + 1):
        cv2.putText(frame, str(k), (int((k - 0.5) * lk) - 6, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 220, 255) if k == kol_aktif else (200, 200, 200), 2, cv2.LINE_AA)
    if C.KERUK_LANGSUNG:
        hijau = terkunci if isinstance(terkunci, (list, tuple, set)) else range(1, n + 1) if terkunci else ()
        for k in sorted(range(C.KERUK_KOLOM[0], C.KERUK_KOLOM[1] + 1), key=lambda k: k in hijau):   # hijau paling atas
            cv2.rectangle(frame, (int((k - 1) * lk) + 3, max(y_atas, int(C.KERUK_ZONA_ATAS * h))),
                          (int(k * lk) - 3, h - 4), (0, 255, 0) if k in hijau else (255, 255, 255), 2)
    else:
        cv2.rectangle(frame, (int(kx1), int(ky1)), (int(kx2), int(ky2)), (0, 255, 0) if terkunci else (255, 255, 255), 2)
    cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 16, 1)
    if garis_halangan is not None:                           # batas "dekat" untuk halangan (garis putus merah)
        y = int(garis_halangan * h)
        for x in range(0, w, 16):
            cv2.line(frame, (x, y), (x + 8, y), (0, 0, 255), 1)
    return frame
