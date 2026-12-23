"""
OTAK ROBOT (state machine)

  JALAN ──(akhir jalur)──► BELOK ──► JALAN (jalur berikutnya, 1..9 lalu ulang)
    │
    ├─ halangan (Manusia/Object) dekat di jalur depan ──► HINDAR ──► KEMBALI ke garis jalur ──► JALAN
    │     putar menjauh 30° sampai jalur depan BEBAS selama HINDAR_BEBAS_S, maju, lalu kembali ke garis
    │
    ├─ daun masuk 3 kotak keruk (kolom 2-4, KERUK_LANGSUNG) ──► KERUK maju KERUK_S detik ──► KEMBALI ──► JALAN
    │     daun di kolom 1 / 5 ──► badan berputar sampai daun masuk kotak ──► KERUK
    │
    ├─ cara lama (KERUK_LANGSUNG = False): daun terlihat ──► KUNCI (robot diam, servo 5 kolom membawa daun ke kotak tengah, langkah dihitung)
    │     ──► servo kembali ke posisi default ──► PUTAR badan sebesar sudut pan ──► KERUK maju KERUK_S detik
    │     ──► MEMBAWA = True ──► KEMBALI ke garis jalur ──► JALAN  (boleh menyerok lagi sebelum ketemu mark)
    │
    └─ MEMBAWA dan mark terlihat ──► KUNCI mark ──► putar badan ──► DEKATI mark selangkah demi selangkah
          ──► BUANG (maju-mundur BUANG_ULANG kali, mundur) ──► MEMBAWA = False ──► KEMBALI ──► JALAN

Robot hanya mengingat NOMOR jalur dan posisinya sendiri (odometri), tidak mengingat letak mark.
Mark tidak pernah didekati sebelum robot MEMBAWA daun.
"""
import math
import time

import config as C
from servo import POSISI_PAN, POSISI_TILT
import gerak as G
from jalur import arah_ke, beda_arah
from kendali import buat_pengendali, ke_perintah
from kolom import di_kolom_keruk, di_kotak_keruk, kolom_dari_x, kolom_tengah, tentukan_langkah


def jarak_lantai(cy, H, tunduk_deg=0.0):
    """Perkiraan jarak mendatar (cm) ke benda di lantai yang tampak di baris cy, kamera menunduk tunduk_deg.
    None kalau di atas / dekat garis datar (terlalu jauh untuk diperkirakan)."""
    W = H * C.FRAME_W / C.FRAME_H
    f = math.hypot(W, H) / 2 / math.tan(math.radians(C.CAM_DFOV_DEG / 2))
    sudut = tunduk_deg + math.degrees(math.atan((cy - H / 2) / f))     # derajat di bawah garis datar
    if sudut <= 1.0:
        return None
    return C.CAM_TINGGI_CM / math.tan(math.radians(sudut))


def sudut_x(cx, W, H):
    """Sudut mendatar (derajat) titik cx dari tengah gambar, + = kanan. Error untuk sistem kendali arah."""
    f = math.hypot(W, H) / 2 / math.tan(math.radians(C.CAM_DFOV_DEG / 2))
    return math.degrees(math.atan((cx - W / 2) / f))


def tunduk_servo(tilt):
    """Derajat kamera menunduk dari posisi default (TILT_RUMAH dianggap datar)."""
    return (POSISI_TILT - tilt) if C.TILT_TAMBAH_KE_ATAS else (tilt - POSISI_TILT)


def ada_coco(h):
    """Hasil ini memuat deteksi halangan (COCO)? Hasil tanpa COCO tidak boleh dianggap 'jalur bebas'."""
    return h is not None and "coco" in h.get("ms", {})


def halangan_dekat(h):
    """Kotak Manusia/Object terdekat yang dekat (tepi bawah rendah di gambar) dan berada di jalur depan."""
    W, H = h["W"], h["H"]
    n = int(getattr(C, "JUMLAH_KOLOM", 5))
    a, b = C.HALANGAN_KOLOM
    xa, xb = (a - 1) * W / n, b * W / n
    calon = []
    for label in ("Manusia", "Object"):
        for s, x1, y1, x2, y2 in h.get(label, []):
            if y2 >= C.HALANGAN_Y_BAWAH * H and x2 > xa and x1 < xb:
                calon.append((y2, label, (x1, y1, x2, y2)))
    return max(calon) if calon else None


class Pengunci:
    """Servo pan-tilt membawa daun / mark ke kotak tengah (5 kolom, langkah tetap, tanpa P/PID).
    Template matching tiap frame + hasil YOLO latar memperbarui template (seperti tracking_daun)."""

    def __init__(self, target, servo, pelacak, t_segar, clock, pakai_template=True, petunjuk=None):
        self.target, self.servo, self.pelacak, self.clock = target, servo, pelacak, clock
        self.petunjuk = petunjuk              # (x_tengah, W) tempat target terakhir terlihat saat robot berjalan
        self.cari_petunjuk = 0
        self.pakai_template = pakai_template  # False: tiap langkah menunggu YOLO segar (dipakai untuk mark)
        self.t_mulai = clock()
        self.t_siap = t_segar                 # frame lebih tua dari ini diabaikan (robot / servo masih bergerak)
        self.t_lihat = self.t_mulai
        self.stabil = 0
        self.yolo_gagal = 0
        self.hitung = {"luar": 0, "dalam": 0, "halus": 0}
        self.ket, self.box, self.kolom = "menunggu deteksi segar", None, None
        pelacak.hentikan()

    def langkah(self, gray, t_frame, hasil):
        """'proses' | 'terkunci' | 'batas' (daun di luar jangkauan servo) | 'hilang'."""
        now = self.clock()
        if now - self.t_mulai > C.KUNCI_MAKS_S:
            self.ket = "terlalu lama"
            return "hilang"
        H, W = gray.shape[:2]
        box = None
        if hasil is not None and hasil["t_frame"] >= self.t_siap:
            calon = [k[1:] for k in hasil[self.target]]
            if calon:
                self.yolo_gagal = 0
                if self.pelacak.box is not None:
                    bx, by = (self.pelacak.box[0] + self.pelacak.box[2]) / 2, (self.pelacak.box[1] + self.pelacak.box[3]) / 2
                    d = min(calon, key=lambda k: ((k[0] + k[2]) / 2 - bx) ** 2 + ((k[1] + k[3]) / 2 - by) ** 2)
                else:
                    d = max(calon, key=lambda k: (k[2] - k[0]) * (k[3] - k[1]))
                lama = (self.pelacak.template, self.pelacak.box)
                if not self.pakai_template:
                    box = tuple(d)
                elif self.pelacak.mulai(hasil["gray"], d):        # template dari frame tempat YOLO melihat
                    if t_frame >= self.t_siap:
                        box = self.pelacak.cari(gray, radius=2 * C.TEMPLATE_RADIUS_PX)
                    if box is None and lama[0] is not None:
                        self.pelacak.template, self.pelacak.box = lama
                    elif box is None:
                        self.pelacak.box = tuple(d)
                else:
                    box = tuple(d)                                 # terlalu kecil untuk template: pakai kotak YOLO
            else:
                self.yolo_gagal += 1
                if self.yolo_gagal >= 2:
                    self.pelacak.hentikan()
                # belum pernah terlihat sejak berhenti: menoleh ke arah tempat target terakhir terlihat
                if self.box is None and self.petunjuk and self.cari_petunjuk < 3:
                    x, Wp = self.petunjuk
                    if abs(x - Wp / 2) > Wp * 0.15:
                        arah = (1 if x > Wp / 2 else -1) * (1 if C.PAN_TAMBAH_KE_KANAN else -1)
                        if self.servo.geser(arah * C.LANGKAH_KOLOM_LUAR, 0):
                            self.cari_petunjuk += 1
                            self.t_siap = now + C.JEDA_SETELAH_GERAK_S
                            self.t_lihat = now
                            self.ket = f"mencari {self.target} ke arah terakhir terlihat ({self.cari_petunjuk}/3)"
        if box is None and self.pakai_template and self.pelacak.aktif and t_frame >= self.t_siap:
            box = self.pelacak.cari(gray)
        if box is None:
            if now - self.t_lihat > C.KUNCI_HILANG_S:
                self.ket = f"{self.target} hilang"
                return "hilang"
            return "proses"
        self.t_lihat, self.box = now, box
        if C.KERUK_LANGSUNG and self.target == "daun":             # kamera diam: cukup masuk salah satu dari 3 kotak
            self.kolom = kolom_dari_x((box[0] + box[2]) / 2, W, H)
            if not di_kolom_keruk(box, W, H):
                self.ket = f"daun di kolom {self.kolom}"
                return "batas"
            self.ket = "TERKUNCI di kotak keruk"
            return "terkunci"
        dpan, dtilt, self.ket, self.kolom, jenis = tentukan_langkah(box, W, H)
        if getattr(self.servo, "mati", False) and jenis != "kunci":     # servo dimatikan: badan robot yang membidik
            if self.kolom != kolom_tengah():
                return "batas"
            jenis, self.ket = "kunci", f"{self.target} di kolom tengah"
        if jenis == "kunci":
            self.stabil += 1
            return "terkunci" if self.stabil >= C.KUNCI_STABIL else "proses"
        self.stabil = 0
        if self.servo.geser(dpan, dtilt):
            self.hitung[jenis] += 1
            self.t_siap = now + C.JEDA_SETELAH_GERAK_S
            if not self.pakai_template:
                self.box = None
        elif dpan:                                                 # pan sudah di batas: badan robot harus berputar
            return "batas"
        else:                                                      # hanya tilt yang mentok: arah (pan) sudah lurus
            self.ket = "TERKUNCI (tilt di batas)"
            return "terkunci"
        return "proses"

    def perkiraan_jarak(self, H):
        """Jarak mendatar ke daun (cm) dari sudut tilt + posisi daun di gambar + tinggi kamera. None = tak diketahui."""
        if self.box is None:
            return None
        d = jarak_lantai((self.box[1] + self.box[3]) / 2, H, tunduk_servo(self.servo.sudut[1]))
        return None if d is None else min(d, C.KERUK_JARAK_MAKS_CM)

    def ringkasan(self):
        h = self.hitung
        return f"langkah kolom: luar x{h['luar']}, dalam x{h['dalam']}, halus x{h['halus']}"


class Otak:
    def __init__(self, gerak, servo, jalur, latar, pelacak, clock=time.monotonic):
        self.g, self.servo, self.jalur, self.latar, self.pelacak = gerak, servo, jalur, latar, pelacak
        self.clock = clock
        self.membawa, self.muatan = False, 0
        self.total_keruk, self.total_buang = 0, 0
        self.abaikan_daun_sampai = 0.0
        self.status, self.peristiwa = "", []
        self.pengunci = None
        self.hasil = None                      # hasil deteksi terakhir (untuk tampilan)
        self.hindar_arah = None                # arah menghindar dipertahankan sampai kembali ke jalur
        self.pid = buat_pengendali()           # sistem kendali arah badan (None = TANPA)
        self.kendali_terakhir = None           # suku e, P, I, D, u frame ini (untuk log), None = tidak aktif
        self._kendali_aktif = False
        self.t_frame_akhir = 0.0               # waktu frame dari hasil deteksi terakhir
        self.g.syarat_langkah = self._sudah_lihat
        self._masuk("JALAN")

    # ---------------- bantuan
    def catat(self, teks):
        x, y, th = self.g.pose()
        baris = f"[jalur {self.jalur.nomor}] {teks}   (x {x:.0f}, y {y:.0f}, arah {th:.0f}°)"
        self.peristiwa.append((self.clock(), baris))
        self.peristiwa = self.peristiwa[-50:]
        print(baris, flush=True)

    def _masuk(self, state, **kw):
        self.state, self.t_masuk, self.tahap = state, self.clock(), None
        self.kw = kw
        self.konf_daun = self.konf_mark = 0
        {"JALAN": self._mulai_jalan, "BELOK": self._mulai_belok, "HINDAR": self._mulai_hindar,
         "KEMBALI": self._mulai_kembali, "KUNCI": self._mulai_kunci, "KERUK": self._mulai_keruk,
         "DEKATI": self._mulai_dekati, "BUANG": self._mulai_buang, "TUNGGU": lambda: None}[state]()

    def _sudah_lihat(self):
        """Dipakai gerak.py saat jalan-berhenti: boleh maju lagi? Harus sudah ada hasil YOLO dari gambar yang diam,
        dan kalau baru sekali melihat daun / mark, tunggu dulu sampai pasti."""
        if self.t_frame_akhir < self.g.t_diam + C.JEDA_KAMERA_S:
            return False
        return not (0 < self.konf_daun < C.DAUN_KONFIRMASI or 0 < self.konf_mark < C.MARK_KONFIRMASI)

    def _segar_sejak(self):
        """Waktu minimal frame yang boleh dipakai setelah robot berhenti."""
        return max(self.t_masuk, self.g.t_diam + C.JEDA_KAMERA_S)

    # ---------------- JALAN / BELOK
    def _mulai_jalan(self):
        self.latar.mode = "jelajah"
        self.servo.rumah()
        x, y, _ = self.g.pose()
        tempuh, sisa, simpang = self.jalur.posisi(x, y)
        if abs(simpang) > C.TOLERANSI_GARIS_CM and sisa > 5:      # terlalu jauh dari garis -> kembali dulu
            self._masuk("KEMBALI", lihat=C.KEMBALI_LIHAT_DEPAN_CM)
            return
        self.hindar_arah = None
        if sisa <= 2:
            self._masuk("BELOK")
            return
        self.g.jalankan(G.maju_cm(sisa, "jelajah"))
        self.status = f"JALAN jalur {self.jalur.nomor}: sisa {sisa:.0f} cm"

    def _jalan(self, hasil):
        x, y, _ = self.g.pose()
        _, sisa, _ = self.jalur.posisi(x, y)
        self.status = f"JALAN jalur {self.jalur.nomor}: sisa {max(0, sisa):.0f} cm" + \
                      (f" | MEMBAWA {self.muatan} kerukan" if self.membawa else "")
        if not self.g.sibuk:
            self._masuk("BELOK")
            return
        if hasil is None or hasil["t_frame"] < self.t_masuk:
            return
        hal = halangan_dekat(hasil)
        if hal:
            self.g.stop()
            self.catat(f"{hal[1]} di jalur depan -> HINDAR")
            self._masuk("HINDAR", kotak=hal[2], W=hasil["W"])
            return
        self._cek_daun_mark(hasil)

    def _cek_daun_mark(self, hasil):
        """Dipakai saat JALAN dan saat KEMBALI ke garis: daun (dekat) / mark (hanya kalau MEMBAWA) -> KUNCI.
        True kalau robot berhenti untuk mengunci."""
        if not hasil.get("ms") or not any(k in hasil["ms"] for k in ("cari", "utama")):
            return False                          # hasil tanpa model daun/mark (mode aman)
        if C.JELAJAH_BERHENTI_S > 0 and self.g.bergerak_pada(hasil["t_frame"]):
            return False                          # gambar saat robot bergerak kabur -> tidak dihitung
        now = self.clock()
        if C.KERUK_LANGSUNG:                      # daun setinggi 3 kotak keruk (kolom 1 / 5: badan berputar dulu)
            dekat = [d for d in hasil["daun"] if (d[2] + d[4]) / 2 >= C.KERUK_ZONA_ATAS * hasil["H"]]
        else:
            tunduk = tunduk_servo(self.servo.sudut[1])
            dekat = [d for d in hasil["daun"]
                     if (jarak_lantai((d[2] + d[4]) / 2, hasil["H"], tunduk) or 1e9) <= C.DAUN_JARAK_MAKS_CM]
        self.konf_daun = self.konf_daun + 1 if (dekat and now >= self.abaikan_daun_sampai) else 0
        self.konf_mark = self.konf_mark + 1 if (self.membawa and hasil["mark"]) else 0
        daun_siap = self.konf_daun >= C.DAUN_KONFIRMASI
        mark_siap = self.konf_mark >= C.MARK_KONFIRMASI
        if daun_siap and mark_siap:
            if C.PRIORITAS_SAAT_MEMBAWA == "mark":
                daun_siap = False
            else:
                mark_siap = False
        if daun_siap or mark_siap:
            target = "daun" if daun_siap else "mark"
            calon = dekat if daun_siap else hasil["mark"]
            _, x1, y1, x2, y2 = max(calon, key=lambda k: (k[3] - k[1]) * (k[4] - k[2]))
            self.g.stop()
            if daun_siap and C.KERUK_LANGSUNG:
                masuk = [d for d in dekat if di_kotak_keruk(d[1:], hasil["W"], hasil["H"])]
                if masuk:
                    self._keruk_langsung(kolom_dari_x((masuk[0][1] + masuk[0][3]) / 2, hasil["W"], hasil["H"]))
                    return True
            alat = "badan robot" if getattr(self.servo, "mati", False) else "servo"
            self.catat(f"{target} terlihat -> robot berhenti, {alat} mengunci {target}")
            self._masuk("KUNCI", target=target, petunjuk=((x1 + x2) / 2, hasil["W"]))
            return True
        return False

    def _keruk_langsung(self, kolom):
        """Daun sudah di dalam 3 kotak: maju lurus menyerok KERUK_S detik."""
        self.catat(f"daun masuk kotak keruk (kolom {kolom}) -> langsung menyerok {C.KERUK_S:.0f} s")
        self.g.jalankan(G.diam(0.2), G.maju_waktu(C.KERUK_S, "keruk"))
        self._masuk("KERUK")

    def _mulai_belok(self):
        lama = self.jalur.nomor
        self.jalur.berikut()
        _, _, th = self.g.pose()
        sudut = beda_arah(th, self.jalur.arah)
        arah = "lurus" if abs(sudut) < 1 else f"belok {'kanan' if sudut >= 0 else 'kiri'} {abs(sudut):.0f}°"
        self.catat(f"jalur {lama} selesai -> {arah} "
                   f"ke jalur {self.jalur.nomor}" + (f" (putaran ke-{self.jalur.putaran + 1})" if self.jalur.nomor == 1 else ""))
        if abs(sudut) >= 1:
            self.g.jalankan(G.putar(sudut), G.diam(C.PUTAR_JEDA_S))
        self.status = f"BELOK ke jalur {self.jalur.nomor}"

    def _belok(self, hasil):
        if not self.g.sibuk:
            self._masuk("JALAN")

    # ---------------- HINDAR
    def _mulai_hindar(self):
        self.latar.mode = "aman"
        self.servo.rumah()
        if self.hindar_arah is None:            # halangan di kiri gambar -> menghindar ke kanan, dan sebaliknya
            x1, _, x2, _ = self.kw["kotak"]
            self.hindar_arah = 1 if (x1 + x2) / 2 < self.kw["W"] / 2 else -1
        self.hindar_total = 0.0
        self._hindar_putar()

    def _hindar_putar(self):
        if self.hindar_total >= C.HINDAR_MAKS_DEG:
            self.g.stop()
            self.tahap, self.t_tahap = "tunggu", self.clock()
            self.catat(f"masih terhalang setelah berputar {self.hindar_total:.0f}° -> menunggu {C.HINDAR_TUNGGU_S:.0f} s")
            return
        sudut = self.hindar_arah * C.HINDAR_LANGKAH_DEG
        self.hindar_total += C.HINDAR_LANGKAH_DEG
        self.g.jalankan(G.putar(sudut), G.diam(C.PUTAR_JEDA_S))
        self.tahap, self.t_bebas = "putar", None

    def _hindar(self, hasil):
        sisi = "kanan" if self.hindar_arah > 0 else "kiri"
        if self.tahap == "tunggu":
            self.status = f"HINDAR: menunggu halangan pergi ({C.HINDAR_TUNGGU_S - (self.clock() - self.t_tahap):.0f} s)"
            if self.clock() - self.t_tahap >= C.HINDAR_TUNGGU_S:
                self.hindar_total, self.tahap, self.t_bebas = 0.0, "cek", None
                self.t_masuk = self.clock()
            return
        if self.tahap == "maju":
            self.status = f"HINDAR: maju menjauh ({sisi})"
            if ada_coco(hasil) and hasil["t_frame"] >= self.t_tahap and halangan_dekat(hasil):
                self.g.stop()
                self.catat("halangan lagi saat maju menjauh -> putar lagi")
                self._hindar_putar()
            elif not self.g.sibuk:
                self.catat(f"selesai menghindar -> kembali ke garis jalur {self.jalur.nomor}")
                self._masuk("KEMBALI", lihat=C.HINDAR_LEWAT_CM)
            return
        if self.g.sibuk:                         # masih berputar
            self.status = f"HINDAR: putar {sisi} (total {self.hindar_total:.0f}°)"
            return
        if self.tahap == "putar":
            self.tahap = "cek"
        segar = max(self.t_masuk, self.g.t_diam + C.JEDA_KAMERA_S)
        if not ada_coco(hasil) or hasil["t_frame"] < segar:
            return
        if halangan_dekat(hasil):
            self.status = f"HINDAR: masih terhalang -> putar {sisi} lagi"
            self._hindar_putar()
            return
        if self.t_bebas is None:
            self.t_bebas = hasil["t_frame"]
        bebas = hasil["t_frame"] - self.t_bebas
        self.status = f"HINDAR: jalur depan bebas {bebas:.1f}/{C.HINDAR_BEBAS_S:.1f} s"
        if bebas >= C.HINDAR_BEBAS_S:
            self.g.jalankan(G.maju_cm(C.HINDAR_MAJU_CM, "jelajah"))
            self.tahap, self.t_tahap = "maju", self.clock()

    # ---------------- KEMBALI ke garis jalur
    def _mulai_kembali(self):
        self.latar.mode = "jelajah"               # halangan + daun/mark tetap dicari saat kembali ke garis
        self.servo.rumah()
        x, y, th = self.g.pose()
        tempuh, sisa, simpang = self.jalur.posisi(x, y)
        lihat = max(float(self.kw.get("lihat", C.KEMBALI_LIHAT_DEPAN_CM)), abs(simpang))
        self.kembali_ke_akhir = tempuh + lihat >= self.jalur.panjang - 5
        tx, ty = self.jalur.akhir if self.kembali_ke_akhir else self.jalur.titik_di_garis(tempuh + lihat)
        jarak = math.hypot(tx - x, ty - y)
        if jarak < 3:
            self.tahap = "hadap"
            self.g.jalankan(G.putar(beda_arah(th, self.jalur.arah)), G.diam(C.PUTAR_JEDA_S))
            return
        sudut = beda_arah(th, arah_ke(x, y, tx, ty))
        self.g.jalankan(*([G.putar(sudut), G.diam(C.PUTAR_JEDA_S)] if abs(sudut) >= 1 else []),
                        G.maju_cm(jarak, "jelajah"))
        self.tahap = "ke_titik"
        self.status = f"KEMBALI ke garis jalur {self.jalur.nomor} ({jarak:.0f} cm)"

    def _kembali(self, hasil):
        if self.tahap == "ke_titik":
            if ada_coco(hasil) and hasil["t_frame"] >= self.t_masuk and self.g.nama_aksi.startswith("maju"):
                hal = halangan_dekat(hasil)
                if hal:
                    self.g.stop()
                    self.catat(f"{hal[1]} saat kembali ke jalur -> HINDAR")
                    self._masuk("HINDAR", kotak=hal[2], W=hasil["W"])
                    return
                if self._cek_daun_mark(hasil):
                    return
            if not self.g.sibuk:
                if self.kembali_ke_akhir:            # titik tuju = ujung jalur -> langsung belok ke jalur berikut
                    self._masuk("BELOK")
                    return
                _, _, th = self.g.pose()
                self.g.jalankan(G.putar(beda_arah(th, self.jalur.arah)), G.diam(C.PUTAR_JEDA_S))
                self.tahap = "hadap"
                self.status = f"KEMBALI: menghadap arah jalur {self.jalur.nomor}"
        elif self.tahap == "hadap" and not self.g.sibuk:
            self.hindar_arah = None
            self._masuk("JALAN")

    # ---------------- KUNCI (servo) -> KERUK / DEKATI
    def _mulai_kunci(self):
        self.latar.mode = "kunci"
        self.servo.rumah()
        self.kunci_ulang = self.kw.get("ulang", 0)
        self.pengunci = Pengunci(self.kw["target"], self.servo, self.pelacak,
                                 self.clock() + C.JEDA_KAMERA_S, self.clock, self.kw["target"] == "daun",
                                 petunjuk=self.kw.get("petunjuk"))

    def _kunci(self, hasil, gray, t_frame):
        target = self.kw["target"]
        if self.g.sibuk:                          # putar badan setelah 'batas' sedang berjalan
            self.status = f"KUNCI {target}: putar badan"
            return
        if self.tahap == "putar_batas":            # selesai putar badan -> kunci ulang dari posisi default
            self.tahap = None
            self.pengunci = Pengunci(target, self.servo, self.pelacak,
                                     self.g.t_diam + C.JEDA_KAMERA_S, self.clock, target == "daun")
        hasil_ok = hasil if (hasil is not None and hasil.get("mode") == "kunci") else None
        st = self.pengunci.langkah(gray, t_frame, hasil_ok)
        pan, tilt = self.servo.sudut
        self.status = f"KUNCI {target}: {self.pengunci.ket} | pan {pan:.0f} tilt {tilt:.0f}"
        if st == "proses":
            return
        sudut_badan = (pan - POSISI_PAN) * (1 if C.PAN_TAMBAH_KE_KANAN else -1)
        langsung = C.KERUK_LANGSUNG and target == "daun"
        servo_mati = getattr(self.servo, "mati", False) or langsung
        if servo_mati and self.pengunci.box is not None:       # kamera diam: sudut dihitung dari letak di gambar
            x1, _, x2, _ = self.pengunci.box
            sudut_badan = sudut_x((x1 + x2) / 2, gray.shape[1], gray.shape[0])
        if st == "hilang":
            self.catat(f"KUNCI {target} batal ({self.pengunci.ket}) -> lanjut jalur")
            self.servo.rumah()
            self._masuk("KEMBALI", lihat=C.KEMBALI_LIHAT_DEPAN_CM)
            return
        if st == "batas":
            maks = 4 if servo_mati else 2
            if self.kunci_ulang >= maks:
                self.catat(f"{target} di luar jangkauan setelah {maks}x putar badan -> batal")
                self.servo.rumah()
                self._masuk("KEMBALI", lihat=C.KEMBALI_LIHAT_DEPAN_CM)
                return
            self.kunci_ulang += 1
            self.catat(f"{target} {'di samping' if servo_mati else 'di luar jangkauan servo'} "
                       f"-> putar badan {sudut_badan:+.0f}°, kunci ulang")
            self.servo.rumah()
            self.g.jalankan(G.diam(0.5), G.putar(sudut_badan), G.diam(C.PUTAR_JEDA_S))
            self.tahap = "putar_batas"
            return
        # terkunci
        if langsung:
            self.servo.rumah()
            self._keruk_langsung(self.pengunci.kolom)
            return
        jarak = self.pengunci.perkiraan_jarak(gray.shape[0]) if target == "daun" else None
        cara = "servo mati" if servo_mati else f"{self.pengunci.ringkasan()} -> pan {pan - POSISI_PAN:+.0f}°"
        self.catat(f"{target} TERKUNCI: {cara} -> putar badan {sudut_badan:+.0f}°"
                   + (f", jarak ±{jarak:.0f} cm" if jarak else ""))
        self.servo.rumah()
        aksi = [G.diam(0.5)]
        if abs(sudut_badan) >= 2:
            aksi += [G.putar(sudut_badan), G.diam(C.PUTAR_JEDA_S)]
        if target == "daun":
            jangkau = C.KERUK_S * C.KERUK_CM_S
            dekati = (jarak - C.KERUK_TITIK * jangkau) if (C.KERUK_DEKATI_DULU and jarak) else 0.0
            if dekati > 5 and self.pid is not None:       # mendekat dengan sistem kendali arah (P/PI/PID)
                self.g.jalankan(*aksi)
                self._masuk("KERUK", dekati=dekati)
                self.status = f"KERUK: putar badan, lalu mendekat {dekati:.0f} cm dengan {self.pid.mode}"
                return
            if dekati > 5:                                  # TANPA sistem kendali: maju lurus
                aksi += [G.maju_cm(dekati, "jelajah"), G.diam(0.2)]
            aksi.append(G.maju_waktu(C.KERUK_S, "keruk"))
            self.g.jalankan(*aksi)
            self._masuk("KERUK")
            self.status = (f"KERUK: maju {dekati:.0f} cm dulu, lalu " if dekati > 5 else "KERUK: ") + \
                          f"menyerok {C.KERUK_S:.0f} s (±{jangkau:.0f} cm)"
        else:
            self.g.jalankan(*aksi)
            self._masuk("DEKATI")

    def _mulai_keruk(self):
        self.tahap = "putar" if self.kw.get("dekati") else "keruk"

    def _mulai_kendali(self):
        """Mulai maju dengan sistem kendali arah (dasar = SPEED_DEKATI)."""
        self.pid.reset()
        self.latar.mode = "dekati"
        self.pose_awal = self.g.pose()
        self.t_kendali = self.t_lihat_target = self.clock()
        self.kendali_lurus = False
        self.g.kontinu(C.SPEED_DEKATI, C.SPEED_DEKATI)

    def _kendali_arah(self, cx, W, H, t_frame):
        """Satu langkah sistem kendali: error = sudut target, u -> kiri = dasar + u, kanan = dasar - u."""
        e = sudut_x(cx, W, H)
        w = self.pid.update(e, t_frame)           # kecepatan belok yang diminta (derajat/detik)
        u = ke_perintah(w)                        # -> selisih perintah motor
        dasar = C.SPEED_DEKATI
        self.g.kontinu(dasar + u, dasar - u)
        self.t_lihat_target = self.clock()
        self.kendali_terakhir = dict(self.pid.terakhir, u_motor=u)
        return e, u

    def _kendali_hilang(self):
        """Target tidak terlihat lama -> koreksi dinolkan (maju lurus), PID di-reset."""
        if self.clock() - self.t_lihat_target > C.KENDALI_TARGET_HILANG_S:
            self.pid.reset()
            self.g.kontinu(C.SPEED_DEKATI, C.SPEED_DEKATI)
            self.kendali_terakhir = None
            return True
        return False

    def _tempuh_kendali(self):
        x0, y0, _ = self.pose_awal
        x, y, _ = self.g.pose()
        return math.hypot(x - x0, y - y0)

    def _keruk(self, hasil):
        if self.tahap == "putar":
            if self.g.sibuk:
                self.status = f"KERUK: {self.g.nama_aksi}"
                return
            self.tahap = "pid"
            self._mulai_kendali()
            return
        if self.tahap == "pid":
            self._kendali_aktif = True
            dekati = self.kw["dekati"]
            tempuh = self._tempuh_kendali()
            if tempuh >= dekati:                       # sudah cukup dekat -> menyerok lurus KERUK_S detik
                self.g.jalankan(G.diam(0.2), G.maju_waktu(C.KERUK_S, "keruk"))
                self.tahap = "keruk"
                self.catat(f"mendekati daun {tempuh:.0f} cm dengan {self.pid.mode} selesai -> menyerok {C.KERUK_S:.0f} s")
                return
            if ada_coco(hasil) and hasil["t_frame"] >= self.t_kendali and halangan_dekat(hasil):
                hal = halangan_dekat(hasil)
                self.g.stop()
                self.catat(f"{hal[1]} saat mendekati daun -> HINDAR (serokan dibatalkan)")
                self._masuk("HINDAR", kotak=hal[2], W=hasil["W"])
                return
            ket = "maju lurus (daun tidak terlihat)" if self._kendali_hilang() else ""
            if hasil is not None and hasil["t_frame"] >= self.t_kendali and hasil.get("mode") == "dekati" \
                    and hasil["daun"] and not self.kendali_lurus:
                _, x1, y1, x2, y2 = max(hasil["daun"], key=lambda k: k[4])     # daun paling dekat (paling bawah)
                if y2 >= 0.96 * hasil["H"]:            # daun masuk titik buta kamera -> lurus saja sampai jarak tercapai
                    self.kendali_lurus = True
                    self.pid.reset()
                    self.g.kontinu(C.SPEED_DEKATI, C.SPEED_DEKATI)
                else:
                    e, u = self._kendali_arah((x1 + x2) / 2, hasil["W"], hasil["H"], hasil["t_frame"])
                    ket = f"e {e:+.1f}° u {u:+.0f}"
            self.status = f"KERUK: mendekat ({self.pid.mode}) {tempuh:.0f}/{dekati:.0f} cm {ket}"
            return
        if self.g.sibuk:
            self.status = f"KERUK: {self.g.nama_aksi}"
            self.latar.mode = "dekati"                # COCO tetap jalan: halangan dicek selama maju
            if ada_coco(hasil) and hasil["t_frame"] >= self.t_masuk and self.g.nama_aksi.startswith("maju"):
                hal = halangan_dekat(hasil)
                if hal:
                    self.g.stop()
                    self.catat(f"{hal[1]} saat maju menyerok -> HINDAR (serokan dibatalkan)")
                    self._masuk("HINDAR", kotak=hal[2], W=hasil["W"])
            return
        self.muatan += 1
        self.total_keruk += 1
        self.membawa = True
        self.abaikan_daun_sampai = self.clock() + C.ABAIKAN_DAUN_SETELAH_KERUK_S
        self.catat(f"selesai menyerok -> MEMBAWA ({self.muatan} kerukan) -> kembali ke jalur, sambil mencari mark")
        self._masuk("KEMBALI", lihat=C.KEMBALI_LIHAT_DEPAN_CM)

    # ---------------- DEKATI mark -> BUANG
    def _mulai_dekati(self):
        self.latar.mode = "dekati"
        self.tahap, self.mark_hilang = "gerak", 0

    def _dekati(self, hasil):
        if self.tahap == "pid":
            self._dekati_pid(hasil)
            return
        if self.g.sibuk:
            self.status = f"DEKATI mark: {self.g.nama_aksi}"
            return
        if self.tahap == "akhir":
            self._masuk("BUANG")
            return
        if self.tahap == "gerak" and self.pid is not None:   # putar badan selesai -> maju dengan P/PI/PID
            self.tahap = "pid"
            self._mulai_kendali()
            return
        self.tahap = "langkah"                                # TANPA sistem kendali: selangkah demi selangkah
        if hasil is None or hasil["t_frame"] < self._segar_sejak() or hasil.get("mode") != "dekati":
            return
        hal = halangan_dekat(hasil)
        if hal:
            self.catat(f"{hal[1]} saat mendekati mark -> HINDAR (mark dicari lagi nanti)")
            self._masuk("HINDAR", kotak=hal[2], W=hasil["W"])
            return
        if not hasil["mark"]:
            self.mark_hilang += 1
            self.status = f"DEKATI mark: mark tidak terlihat ({self.mark_hilang}/{C.MARK_HILANG_DETEKSI})"
            if self.mark_hilang >= C.MARK_HILANG_DETEKSI:
                self.catat("mark hilang saat mendekat -> lanjut jalur (masih MEMBAWA)")
                self._masuk("KEMBALI", lihat=C.KEMBALI_LIHAT_DEPAN_CM)
            else:
                self.t_masuk = self.clock()           # minta deteksi segar berikutnya
            return
        self.mark_hilang = 0
        W, H = hasil["W"], hasil["H"]
        _, x1, y1, x2, y2 = max(hasil["mark"], key=lambda k: k[4])
        kol, tengah = kolom_dari_x((x1 + x2) / 2, W, H), kolom_tengah()
        if y2 >= C.MARK_Y_DEKAT * H:
            self.catat(f"mark sudah dekat -> maju {C.MARK_MAJU_AKHIR_CM} cm lalu BUANG")
            self.g.jalankan(G.maju_cm(C.MARK_MAJU_AKHIR_CM, "jelajah"), G.diam(0.3))
            self.tahap = "akhir"
            self.status = "DEKATI mark: maju terakhir"
        elif kol != tengah:
            jauh = abs(kol - tengah) >= 2
            sudut = (C.MARK_KOREKSI_LUAR_DEG if jauh else C.MARK_KOREKSI_DALAM_DEG) * (1 if kol > tengah else -1)
            self.g.jalankan(G.putar(sudut), G.diam(C.PUTAR_JEDA_S))
            self.status = f"DEKATI mark: mark di kolom {kol} -> putar badan {sudut:+.0f}°"
        else:
            self.g.jalankan(G.maju_cm(C.MARK_LANGKAH_CM, "jelajah"), G.diam(0.2))
            self.status = f"DEKATI mark: maju {C.MARK_LANGKAH_CM} cm (tepi bawah mark {100 * y2 / H:.0f} %)"

    def _dekati_pid(self, hasil):
        self._kendali_aktif = True
        if self._tempuh_kendali() > 400:                      # pengaman: terlalu jauh tanpa sampai
            self.g.stop()
            self.catat("mendekati mark lebih dari 4 m tanpa sampai -> batal, kembali ke jalur")
            self._masuk("KEMBALI", lihat=C.KEMBALI_LIHAT_DEPAN_CM)
            return
        self._kendali_hilang()
        if hasil is None or hasil["t_frame"] < self.t_kendali or hasil.get("mode") != "dekati":
            return
        hal = halangan_dekat(hasil)
        if hal:
            self.g.stop()
            self.catat(f"{hal[1]} saat mendekati mark -> HINDAR (mark dicari lagi nanti)")
            self._masuk("HINDAR", kotak=hal[2], W=hasil["W"])
            return
        if not hasil["mark"]:
            self.mark_hilang += 1
            self.status = f"DEKATI mark ({self.pid.mode}): mark tidak terlihat ({self.mark_hilang}/{C.MARK_HILANG_DETEKSI})"
            if self.mark_hilang >= C.MARK_HILANG_DETEKSI:
                self.g.stop()
                self.catat("mark hilang saat mendekat -> lanjut jalur (masih MEMBAWA)")
                self._masuk("KEMBALI", lihat=C.KEMBALI_LIHAT_DEPAN_CM)
            return
        self.mark_hilang = 0
        W, H = hasil["W"], hasil["H"]
        _, x1, y1, x2, y2 = max(hasil["mark"], key=lambda k: k[4])
        if y2 >= C.MARK_Y_DEKAT * H:
            self.catat(f"mark sudah dekat (mendekat {self._tempuh_kendali():.0f} cm dengan {self.pid.mode}) "
                       f"-> maju {C.MARK_MAJU_AKHIR_CM} cm lalu BUANG")
            self.g.jalankan(G.maju_cm(C.MARK_MAJU_AKHIR_CM, "jelajah"), G.diam(0.3))
            self.tahap = "akhir"
            self.kendali_terakhir = None
            return
        e, u = self._kendali_arah((x1 + x2) / 2, W, H, hasil["t_frame"])
        self.status = (f"DEKATI mark ({self.pid.mode}): e {e:+.1f}° u {u:+.0f} -> kiri {C.SPEED_DEKATI + u:.0f} "
                       f"kanan {C.SPEED_DEKATI - u:.0f} | tepi bawah {100 * y2 / H:.0f} %")

    def _mulai_buang(self):
        self.latar.mode = "aman"
        aksi = []
        for _ in range(int(C.BUANG_ULANG)):
            aksi += [G.maju_cm(C.BUANG_MAJU_CM, "buang"), G.maju_cm(-C.BUANG_MAJU_CM, "buang")]
        aksi.append(G.maju_cm(-C.BUANG_MUNDUR_AKHIR_CM, "buang"))
        self.g.jalankan(*aksi)
        self.catat(f"BUANG: maju-mundur {C.BUANG_ULANG}x lalu mundur {C.BUANG_MUNDUR_AKHIR_CM} cm")

    def _buang(self, hasil):
        if self.g.sibuk:
            self.status = f"BUANG ({self.muatan} kerukan): {self.g.nama_aksi}"
            return
        self.total_buang += 1
        self.catat(f"daun ({self.muatan} kerukan) sudah dibuang -> kembali ke jalur, mencari daun lagi")
        self.membawa, self.muatan = False, 0
        self.abaikan_daun_sampai = self.clock() + C.ABAIKAN_DAUN_SETELAH_BUANG_S
        self._masuk("KEMBALI", lihat=C.KEMBALI_LIHAT_DEPAN_CM)

    # ---------------- dipanggil tiap frame
    def update(self, hasil, gray, t_frame):
        if hasil is not None:
            self.hasil = hasil
            self.t_frame_akhir = hasil["t_frame"]
        self._kendali_aktif = False
        s = self.state
        if s == "JALAN":
            self._jalan(hasil)
        elif s == "BELOK":
            self._belok(hasil)
        elif s == "HINDAR":
            self._hindar(hasil)
        elif s == "KEMBALI":
            self._kembali(hasil)
        elif s == "KUNCI":
            self._kunci(hasil, gray, t_frame)
        elif s == "KERUK":
            self._keruk(hasil)
        elif s == "DEKATI":
            self._dekati(hasil)
        elif s == "BUANG":
            self._buang(hasil)
        if not self._kendali_aktif or self.state not in ("KERUK", "DEKATI"):
            self.kendali_terakhir = None              # loop kendali terbuka (putar, jalan di jalur, dll.)

