"""
9 JALUR (titik ke titik, dari config.JALUR) dan posisi robot terhadap jalur yang sedang ditempuh.

Robot hanya mengingat NOMOR jalur sekarang. Setelah menghindar, menyerok, atau membuang daun, posisi robot
(dari odometri gerak.py) diproyeksikan ke garis jalur itu: berapa jauh sudah ditempuh, berapa sisa,
dan berapa jauh robot menyimpang ke samping.
"""
import math

import config as C
from gerak import norm_sudut


class Jalur:
    def __init__(self, daftar=None, mulai=None):
        self.daftar = list(daftar or C.JALUR)
        nomor = [n for n, _, _ in self.daftar]
        mulai = C.JALUR_MULAI if mulai is None else mulai
        self.i = nomor.index(mulai) if mulai in nomor else 0
        self.putaran = 0                      # sudah berapa kali 9 jalur selesai

    @property
    def nomor(self):
        return self.daftar[self.i][0]

    @property
    def awal(self):
        return self.daftar[self.i][1]

    @property
    def akhir(self):
        return self.daftar[self.i][2]

    @property
    def arah(self):
        """Arah jalur (derajat, 0 = atas/depan awal, positif = kanan)."""
        (ax, ay), (bx, by) = self.awal, self.akhir
        return math.degrees(math.atan2(bx - ax, by - ay))

    @property
    def panjang(self):
        (ax, ay), (bx, by) = self.awal, self.akhir
        return math.hypot(bx - ax, by - ay)

    def berikut(self):
        self.i += 1
        if self.i >= len(self.daftar):
            self.i = 0
            self.putaran += 1

    def arah_berikut(self):
        (ax, ay), (bx, by) = self.daftar[(self.i + 1) % len(self.daftar)][1:]
        return math.degrees(math.atan2(bx - ax, by - ay))

    def posisi(self, x, y):
        """(sudah_ditempuh_cm, sisa_cm, simpang_cm). simpang > 0 = robot di KANAN garis (dilihat searah jalur)."""
        (ax, ay), (bx, by) = self.awal, self.akhir
        L = max(self.panjang, 1e-6)
        ux, uy = (bx - ax) / L, (by - ay) / L
        dx, dy = x - ax, y - ay
        tempuh = dx * ux + dy * uy
        simpang = dx * uy - dy * ux
        return tempuh, L - tempuh, simpang

    def titik_di_garis(self, tempuh):
        """Titik di garis jalur setelah menempuh `tempuh` cm (dibatasi 0..panjang)."""
        (ax, ay), (bx, by) = self.awal, self.akhir
        L = max(self.panjang, 1e-6)
        t = max(0.0, min(L, tempuh))
        return ax + (bx - ax) * t / L, ay + (by - ay) * t / L


def arah_ke(x, y, tx, ty):
    return math.degrees(math.atan2(tx - x, ty - y))


def beda_arah(dari, ke):
    """Sudut putar (positif = kanan) dari arah `dari` ke arah `ke`."""
    return norm_sudut(ke - dari)
