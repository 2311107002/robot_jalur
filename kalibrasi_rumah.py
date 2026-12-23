"""
KALIBRASI RUMAH DARI NOL — posisi rumah TIDAK dianggap benar dulu.

Konsep rumah yang baru:
  - Program mulai dengan KEDUA SERVO MATI (lemas). Tidak ada servo yang langsung disentak ke angka lama.
  - Langkah 1  KABEL : tiap GPIO (12 dan 13) digoyang sendiri-sendiri, kamu jawab servo mana yang bergerak.
                       -> SERVO_PAN_PIN / SERVO_TILT_PIN ditentukan dari jawabanmu, bukan dari tebakan.
  - Langkah 2  TILT  : servo ATAS dinyalakan, kamu atur sampai kamera DATAR. Lalu dicek: sudut bertambah = naik/turun?
  - Langkah 3  PAN   : servo BAWAH dinyalakan, kamu atur sampai kamera LURUS KE DEPAN. Lalu dicek: bertambah = kanan/kiri?
  - Langkah 4  SIMPAN: semua hasil ditulis ke config.py (cadangan config.py.bak). Program lain (main.py,
                       kalibrasi_motor.py, servo_default.py, ...) otomatis memakai rumah yang baru.

  python kalibrasi_rumah.py                  # terminal saja
  python kalibrasi_rumah.py --kamera         # + gambar kamera dengan garis silang di http://<ip-pi>:8080
  python kalibrasi_rumah.py --lewati-kabel   # langkah 1 dilewati, pin diambil dari config.py

Perintah saat mengatur satu servo:
  +  / -          geser 1 derajat         ++ / --     geser 5 derajat
  angka (mis 95)  pindah ke sudut itu (halus, 60 derajat/detik)
  min / max       sudut sekarang = batas minimum / maksimum (boleh dilewati)
  ok              posisi sekarang = RUMAH, lanjut      lepas  matikan pulsa servo ini     q  keluar tanpa simpan
Ctrl+C kapan saja: kedua servo dimatikan (lemas), config.py tidak diubah.
Jalankan saat tidak ada program robot lain:  sudo systemctl stop robot
"""
import argparse
import glob
import re
import signal
import threading
import time
from pathlib import Path

import config as C
import servo as servo_mod
from servo import HwPwmServo, goyang_aman

servo_mod.PAKSA_BATAS = False   # program ini mencari posisi & batas BARU, jadi batas lama tidak dipakai

HERE = Path(__file__).resolve().parent
KECEPATAN = 60.0               # derajat/detik untuk perintah angka
status_layar = "mulai"


def _berhenti_rapi(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, _berhenti_rapi)
signal.signal(signal.SIGHUP, _berhenti_rapi)


class Keluar(Exception):
    pass


def matikan_semua():
    """Pulsa SEMUA kanal PWM hardware dimatikan -> kedua servo lemas, tidak bergerak sendiri."""
    for p in glob.glob(f"{servo_mod.PWM_ROOT}/pwmchip*/pwm[01]/enable"):
        try:
            with open(p, "w") as f:
                f.write("0")
        except OSError:
            pass


def pulsa_us(a):
    return (C.SERVO_MIN_PULSE + (C.SERVO_MAX_PULSE - C.SERVO_MIN_PULSE) * a / 180.0) * 1e6


def ke_halus(s, tujuan):
    tujuan = max(0.0, min(180.0, float(tujuan)))
    a = s.sudut
    while abs(tujuan - a) > 0.01:
        a += max(-1.0, min(1.0, tujuan - a))
        s.atur(a)
        time.sleep(1.0 / KECEPATAN)
    return tujuan


CONTOH = """
    Contoh (tekan Enter setelah mengetik):
      170        pindah ke sudut 170
      +5  -10    tambah 5 / kurangi 10 derajat dari sudut sekarang ("+ 5", "-10 derajat" juga boleh)
      +   -      1 derajat          ++  --   5 derajat
      ok         posisi sekarang dipakai sebagai RUMAH"""


def baca_perintah(j, sekarang):
    """Teks bebas -> sudut tujuan, atau None. Menerima: 170, angka 170, ke 170, +20, + 20, -10 derajat, ++ 5, ++, -."""
    t = j.lower()
    for kata in ("derajat", "deg", "°", "angka", "sudut"):
        t = t.replace(kata, " ")
    t = re.sub(r"^\s*(tilt|pan|ke|t|p)\b", " ", t)
    t = re.sub(r"\s+", "", t)
    if t in ("+", "-", "++", "--"):
        return sekarang + {"+": 1, "-": -1, "++": 5, "--": -5}[t]
    m = re.fullmatch(r"([+-]{1,2})(\d+(?:\.\d+)?)", t)
    if m:
        return sekarang + (1 if m.group(1)[0] == "+" else -1) * float(m.group(2))
    m = re.fullmatch(r"\d+(?:\.\d+)?", t)
    if m:
        return float(t)
    return None


def tanya(teks, pilihan):
    while True:
        j = input(teks).strip().lower()
        if j == "q":
            raise Keluar
        if j in pilihan:
            return j


# ---------------------------------------------------------------- langkah 1: kabel
def langkah_kabel():
    print("\n=== LANGKAH 1: KABEL — servo mana di GPIO 12 dan GPIO 13? ===")
    print("Tiap servo digoyang 10 derajat dari posisi default, servo lainnya mati.")
    jawab = {}
    for gpio in (12, 13):
        while True:
            matikan_semua()
            print(f"  menggoyang GPIO {gpio} ...")
            awal, ujung = goyang_aman(gpio)
            s = HwPwmServo(gpio, awal)
            time.sleep(0.8)
            for _ in range(3):
                for a in (ujung, awal):
                    s.atur(a)
                    time.sleep(0.7)
            s.lepas()
            j = tanya(f"  GPIO {gpio}: yang bergerak  b = servo BAWAH (geleng) | a = servo ATAS (angguk) | "
                      "n = tidak ada | u = ulangi : ", ("b", "a", "n", "u"))
            if j != "u":
                jawab[gpio] = j
                break
    if sorted(jawab.values()) != ["a", "b"]:
        raise SystemExit(f"\nJawaban: GPIO 12 -> {jawab[12]}, GPIO 13 -> {jawab[13]} (b = bawah, a = atas, n = tidak ada).\n"
                         "Harus satu BAWAH dan satu ATAS. Servo yang tidak bergerak: periksa kabel sinyal, GND "
                         "bersama dengan Pi, dan daya 5 V servo. config.py tidak diubah.")
    bawah = next(g for g, j in jawab.items() if j == "b")
    atas = next(g for g, j in jawab.items() if j == "a")
    cocok = (bawah, atas) == (int(C.SERVO_PAN_PIN), int(C.SERVO_TILT_PIN))
    print(f"  -> servo BAWAH (pan) = GPIO {bawah}, servo ATAS (tilt) = GPIO {atas}  "
          + ("(sama dengan config.py)" if cocok else
             f"(config.py lama: pan {C.SERVO_PAN_PIN}, tilt {C.SERVO_TILT_PIN} -> TERTUKAR, akan diperbaiki)"))
    return bawah, atas


# ---------------------------------------------------------------- langkah 2/3: satu servo
def atur_satu(nama, gpio, mulai, petunjuk, kata_tambah):
    """Atur satu servo sampai posisi rumah. Mengembalikan (servo, rumah, tambah_ke_positif, batas_min, batas_max)."""
    global status_layar
    print(f"\n=== {nama.upper()} (GPIO {gpio}) — {petunjuk} ===")
    print(CONTOH)
    print("      min / max  sudut sekarang = batas (boleh dilewati)   lepas  servo lemas   q  keluar   ?  bantuan")
    s = HwPwmServo(gpio, mulai)
    bmin = bmax = None
    while True:
        status_layar = f"{nama} {s.sudut:.0f} deg ({pulsa_us(s.sudut):.0f} us) - {petunjuk}"
        j = input(f"  {nama} {s.sudut:5.1f} derajat ({pulsa_us(s.sudut):4.0f} us"
                  f"{'' if s.aktif else ', LEMAS'}) > ").strip().lower()
        try:
            if j in ("min", "max"):
                if j == "min":
                    bmin = round(s.sudut)
                else:
                    bmax = round(s.sudut)
                print(f"    batas {j} = {round(s.sudut)}")
            elif j == "lepas":
                s.lepas()
            elif j == "ok":
                if not s.aktif:
                    print("    servo sedang lemas. Ketik + atau angka dulu supaya servo memegang posisinya.")
                    continue
                break
            elif j == "q":
                raise Keluar
            elif j in ("?", "bantuan", "help"):
                print(CONTOH)
            elif j:
                p = baca_perintah(j, s.sudut)
                if p is None:
                    print("    tidak dimengerti." + CONTOH)
                    continue
                tujuan = max(0.0, min(180.0, p))
                if tujuan != p:
                    print(f"    {p:.0f} di luar 0..180 -> dipakai {tujuan:.0f}")
                if abs(tujuan - s.sudut) < 0.01:
                    print(f"    servo sudah di {tujuan:.0f} (sudut servo hanya 0..180). Coba arah sebaliknya, mis. -10.")
                ke_halus(s, tujuan)
        except ValueError:
            print("    angka tidak valid")
    rumah = round(s.sudut)
    # cek arah: geser 10 derajat menjauhi ujung, tanya ke mana kamera bergerak, kembali ke rumah
    d = 10 if rumah <= 170 else -10
    (k1, w1), (k2, w2) = kata_tambah                        # mis. ("ka", "kanan"), ("ki", "kiri")
    while True:
        print(f"  Cek arah: sudut {nama} diubah {rumah} -> {rumah + d}, perhatikan kamera...")
        status_layar = f"cek arah {nama}: {rumah} -> {rumah + d}"
        ke_halus(s, rumah + d)
        time.sleep(0.6)
        j = tanya(f"  Kamera bergerak ke mana? ({k1} = {w1}, {k2} = {w2}, u = ulangi) : ", (k1, k2, "u"))
        ke_halus(s, rumah)
        if j != "u":
            break
    ke_positif = (j == k1) == (d > 0)                      # True = sudut BERTAMBAH -> w1 (kanan / atas)
    print(f"  -> rumah {nama} = {rumah}; sudut bertambah = {w1 if ke_positif else w2}")
    return s, rumah, ke_positif, bmin, bmax


def batas_akhir(nama, rumah, bmin, bmax, lama):
    lo = bmin if bmin is not None else min(lama)
    hi = bmax if bmax is not None else max(lama)
    lo, hi = min(lo, hi), max(lo, hi)
    if not lo <= rumah <= hi:
        print(f"  CATATAN: rumah {nama} {rumah} di luar batas {lo}..{hi} -> batas diperlebar sampai {rumah}. "
              "Periksa braket tidak membentur.")
        lo, hi = min(lo, rumah), max(hi, rumah)
    return [int(lo), int(hi)]


def tulis_config(hasil):
    p = HERE / "config.py"
    s = p.read_text()
    (HERE / "config.py.bak").write_text(s)
    for k, v in hasil.items():
        nilai = repr(tuple(v)) if isinstance(v, (list, tuple)) else repr(v)
        s, n = re.subn(rf"^({k}\s*=\s*)([^#\n]*?)(\s*(#.*)?)$", lambda m: m.group(1) + nilai + m.group(3), s,
                       count=1, flags=re.M)
        if not n:
            s = s.rstrip("\n") + f"\n{k} = {nilai}\n"
    p.write_text(s)
    for f in (HERE / "__pycache__").glob("config.*.pyc"):
        try:
            f.unlink()
        except OSError:
            pass


def kamera_latar(port, berhenti):
    """Gambar kamera + garis silang di browser (membantu meluruskan). Gagal = program tetap jalan."""
    try:
        import cv2
        from kamera import Kamera
        from stream import MjpegStream
        kam = Kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS)
        st = MjpegStream(port)
    except Exception as e:
        print(f"(kamera tidak bisa dibuka: {e} — lanjut tanpa gambar)")
        return
    while not berhenti.is_set():
        f = kam.read(timeout=1.0)
        if f is None:
            continue
        f = cv2.resize(f, (640, int(640 * f.shape[0] / f.shape[1])))
        h, w = f.shape[:2]
        cv2.line(f, (w // 2, 0), (w // 2, h), (0, 0, 255), 1)
        cv2.line(f, (0, h // 2), (w, h // 2), (0, 0, 255), 1)
        cv2.circle(f, (w // 2, h // 2), 6, (0, 0, 255), 2)
        cv2.rectangle(f, (0, 0), (w, 26), (0, 0, 0), -1)
        cv2.putText(f, status_layar, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
        st.status = status_layar
        st.update(f)
    kam.close()
    st.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kamera", action="store_true", help="tampilkan kamera + garis silang di browser")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--lewati-kabel", action="store_true", help="pakai SERVO_PAN_PIN / SERVO_TILT_PIN dari config.py")
    a = ap.parse_args()

    matikan_semua()
    print("Kedua servo DIMATIKAN (lemas). Rumah lama di config.py: "
          f"pan {C.PAN_RUMAH} (GPIO {C.SERVO_PAN_PIN}), tilt {C.TILT_RUMAH} (GPIO {C.SERVO_TILT_PIN}) — tidak dipakai "
          "sampai kamu menyimpan hasil baru.")
    berhenti = threading.Event()
    if a.kamera:
        threading.Thread(target=kamera_latar, args=(a.port, berhenti), daemon=True).start()

    servo_pan = servo_tilt = None
    selesai = False
    try:
        if a.lewati_kabel:
            bawah, atas = int(C.SERVO_PAN_PIN), int(C.SERVO_TILT_PIN)
        else:
            bawah, atas = langkah_kabel()

        print("\nMulai dari sudut berapa? Enter = angka rumah lama. (Kalau ragu, pan mulai 90 aman.)")
        t0 = input(f"  tilt mulai [{C.TILT_RUMAH}]: ").strip()
        p0 = input(f"  pan  mulai [{C.PAN_RUMAH}]: ").strip()
        t0 = float(t0) if t0 else float(C.TILT_RUMAH)
        p0 = float(p0) if p0 else float(C.PAN_RUMAH)

        servo_tilt, tilt_r, tilt_naik, tmin, tmax = atur_satu(
            "tilt", atas, t0, "atur sampai kamera DATAR (tidak menunduk / mendongak)", (("a", "atas"), ("b", "bawah")))
        servo_pan, pan_r, pan_kanan, pmin, pmax = atur_satu(
            "pan", bawah, p0, "atur sampai kamera LURUS KE DEPAN", (("ka", "kanan"), ("ki", "kiri")))

        hasil = {"SERVO_PAN_PIN": bawah, "SERVO_TILT_PIN": atas,
                 "PAN_RUMAH": pan_r, "TILT_RUMAH": tilt_r,
                 "PAN_BATAS": batas_akhir("pan", pan_r, pmin, pmax, C.PAN_BATAS),
                 "TILT_BATAS": batas_akhir("tilt", tilt_r, tmin, tmax, C.TILT_BATAS),
                 "PAN_TAMBAH_KE_KANAN": pan_kanan, "TILT_TAMBAH_KE_ATAS": tilt_naik}
        lama = {k: getattr(C, k, None) for k in hasil}
        print("\n=== LANGKAH 4: HASIL ===")
        for k, v in hasil.items():
            lv = list(lama[k]) if isinstance(lama[k], tuple) else lama[k]
            print(f"  {k:20s} = {str(v):12s}" + ("" if lv == v else f"   (lama: {lama[k]})"))
        if tanya("Simpan ke config.py? (y/n) : ", ("y", "n")) == "y":
            tulis_config(hasil)
            print("config.py diperbarui (cadangan: config.py.bak). Semua program memakai rumah baru mulai sekarang.")
        else:
            print("Tidak disimpan.")
        selesai = True
    except (KeyboardInterrupt, Keluar, EOFError):
        print("\nKeluar tanpa menyimpan.")
    finally:
        berhenti.set()
        if selesai and servo_pan is not None:
            servo_pan.lepas()                     # sama seperti program lain: pan lemas, tilt tetap menahan kamera
            print("Pan dilepas, tilt tetap menahan kamera di posisi rumah.")
        else:
            matikan_semua()
            print("Kedua servo dimatikan (lemas).")
        time.sleep(0.2)


if __name__ == "__main__":
    main()
