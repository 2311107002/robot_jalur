"""
LEMAS — lepas (detach) dan gerakkan servo kamera secara manual, juga saat program robot sedang berjalan.
SEKARANG SERVO DIMATIKAN (SERVO_AKTIF = False di servo.py): program robot tidak menggerakkan servo dan perintah
terminal di bawah tidak aktif. Yang tetap bisa: bagian HANYA SERVO, mis. python lemas.py manual

Letakkan di folder robot_jalur. servo.py memanggil file ini, jadi perintah di bawah otomatis tersedia di semua
program yang memakai PanTilt (main.py, uji_kamera_servo.py). Tidak perlu menempel apa pun.

Ketik di terminal SAAT PROGRAM BERJALAN, lalu Enter:
  lepas         servo dilepas 1 detik, lalu OTOMATIS kembali ke posisi (POSISI_PAN / POSISI_TILT di servo.py),
                lalu program memakai servo lagi seperti biasa
  lemas         servo lemas TERUS sampai ada perintah lain
  p 115         pan ke 115, ditahan        t 180     tilt ke 180, ditahan
  p +5 | t -2   geser dari sudut terakhir  115 180   pan dan tilt sekaligus
  rumah         ke PAN_RUMAH / TILT_RUMAH di config.py, ditahan
  auto          servo dikembalikan ke program (tanpa dilepas dulu)
  ?             tampilkan daftar ini
Setelah lemas / p / t / rumah, perintah servo dari program diabaikan sampai kamu mengetik "lepas" atau "auto".

HANYA SERVO (tanpa file):
  python lemas.py                        # kedua servo lemas
  python lemas.py lepas                  # lepas 1 detik, lalu ke posisi servo.py dan ditahan
  python lemas.py rumah                  # lepas 1 detik, lalu ke RUMAH (config.py) dan ditahan
  python lemas.py manual                 # lepas 1 detik, lalu ke pan 115, tilt 180 dan ditahan
  python lemas.py manual 100 175         # sudut lain

LEMPAR FILE LEWAT SINI (pilihan milik file itu ditulis di belakangnya seperti biasa):
  python lemas.py main.py                # lepas -> posisi, lalu program memakai servo seperti biasa
  python lemas.py rumah main.py          # sama, posisi awalnya RUMAH
  python lemas.py manual main.py         # sama, posisi awalnya pan 115, tilt 180
  python lemas.py lemas main.py          # servo lemas terus selama program
Dengan cara ini kedua servo selalu dilemaskan setelah file selesai (Ctrl+C, error, atau kill).

Motor DC tidak disentuh oleh lemas.py, tapi file yang dijalankan tetap bisa menggerakkannya.
"""
import glob
import os
import runpy
import select
import signal
import sys
import threading
import time

import config as C
import servo as S

# Sudut untuk "manual" kalau angkanya tidak ditulis
MANUAL_PAN = 115
MANUAL_TILT = 180
LEPAS_S = 1.0                  # lama servo dilepas sebelum kembali ke posisi
KECEPATAN = 60.0               # derajat/detik untuk p / t / rumah (sama dengan kalibrasi_servo.py)

HERE = os.path.dirname(os.path.abspath(__file__))
# Tugas file ini memang menggerakkan servo, jadi tidak ada gunanya dijalankan dalam mode lemas
KHUSUS_SERVO = ("gerak_servo.py", "servo_default.py", "kalibrasi_servo.py", "kalibrasi_rumah.py",
                "cek_kabel_servo.py", "cek_servo.py")
# File ini sudah membaca perintah dari terminal sendiri (cek_servo.py: hasil ceknya bisa salah kalau servo diperintah)
PUNYA_TERMINAL = ("kalibrasi_servo.py", "kalibrasi_motor.py", "kalibrasi_rumah.py", "cek_kabel_servo.py",
                  "cek_servo.py")

# ------------------------------------------------------------------ siapa yang memegang servo: program atau kamu
_kunci = threading.RLock()
_servo = {}                                        # GPIO -> objek HwPwmServo yang dipakai program
_status = {"program": True, "terminal": False}     # program False = perintah servo dari program diabaikan
_asli_init, _asli_atur, _asli_lepas = S.HwPwmServo.__init__, S.HwPwmServo.atur, S.HwPwmServo.lepas


def _init(self, gpio, sudut_awal):
    with _kunci:
        lama = _servo.get(gpio)
        _asli_init(self, gpio, sudut_awal)
        _servo[gpio] = self
        if not _status["program"] and lama is not None and lama.aktif:
            _asli_atur(self, lama.sudut)           # kamu sudah menahan servo ini sebelum program siap


def _atur(self, a):
    with _kunci:
        if _status["program"]:
            _asli_atur(self, a)
        elif self.sudut is None:
            self.sudut = float(a)


def _lepas(self):
    with _kunci:
        if _status["program"]:
            _asli_lepas(self)


S.HwPwmServo.__init__, S.HwPwmServo.atur, S.HwPwmServo.lepas = _init, _atur, _lepas


def _kanal():
    return sorted(glob.glob(f"{S.PWM_ROOT}/pwmchip*/pwm[01]/enable"))


def lemaskan():
    """Matikan pulsa kedua servo. True kalau berhasil (atau memang belum ada pulsa)."""
    berhasil = True
    for p in _kanal():
        try:
            with open(p, "w") as f:
                f.write("0")
        except OSError as e:
            berhasil = False
            print(f"GAGAL mematikan {p}: {e}", flush=True)
    return berhasil


def lemas_terus():
    """Kedua servo lemas dan perintah servo dari program diabaikan. Sudut baru dari kamu menyalakannya lagi."""
    with _kunci:
        _status["program"] = False
        for sv in _servo.values():
            _asli_lepas(sv)
        return lemaskan()


def lepas():
    """Lepas kedua servo LEPAS_S detik, kembali ke posisi awal program, lalu servo dipakai program lagi."""
    lemas_terus()
    time.sleep(LEPAS_S)
    with _kunci:
        for gpio, sudut in ((C.SERVO_TILT_PIN, S.POSISI_TILT), (C.SERVO_PAN_PIN, S.POSISI_PAN)):
            if gpio in _servo:
                _asli_atur(_servo[gpio], sudut)
                time.sleep(0.5)
        _status["program"] = True


def _ke_halus(gpio, tujuan):
    """Servo menyala: bergerak halus. Servo lemas: pulsa menyala langsung di sudut tujuan."""
    sv = _servo[gpio]
    while sv.aktif and abs(tujuan - sv.sudut) > 1.0:
        with _kunci:
            _asli_atur(sv, sv.sudut + (1.0 if tujuan > sv.sudut else -1.0))
        time.sleep(1.0 / KECEPATAN)
    with _kunci:
        _asli_atur(sv, tujuan)


def gerak_manual(pan=None, tilt=None):
    """Kamu yang menggerakkan servo (None = servo itu tidak diubah)."""
    if len(_servo) < 2:
        print("  servo belum disiapkan program (masih memuat YOLO, atau mode --dummy / --diam). Coba lagi nanti.",
              flush=True)
        return
    _status["program"] = False
    if tilt is not None:
        _ke_halus(C.SERVO_TILT_PIN, tilt)
    if pan is not None:
        _ke_halus(C.SERVO_PAN_PIN, pan)
    ket = [f"{n} {_servo[g].sudut:g} ({'ditahan' if _servo[g].aktif else 'lemas'})"
           for n, g in (("pan", C.SERVO_PAN_PIN), ("tilt", C.SERVO_TILT_PIN))]
    print("  -> " + " | ".join(ket) + "   (ketik auto untuk mengembalikan ke program)", flush=True)


def _cek_blok_lama():
    if S.HwPwmServo.atur is not _atur:
        print("  PERINGATAN: blok SERVO LEMAS yang lama masih ada di file ini. Hapus dulu, kalau tidak program "
              "tetap tidak bisa menggerakkan servo.", flush=True)


def _jalankan_perintah(baris):
    k = baris.lower().split()
    if not k:
        return
    if k == ["?"]:
        print(__doc__, flush=True)
    elif k == ["lepas"]:
        lepas()
        print(f"  -> servo dilepas, lalu kembali ke pan {S.POSISI_PAN:g} | tilt {S.POSISI_TILT:g}. "
              "Program memakai servo lagi.", flush=True)
        _cek_blok_lama()
    elif k == ["lemas"]:
        if lemas_terus():
            print("  -> kedua servo LEMAS terus. Ketik lepas / p 115 / t 180 / rumah untuk menyalakan lagi.", flush=True)
    elif k in (["rumah"], ["ke", "rumah"]):
        gerak_manual(float(C.PAN_RUMAH), float(C.TILT_RUMAH))
    elif k == ["auto"]:
        if len(_servo) == 2:
            gerak_manual(float(S.POSISI_PAN), float(S.POSISI_TILT))
        _status["program"] = True
        print("  -> AUTO: servo dikendalikan program lagi.", flush=True)
        _cek_blok_lama()
    elif k[0] in ("p", "t") and len(k) == 2:
        gpio, batas = ((C.SERVO_PAN_PIN, C.PAN_BATAS) if k[0] == "p" else (C.SERVO_TILT_PIN, C.TILT_BATAS))
        v = float(k[1])
        if k[1][0] in "+-" and gpio in _servo:
            v += _servo[gpio].sudut
        v = S._batasi(v, batas)
        gerak_manual(**{"pan" if k[0] == "p" else "tilt": v})
    elif len(k) == 2:
        gerak_manual(S._batasi(float(k[0]), C.PAN_BATAS), S._batasi(float(k[1]), C.TILT_BATAS))
    else:
        raise ValueError


def _baca_terminal():
    sisa = b""
    while True:
        try:
            if not select.select([0], [], [], 0.3)[0]:
                continue
            data = os.read(0, 1024)
        except (OSError, ValueError):
            return
        if not data:                               # tidak ada terminal (mis. dijalankan systemd)
            return
        *baris, sisa = (sisa + data).split(b"\n")
        for b in baris:
            teks = b.decode(errors="replace").strip()
            try:
                _jalankan_perintah(teks)
            except ValueError:
                print(f"  perintah tidak dikenal: {teks}   (contoh: lepas | lemas | p 115 | t 180 | 115 180 | rumah | auto)",
                      flush=True)
            except OSError as e:
                print(f"  GAGAL menulis ke servo: {e}", flush=True)


def perintah():
    """Terima perintah lepas / lemas / p / t / rumah / auto dari terminal selama program berjalan."""
    if _status["terminal"]:
        return
    nama = os.path.basename(sys.argv[0])
    if nama in PUNYA_TERMINAL:
        return
    try:                                           # berjalan di latar (&): jangan membaca terminal
        if os.isatty(0) and os.tcgetpgrp(0) != os.getpgrp():
            return
    except OSError:
        return
    _status["terminal"] = True
    threading.Thread(target=_baca_terminal, daemon=True).start()
    print("Perintah servo (ketik saat program berjalan): lepas | lemas | p 115 | t 180 | 115 180 | rumah | auto | ?",
          flush=True)


def ke_posisi(pan, tilt):
    """Lepas dulu, lalu bawa servo ke sudut itu dan tahan. Tilt dulu, lalu pan, supaya arus kedua servo tidak naik bersamaan."""
    S.POSISI_PAN, S.POSISI_TILT = pan, tilt        # dipakai juga oleh file yang dijalankan sesudah ini
    lemaskan()
    time.sleep(LEPAS_S)
    S.HwPwmServo(C.SERVO_TILT_PIN, tilt)
    time.sleep(0.5)
    S.HwPwmServo(C.SERVO_PAN_PIN, pan)
    time.sleep(0.5)


def program_lain():
    """Program robot lain yang sedang jalan dan bisa ikut menggerakkan servo: [(pid, perintah)]."""
    nama = {os.path.basename(p) for p in glob.glob(f"{HERE}/*.py")} | {"tracking_daun.py"}
    hasil = []
    for p in glob.glob("/proc/[0-9]*/cmdline"):
        pid = int(p.split("/")[2])
        try:
            with open(p, "rb") as f:
                arg = f.read().decode(errors="replace").split("\0")
        except OSError:
            continue
        if pid != os.getpid() and "python" in os.path.basename(arg[0]) \
                and any(os.path.basename(x) in nama for x in arg[1:]):
            hasil.append((pid, " ".join(arg).strip()))
    return hasil


def baca_argumen(arg):
    """-> (mode, pan, tilt, file, pilihan_file)"""
    arg = list(arg)
    mode, pan, tilt = ("lepas" if arg and S.SERVO_AKTIF else "lemas"), None, None
    if arg and arg[0].lower() in ("lemas", "lepas", "rumah", "manual"):
        mode = arg.pop(0).lower()
    if mode == "lepas":
        pan, tilt = float(S.POSISI_PAN), float(S.POSISI_TILT)
    elif mode == "rumah":
        pan, tilt = float(C.PAN_RUMAH), float(C.TILT_RUMAH)
    elif mode == "manual":
        angka = []
        while arg and not arg[0].endswith(".py") and len(angka) < 2:
            try:
                angka.append(float(arg[0]))
            except ValueError:
                break
            arg.pop(0)
        if len(angka) == 1:
            raise SystemExit("Tulis dua angka: pan lalu tilt. Contoh: python lemas.py manual 115 180")
        minta = angka or [float(MANUAL_PAN), float(MANUAL_TILT)]
        pan, tilt = S._batasi(minta[0], C.PAN_BATAS), S._batasi(minta[1], C.TILT_BATAS)
        if [pan, tilt] != minta:
            print(f"Dibatasi config.py (pan {C.PAN_BATAS}, tilt {C.TILT_BATAS}): dipakai pan {pan:g}, tilt {tilt:g}")
    if not arg:
        return mode, pan, tilt, None, []
    if not arg[0].endswith(".py"):
        raise SystemExit(f"Tidak dikenal: {arg[0]}\n{__doc__}")
    file = os.path.abspath(arg[0])
    if not os.path.isfile(file):                   # dijalankan dari folder lain: cari di folder lemas.py
        file = os.path.join(HERE, arg[0])
    if not os.path.isfile(file):
        raise SystemExit(f"File tidak ditemukan: {arg[0]}")
    if os.path.dirname(file) != HERE:
        raise SystemExit(f"{arg[0]} ada di folder lain (config.py dan servo.py-nya berbeda). "
                         "Salin lemas.py ke folder itu, lalu jalankan dari sana.")
    if os.path.basename(file) == os.path.basename(__file__):
        raise SystemExit("lemas.py tidak bisa menjalankan dirinya sendiri.")
    if mode == "lemas" and os.path.basename(file) in KHUSUS_SERVO:
        raise SystemExit(f"{arg[0]} tugasnya menggerakkan servo, jadi tidak bisa dalam mode lemas. "
                         f"Jalankan langsung: python {arg[0]}")
    return mode, pan, tilt, file, arg[1:]


def _berhenti_rapi(*_):
    raise KeyboardInterrupt


def main():
    if len(sys.argv) > 1 and sys.argv[1] in ("-h", "--help", "?"):
        print(__doc__)
        return
    mode, pan, tilt, file, pilihan = baca_argumen(sys.argv[1:])

    for pid, cmd in program_lain():
        print(f"PERINGATAN: program lain sedang jalan dan bisa ikut menggerakkan servo -> PID {pid}: {cmd}\n"
              f"            Hentikan dulu: sudo systemctl stop robot   atau   kill {pid}", flush=True)

    if mode == "lemas":
        ok = lemas_terus()
        time.sleep(0.5)
        nyala = [p for p in _kanal() if open(p).read().strip() == "1"]
        if not ok:
            raise SystemExit("Servo BELUM lemas. Coba: sudo python3 lemas.py")
        if nyala:
            raise SystemExit("Servo BELUM lemas: pulsa menyala lagi, berarti ada program lain yang menggerakkan servo.")
        print("Servo LEMAS (pulsa mati).", flush=True)
    else:
        ke_posisi(pan, tilt)
        print(f"Servo dilepas, lalu ke {'POSISI' if mode == 'lepas' else mode.upper()}: pan {pan:g}, tilt {tilt:g} (ditahan)."
              + ("" if file else " Untuk melemaskan: python lemas.py"), flush=True)
    if file is None:
        return

    print(f"Menjalankan {os.path.basename(file)} {' '.join(pilihan)}\n", flush=True)
    signal.signal(signal.SIGTERM, _berhenti_rapi)      # kill / SSH putus: bagian finally di bawah tetap jalan
    signal.signal(signal.SIGHUP, _berhenti_rapi)
    sys.argv = [file] + pilihan
    sys.modules["lemas"] = sys.modules["__main__"]    # file yang juga berisi 'import lemas' memakai modul yang sama
    if S.SERVO_AKTIF and os.path.basename(file) not in PUNYA_TERMINAL:
        perintah()
    try:
        runpy.run_path(file, run_name="__main__")
    except KeyboardInterrupt:
        pass
    finally:
        if lemas_terus():
            print("Program selesai, servo LEMAS.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
