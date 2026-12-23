"""
KALIBRASI SERVO PAN-TILT + KAMERA LANGSUNG DI BROWSER (proyek tracking_daun)

  python kalibrasi_servo.py                  # buka http://<ip-pi>:8080 di laptop/HP satu WiFi
  python kalibrasi_servo.py --tanpa-batas    # slider boleh 0..180 (untuk MENCARI batas baru; hati-hati braket)
  python kalibrasi_servo.py --dummy          # tanpa servo (cek tampilan kamera saja)
  python kalibrasi_servo.py --stream 0       # hanya terminal, tanpa browser

Di layar kamera: garis silang merah = tengah gambar, 5 kolom + kotak tengah (sama dengan robot), garis putus merah =
batas "dekat" halangan (HALANGAN_Y_BAWAH). Pakai garis silang untuk meluruskan kamera ke depan dan garis mendatar
untuk cek datar.

Semua gerakan HALUS: perintah hanya mengubah sudut tujuan, thread penggerak membawa servo ke sana dengan kecepatan
terbatas (bawaan 60 derajat/detik) -> tidak menyentak, arus servo kecil.

Yang bisa diatur lalu disimpan ke config.py (cadangan otomatis: config.py.bak):
  PAN_RUMAH, TILT_RUMAH         posisi rumah (kamera lurus ke depan & datar)
  PAN_BATAS, TILT_BATAS         sudut servo yang boleh dipakai (braket tidak membentur)
  PAN_TAMBAH_KE_KANAN           True kalau sudut pan bertambah = kamera menoleh ke KANAN
  TILT_TAMBAH_KE_ATAS           True kalau sudut tilt bertambah = kamera MENDONGAK
Motor DC tidak disentuh.
"""
import argparse
import math
import re
import signal
import threading
import time
from pathlib import Path

import cv2

import config as C
from kamera import Kamera
from kolom import gambar_kolom
import servo as servo_mod
from servo import HwPwmServo, ServoDummy, POSISI_PAN, POSISI_TILT, ke_posisi_awal

HERE = Path(__file__).resolve().parent
NAMA = ("pan", "tilt")


def _berhenti_rapi(*_):
    """SIGTERM (Pi dimatikan / kill) atau SIGHUP (SSH terputus) diperlakukan seperti Ctrl+C:
    blok finally tetap jalan -> servo kembali ke posisi default sebelum program selesai."""
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, _berhenti_rapi)
signal.signal(signal.SIGHUP, _berhenti_rapi)

BANTUAN = """
Perintah terminal:
  p 115 | t 180      servo pan / tilt ke sudut itu (bergerak halus)
  p +5  | t -2       geser relatif
  v 30               kecepatan gerak (derajat/detik)
  rumah              posisi sekarang = RUMAH (PAN_RUMAH & TILT_RUMAH)
  ke rumah           bawa kedua servo ke posisi rumah
  min p | max p      sudut pan sekarang  = batas minimum / maksimum (PAN_BATAS)
  min t | max t      sudut tilt sekarang = batas minimum / maksimum (TILT_BATAS)
  sapu p | sapu t    sapu pelan dari batas min ke max, lalu kembali ke rumah (cek braket tidak membentur)
  arah p kanan|kiri  "sudut pan bertambah membuat kamera ke ..."   -> PAN_TAMBAH_KE_KANAN
  arah t atas|bawah  "sudut tilt bertambah membuat kamera ke ..."  -> TILT_TAMBAH_KE_ATAS
  hasil              tampilkan nilai yang akan disimpan
  simpan             tulis ke config.py
  lepas              matikan pulsa servo (servo lemas)       ?  bantuan      q  keluar
"""

HALAMAN = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Kalibrasi Servo Pan-Tilt</title>
<style>
body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{width:100%;max-width:720px;background:#000;display:block;margin:6px auto}
#st{font-size:15px;margin:6px;min-height:1.3em}
.b{background:#222;border-radius:10px;margin:8px auto;padding:8px;max-width:720px}
input[type=range]{width:94%}
button{font-size:16px;padding:9px 12px;margin:3px;border:0;border-radius:8px;background:#37474f;color:#fff}
.s{background:#2e7d32}.w{background:#c62828}.k{background:#5d4037}
h3{margin:4px 0;font-size:17px}small{color:#9e9e9e}
</style></head><body>
<div id="st">menghubungkan...</div>
<img src="/video" alt="menunggu gambar kamera...">
<div class="b"><h3>PAN (bawah, geleng): <span id="vpan">-</span>&deg; <small id="bpan"></small></h3>
<input type="range" id="rpan" min="0" max="180" step="1" oninput="geser('pan',this.value)"><br>
<button onclick="rel('pan',-5)">-5</button><button onclick="rel('pan',-1)">-1</button>
<button onclick="rel('pan',1)">+1</button><button onclick="rel('pan',5)">+5</button>
<button class="k" onclick="cmd({aksi:'batas',servo:'pan',ujung:'min'})">jadikan MIN</button>
<button class="k" onclick="cmd({aksi:'batas',servo:'pan',ujung:'max'})">jadikan MAX</button>
<button onclick="cmd({aksi:'sapu',servo:'pan'})">sapu</button><br>
<small>Sudut pan BERTAMBAH membuat kamera ke:</small>
<button onclick="cmd({aksi:'arah',servo:'pan',nilai:true})">KANAN</button>
<button onclick="cmd({aksi:'arah',servo:'pan',nilai:false})">KIRI</button></div>
<div class="b"><h3>TILT (atas, angguk): <span id="vtilt">-</span>&deg; <small id="btilt"></small></h3>
<input type="range" id="rtilt" min="0" max="180" step="1" oninput="geser('tilt',this.value)"><br>
<button onclick="rel('tilt',-5)">-5</button><button onclick="rel('tilt',-1)">-1</button>
<button onclick="rel('tilt',1)">+1</button><button onclick="rel('tilt',5)">+5</button>
<button class="k" onclick="cmd({aksi:'batas',servo:'tilt',ujung:'min'})">jadikan MIN</button>
<button class="k" onclick="cmd({aksi:'batas',servo:'tilt',ujung:'max'})">jadikan MAX</button>
<button onclick="cmd({aksi:'sapu',servo:'tilt'})">sapu</button><br>
<small>Sudut tilt BERTAMBAH membuat kamera:</small>
<button onclick="cmd({aksi:'arah',servo:'tilt',nilai:true})">NAIK</button>
<button onclick="cmd({aksi:'arah',servo:'tilt',nilai:false})">TURUN</button></div>
<div class="b">
<button class="s" onclick="cmd({aksi:'rumah'})">jadikan RUMAH (posisi sekarang)</button>
<button onclick="cmd({aksi:'ke_rumah'})">ke RUMAH</button>
<small>kecepatan</small> <input id="kec" type="number" value="60" min="5" max="300" style="width:60px;font-size:16px"
 onchange="cmd({aksi:'kecepatan',nilai:+this.value})"> &deg;/s
<p id="hs" style="font-family:monospace;font-size:14px;text-align:left;white-space:pre-wrap;margin:6px 10px"></p>
<button class="s" onclick="if(confirm('Tulis hasil ke config.py?'))cmd({aksi:'simpan'})">SIMPAN ke config.py</button>
<button class="w" onclick="cmd({aksi:'lepas'})">lepas servo</button></div>
<script>
let kirimT=null,sibuk={pan:0,tilt:0};
function cmd(d){return fetch('/cmd',{method:'POST',body:JSON.stringify(d)}).then(r=>r.json()).then(tampil)}
function geser(s,v){sibuk[s]=Date.now();document.getElementById('v'+s).textContent=v;
  clearTimeout(kirimT);kirimT=setTimeout(()=>cmd({aksi:'set',servo:s,sudut:+v}),80)}
function rel(s,d){sibuk[s]=0;cmd({aksi:'rel',servo:s,delta:d})}
function tampil(d){document.getElementById('st').textContent=d.error?('ERROR: '+d.error):(d.pesan||d.status);
  let i=d.info;if(!i)return;
  for(const s of ['pan','tilt']){
    let r=document.getElementById('r'+s);r.min=i.slider[s][0];r.max=i.slider[s][1];
    if(Date.now()-sibuk[s]>700)r.value=i.tujuan[s];
    document.getElementById('v'+s).textContent=i.sudut[s].toFixed(0)+(i.aktif[s]?'':' (lemas)');
    document.getElementById('b'+s).textContent='batas '+i.hasil[s=='pan'?'PAN_BATAS':'TILT_BATAS'].join('..');}
  document.getElementById('hs').textContent=Object.entries(i.hasil).map(([k,v])=>k+' = '+JSON.stringify(v)).join('\\n');}
function cek(){fetch('/status').then(r=>r.json()).then(tampil).catch(()=>{
  document.getElementById('st').textContent='program kalibrasi tidak terhubung'})}
setInterval(cek,500);cek();
</script></body></html>""".encode()


def tulis_config(hasil):
    """Ganti nilai di config.py, komentar di belakang baris dipertahankan. Cadangan: config.py.bak."""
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
    for f in (HERE / "__pycache__").glob("config.*.pyc"):   # supaya program berikutnya pasti membaca nilai baru
        try:
            f.unlink()
        except OSError:
            pass


class Kalibrasi:
    """Dua servo + thread penggerak halus. Semua perintah hanya mengubah self.tujuan."""

    def __init__(self, dummy=False, tanpa_batas=False):
        self.tanpa_batas = tanpa_batas
        self.hasil = {"PAN_RUMAH": int(C.PAN_RUMAH), "TILT_RUMAH": int(C.TILT_RUMAH),
                      "PAN_BATAS": [int(min(C.PAN_BATAS)), int(max(C.PAN_BATAS))],
                      "TILT_BATAS": [int(min(C.TILT_BATAS)), int(max(C.TILT_BATAS))],
                      "PAN_TAMBAH_KE_KANAN": bool(C.PAN_TAMBAH_KE_KANAN),
                      "TILT_TAMBAH_KE_ATAS": bool(C.TILT_TAMBAH_KE_ATAS)}
        awal = {"pan": float(POSISI_PAN), "tilt": float(POSISI_TILT)}     # posisi awal manual dari servo.py
        jenis = ServoDummy if dummy else HwPwmServo
        self.servo = {"pan": jenis(C.SERVO_PAN_PIN, awal["pan"]), "tilt": jenis(C.SERVO_TILT_PIN, awal["tilt"])}
        ke_posisi_awal(self.servo["pan"], self.servo["tilt"])           # matikan pulsa pan 2x, lalu posisi default 2x
        self.posisi = dict(awal)                   # sudut yang sudah dikirim ke servo
        self.tujuan = dict(awal)
        self.kecepatan = 60.0                      # derajat/detik
        self.lemas = {"pan": False, "tilt": False}
        self.sapu_jalan = False
        self.lock = threading.Lock()
        self.jalan = True
        self.driver = "dummy (servo tidak bergerak)" if dummy else "PWM hardware"
        threading.Thread(target=self._penggerak, daemon=True).start()

    # ---------------- batas
    def slider(self, nama):
        if self.tanpa_batas:
            return [0, 180]
        return list(self.hasil["PAN_BATAS" if nama == "pan" else "TILT_BATAS"])

    def _batasi(self, nama, a):
        lo, hi = self.slider(nama)
        return max(lo, min(hi, float(a)))

    # ---------------- gerak halus
    def _penggerak(self, dt=0.01):
        while self.jalan:
            with self.lock:
                for n in NAMA:
                    if self.lemas[n]:
                        continue
                    beda = self.tujuan[n] - self.posisi[n]
                    if abs(beda) < 0.05:
                        continue
                    langkah = self.kecepatan * dt
                    self.posisi[n] += max(-langkah, min(langkah, beda))
                    self.servo[n].atur(self.posisi[n])
            time.sleep(dt)

    def ke(self, nama, sudut):
        with self.lock:
            self.tujuan[nama] = self._batasi(nama, sudut)
            if self.lemas[nama]:                   # servo dilepas: posisi sebenarnya tidak diketahui
                self.lemas[nama] = False
                self.posisi[nama] = self.tujuan[nama]
                self.servo[nama].atur(self.posisi[nama])
        return self.tujuan[nama]

    def sampai(self, nama, batas_s=15):
        t0 = time.monotonic()
        while abs(self.tujuan[nama] - self.posisi[nama]) > 0.1 and time.monotonic() - t0 < batas_s:
            time.sleep(0.02)

    def sapu(self, nama):
        if self.sapu_jalan:
            return
        self.sapu_jalan = True
        try:
            lo, hi = self.slider(nama)
            rumah = self.hasil["PAN_RUMAH" if nama == "pan" else "TILT_RUMAH"]
            for a in (lo, hi, rumah):
                self.ke(nama, a)
                self.sampai(nama)
                time.sleep(0.4)
        finally:
            self.sapu_jalan = False

    def lepas(self):
        with self.lock:
            for n in NAMA:
                self.servo[n].lepas()
                self.lemas[n] = True

    def segarkan(self, jeda=0.3):
        """Otomatis melakukan 'lepas' lalu menyalakan lagi (tilt dulu, lalu pan) di sudut yang sama."""
        with self.lock:
            for n in NAMA:
                self.servo[n].lepas()
            time.sleep(jeda)
            for n in ("tilt", "pan"):
                if not self.lemas[n]:
                    self.servo[n].atur(self.posisi[n])
                    time.sleep(jeda)

    # ---------------- hasil
    def jadikan_rumah(self):
        self.hasil["PAN_RUMAH"] = round(self.tujuan["pan"])     # tujuan = angka di slider (servo sedang/sudah ke sana)
        self.hasil["TILT_RUMAH"] = round(self.tujuan["tilt"])
        return f"RUMAH = pan {self.hasil['PAN_RUMAH']}, tilt {self.hasil['TILT_RUMAH']}"

    def jadikan_batas(self, nama, ujung):
        k = "PAN_BATAS" if nama == "pan" else "TILT_BATAS"
        lo, hi = self.hasil[k]
        a = round(self.tujuan[nama])
        lo, hi = (a, hi) if ujung == "min" else (lo, a)
        self.hasil[k] = [min(lo, hi), max(lo, hi)]
        return f"{k} = {self.hasil[k][0]}..{self.hasil[k][1]}"

    def info(self):
        return {"sudut": dict(self.posisi), "tujuan": dict(self.tujuan),
                "aktif": {n: not self.lemas[n] for n in NAMA},
                "slider": {n: self.slider(n) for n in NAMA}, "hasil": self.hasil}

    def status(self):
        return (f"pan {self.posisi['pan']:.0f} | tilt {self.posisi['tilt']:.0f}  (rumah {self.hasil['PAN_RUMAH']}/"
                f"{self.hasil['TILT_RUMAH']}, {self.driver})")

    def peringatan_rumah(self):
        """Posisi rumah harus di dalam batas, kalau tidak tracking_daun.py tidak bisa ke sana."""
        out = []
        for n, kr, kb in (("pan", "PAN_RUMAH", "PAN_BATAS"), ("tilt", "TILT_RUMAH", "TILT_BATAS")):
            lo, hi = self.hasil[kb]
            if not lo <= self.hasil[kr] <= hi:
                out.append(f"{kr} {self.hasil[kr]} di luar {kb} {lo}..{hi}")
        return "; ".join(out)

    def simpan(self):
        cek = self.peringatan_rumah()
        if cek:
            raise ValueError("TIDAK disimpan: " + cek)
        tulis_config(self.hasil)
        return "config.py diperbarui (cadangan: config.py.bak)"

    def close(self):
        with self.lock:                            # keluar: ke posisi awal manual (servo.py), tanpa dibatasi slider
            self.tujuan["pan"], self.tujuan["tilt"] = float(POSISI_PAN), float(POSISI_TILT)
            for n in NAMA:
                self.lemas[n] = False
        self.sampai("pan", 6)
        self.sampai("tilt", 6)
        self.jalan = False
        time.sleep(0.05)
        self.servo["pan"].lepas()                 # tilt tetap menahan kamera (pulsa PWM hardware tetap menyala)

    # ---------------- perintah dari browser
    def perintah_web(self, d):
        a, n = d.get("aksi"), d.get("servo")
        if a == "set" and n in NAMA:
            self.ke(n, float(d["sudut"]))
        elif a == "rel" and n in NAMA:
            self.ke(n, self.tujuan[n] + float(d["delta"]))
        elif a == "batas" and n in NAMA:
            return {"pesan": self.jadikan_batas(n, d.get("ujung"))}
        elif a == "sapu" and n in NAMA:
            threading.Thread(target=self.sapu, args=(n,), daemon=True).start()
        elif a == "arah" and n in NAMA:
            k = "PAN_TAMBAH_KE_KANAN" if n == "pan" else "TILT_TAMBAH_KE_ATAS"
            self.hasil[k] = bool(d.get("nilai"))
            return {"pesan": f"{k} = {self.hasil[k]}"}
        elif a == "rumah":
            return {"pesan": self.jadikan_rumah()}
        elif a == "ke_rumah":
            self.ke("pan", self.hasil["PAN_RUMAH"])
            self.ke("tilt", self.hasil["TILT_RUMAH"])
        elif a == "kecepatan":
            self.kecepatan = max(5.0, min(300.0, float(d.get("nilai", 60))))
        elif a == "simpan":
            return {"pesan": self.simpan()}
        elif a == "lepas":
            self.lepas()
            return {"pesan": "servo dilepas (lemas). Gerakkan slider untuk menyalakan lagi."}
        return {}


def gambar(frame, kal):
    """Garis bantu di atas gambar kamera: silang tengah, sepertiga, kotak tengah tracking, sudut servo."""
    s = 640 / frame.shape[1] if frame.shape[1] < 640 else 1.0
    if s != 1.0:
        frame = cv2.resize(frame, None, fx=s, fy=s, interpolation=cv2.INTER_LINEAR)
    h, w = frame.shape[:2]
    gambar_kolom(frame, y_atas=30, garis_halangan=getattr(C, "HALANGAN_Y_BAWAH", None))   # 5 kolom + kotak tengah
    cv2.line(frame, (w // 2, 0), (w // 2, h), (0, 0, 255), 1)          # silang tengah penuh
    cv2.line(frame, (0, h // 2), (w, h // 2), (0, 0, 255), 1)
    cv2.circle(frame, (w // 2, h // 2), 6, (0, 0, 255), 2)
    i = kal.info()
    cv2.rectangle(frame, (0, 0), (w, 30), (0, 0, 0), -1)
    teks = (f"pan {i['sudut']['pan']:.0f}  tilt {i['sudut']['tilt']:.0f}   |   rumah "
            f"{kal.hasil['PAN_RUMAH']}/{kal.hasil['TILT_RUMAH']}   batas pan {kal.hasil['PAN_BATAS'][0]}-"
            f"{kal.hasil['PAN_BATAS'][1]} tilt {kal.hasil['TILT_BATAS'][0]}-{kal.hasil['TILT_BATAS'][1]}")
    cv2.putText(frame, teks, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
    return frame


def loop_kamera(kal, stream, berhenti):
    try:
        kamera = Kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS)
    except RuntimeError as e:
        stream.status = "KAMERA TIDAK BISA DIBUKA: " + str(e).splitlines()[0]
        print(e, flush=True)
        kal.segarkan()
        return
    kal.segarkan()                                 # kamera sudah menyala -> servo dimatikan sebentar lalu dinyalakan lagi
    t = 0.0
    try:
        while not berhenti.is_set():
            if not stream.ditonton:
                time.sleep(0.1)
                continue
            frame = kamera.read(lebih_baru_dari=t)
            if frame is None:
                continue
            t = kamera.t
            stream.update(gambar(frame, kal))
            time.sleep(0.05)                         # ±15 FPS cukup untuk melihat posisi, CPU Pi 3 tetap longgar
    finally:
        kamera.close()


def interaktif(kal):
    print(BANTUAN)
    while True:
        try:
            baris = input(f"[pan {kal.tujuan['pan']:.0f} | tilt {kal.tujuan['tilt']:.0f}] > ").strip().lower().split()
        except EOFError:
            break
        if not baris:
            continue
        c, arg = baris[0], baris[1:]
        try:
            if c == "q":
                break
            elif c == "?":
                print(BANTUAN)
            elif c in ("p", "t") and arg:
                n = "pan" if c == "p" else "tilt"
                v = arg[0]
                print("  ->", kal.ke(n, kal.tujuan[n] + float(v) if v[0] in "+-" else float(v)))
            elif c == "v" and arg:
                kal.kecepatan = max(5.0, min(300.0, float(arg[0])))
            elif c == "rumah":
                print(" ", kal.jadikan_rumah())
            elif c == "ke" and arg[:1] == ["rumah"]:
                kal.ke("pan", kal.hasil["PAN_RUMAH"])
                kal.ke("tilt", kal.hasil["TILT_RUMAH"])
            elif c in ("min", "max") and arg[:1] in (["p"], ["t"]):
                print(" ", kal.jadikan_batas("pan" if arg[0] == "p" else "tilt", c))
            elif c == "sapu" and arg[:1] in (["p"], ["t"]):
                kal.sapu("pan" if arg[0] == "p" else "tilt")
            elif c == "arah" and len(arg) == 2:
                if arg[0] == "p" and arg[1] in ("kanan", "kiri"):
                    kal.hasil["PAN_TAMBAH_KE_KANAN"] = arg[1] == "kanan"
                elif arg[0] == "t" and arg[1] in ("atas", "bawah"):
                    kal.hasil["TILT_TAMBAH_KE_ATAS"] = arg[1] == "atas"
                else:
                    print("  contoh: arah p kanan | arah t atas")
            elif c == "hasil":
                for k, v in kal.hasil.items():
                    print(f"  {k} = {tuple(v) if isinstance(v, list) else v}")
                if kal.peringatan_rumah():
                    print("  PERINGATAN:", kal.peringatan_rumah())
            elif c == "simpan":
                print(" ", kal.simpan())
            elif c == "lepas":
                kal.lepas()
            else:
                print("  perintah tidak dikenal, ketik ? untuk bantuan")
        except (ValueError, IndexError) as e:
            print("  ", e)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stream", type=int, default=8080, metavar="PORT", help="port halaman browser (0 = mati)")
    ap.add_argument("--tanpa-batas", action="store_true", help="slider boleh 0..180 (untuk mencari batas baru)")
    ap.add_argument("--dummy", action="store_true", help="tanpa servo")
    a = ap.parse_args()
    servo_mod.PAKSA_BATAS = not a.tanpa_batas      # --tanpa-batas: mencari batas baru, pengaman servo.py dimatikan

    kal = Kalibrasi(dummy=a.dummy, tanpa_batas=a.tanpa_batas)
    fisik = {12: 32, 13: 33, 18: 12, 19: 35}
    print(f"Servo: {kal.driver}. Pan GPIO {C.SERVO_PAN_PIN} (pin {fisik.get(C.SERVO_PAN_PIN, '?')}), "
          f"tilt GPIO {C.SERVO_TILT_PIN} (pin {fisik.get(C.SERVO_TILT_PIN, '?')}). "
          f"Mulai di rumah pan {kal.posisi['pan']:.0f} | tilt {kal.posisi['tilt']:.0f}."
          + ("  MODE TANPA BATAS: gerakkan pelan, hentikan kalau braket membentur!" if a.tanpa_batas else ""),
          flush=True)
    berhenti = threading.Event()
    stream = None
    if a.stream:
        from stream import MjpegStream
        stream = MjpegStream(a.stream, halaman=HALAMAN, perintah=kal.perintah_web, info=kal.info)
        threading.Thread(target=loop_kamera, args=(kal, stream, berhenti), daemon=True).start()

        def status_loop():
            while not berhenti.is_set():
                stream.status = kal.status()
                time.sleep(0.3)
        threading.Thread(target=status_loop, daemon=True).start()
    else:
        kal.segarkan()                             # tanpa kamera: langsung segarkan pulsa servo
    try:
        interaktif(kal)
    except KeyboardInterrupt:
        print()
    finally:
        berhenti.set()
        kal.close()
        if stream:
            stream.close()
        print("Selesai. Servo kembali ke rumah; pan dilepas, tilt tetap menahan kamera.")


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
