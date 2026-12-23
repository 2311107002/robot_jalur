"""
KALIBRASI MOTOR: kecepatan saat MENJELAJAH, MENGERUK, MEMBUANG daun, dan BERPUTAR.

  python kalibrasi_motor.py             # buka http://<ip-pi>:8080 di HP/laptop (bisa dibawa sambil mengikuti robot)
  python kalibrasi_motor.py --dummy     # tanpa motor (cek halaman saja)
  python kalibrasi_motor.py --stream 0  # hanya terminal

Robot tidak punya encoder: jarak jalur dan sudut belok dihitung dari WAKTU x kecepatan terukur.
Karena itu setiap kecepatan harus DIUKUR, dan diukur ULANG setiap kali angkanya diubah.

Urutan yang disarankan (robot di LANTAI, rake terpasang, baterai penuh):
  1. PWM MIN   : naikkan duty mentah sampai robot TEPAT mulai berjalan -> "jadikan PWM MIN"
  2. LURUS     : "uji lurus"; melenceng ke kiri -> ketik "kekiri", melenceng ke kanan -> "kekanan", ulangi
  3. Tiap mode (jelajah / keruk / buang): atur kecepatan, "uji maju", lalu UKUR:
       tandai posisi awal (depan roda), "jalankan ukur" (robot maju N detik), ukur jaraknya dengan meteran,
       isi cm, "hitung" -> cm/detik
  4. PUTAR     : atur kecepatan, "jalankan ukur putar" (N detik), ukur sudut putarnya (busur / tanda di lantai),
       isi derajat, "hitung" -> derajat/detik. Cek dengan "uji putar 90°"
  5. Keruk & buang: atur lama keruk (detik), jumlah & jarak maju-mundur, cek dengan "uji keruk" / "uji buang"
  6. SIMPAN ke config.py (cadangan otomatis config.py.bak)
Tombol STOP (atau Ctrl+C) menghentikan motor kapan saja.
Servo kamera: saat program mulai dibawa ke posisi awal (PAN_RUMAH / TILT_RUMAH di config.py), lalu pan
dilepas dan tilt tetap ditahan selama kalibrasi motor. --tanpa-servo = servo tidak disentuh sama sekali.
"""
import argparse
import re
import signal
import threading
import time
from pathlib import Path

import config as C
import gerak as G
from gerak import Gerak

HERE = Path(__file__).resolve().parent
MODE = {"jelajah": ("SPEED_JELAJAH", "JELAJAH_CM_S"), "keruk": ("SPEED_KERUK", "KERUK_CM_S"),
        "buang": ("SPEED_BUANG", "BUANG_CM_S")}
KUNCI = ["SPEED_JELAJAH", "JELAJAH_CM_S", "SPEED_KERUK", "KERUK_CM_S", "SPEED_BUANG", "BUANG_CM_S",
         "SPEED_PUTAR", "PUTAR_DERAJAT_S", "PUTAR_TUNDA_S", "MOTOR_PWM_MIN", "MOTOR_KICK_S", "MOTOR_SKALA_KIRI", "MOTOR_SKALA_KANAN",
         "JELAJAH_MAJU_S", "JELAJAH_BERHENTI_S", "JELAJAH_LANGKAH_CM", "KERUK_S", "BUANG_ULANG", "BUANG_MAJU_CM", "BUANG_MUNDUR_AKHIR_CM"]


def _berhenti_rapi(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, _berhenti_rapi)
signal.signal(signal.SIGHUP, _berhenti_rapi)

BANTUAN = """
Perintah terminal (mode: j = jelajah, k = keruk, b = buang):
  j 50 | k 60 | b 60 | p 75     atur kecepatan jelajah / keruk / buang / putar (0..100)
  uji j [detik]                 maju sekian detik (bawaan 2) dengan kecepatan mode itu
  mundur j [detik]              mundur
  ukur j [detik]                maju untuk diukur (bawaan 3 s), lalu:  cm 45   -> cm/detik mode itu
  ukurputar [detik]             putar kanan untuk diukur (bawaan 2 s), lalu:  deg 170   -> derajat/detik
  kanan 90 | kiri 90            uji putar memakai derajat/detik sekarang, lalu:
  dapat 45                      sudut yang BENAR-BENAR ditempuh -> PUTAR_TUNDA_S dikoreksi otomatis
  tunda 0.15                    atur PUTAR_TUNDA_S manual (waktu motor mulai berputar)
  lurus [detik]                 maju lurus (jelajah) untuk cek melenceng
  kekiri [0.03] | kekanan       robot melenceng ke kiri / kanan saat lurus -> dikoreksi sedikit, lalu uji lagi
  skala 1.05 1.0                MOTOR_SKALA_KIRI KANAN (ditulis langsung)
  duty 50 [detik]               duty MENTAH % tanpa kompensasi (mencari PWM MIN), lalu:  pwmmin 50
  kick 0.15                     MOTOR_KICK_S
  keruk 3 | ujikeruk            lama keruk (detik) / uji keruk
  buang 3 12 30 | ujibuang      ulang, cm tiap maju-mundur, cm mundur akhir / uji buang
  langkah 10                    jelajah jalan-berhenti 10 langkah, ukur jarak totalnya, lalu:  cml 65  -> cm per langkah
  maju 0.3 | henti 1.5          lama tiap maju / berhenti saat jelajah (detik). henti 0 = jalan terus
  hasil | simpan | stop (atau s) | ? bantuan | q keluar
"""

HALAMAN = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Kalibrasi Motor</title>
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center;padding-bottom:20px}
#st{font-size:15px;margin:8px;min-height:1.3em}.b{background:#222;border-radius:10px;margin:8px auto;padding:8px;max-width:720px}
input[type=range]{width:92%}input[type=number]{width:70px;font-size:16px}
button{font-size:16px;padding:9px 12px;margin:3px;border:0;border-radius:8px;background:#37474f;color:#fff}
.s{background:#2e7d32}.w{background:#c62828}h3{margin:4px 0}small{color:#9e9e9e}
#stop{font-size:26px;padding:14px 60px;position:sticky;top:4px;z-index:9}</style></head><body>
<button id="stop" class="w" onclick="cmd({aksi:'stop'})">STOP</button>
<div id="st">menghubungkan...</div>
<div id="mode"></div>
<div class="b"><h3>PUTAR di tempat: kecepatan <span id="v_putar">-</span> <small id="u_putar"></small></h3>
<input type="range" min="0" max="100" id="r_putar" oninput="kec('putar',this.value)"><br>
<button onclick="cmd({aksi:'putar',deg:90})">uji putar kanan 90&deg;</button>
<button onclick="cmd({aksi:'putar',deg:-90})">uji putar kiri 90&deg;</button><br>
ukur: <input type="number" id="d_putar" value="2" step="0.5"> detik
<button onclick="cmd({aksi:'ukur_putar',detik:+d_putar.value})">jalankan ukur putar</button><br>
sudut terukur <input type="number" id="h_putar" placeholder="derajat">
<button class="s" onclick="cmd({aksi:'hitung_putar',deg:+h_putar.value})">hitung &deg;/detik</button></div>
<div class="b"><h3>LURUS (skala kiri / kanan)</h3>
kiri <input type="number" id="sk" step="0.01" min="0.5" max="1"> kanan <input type="number" id="sn" step="0.01" min="0.5" max="1">
<button onclick="cmd({aksi:'skala',kiri:+sk.value,kanan:+sn.value})">pakai</button>
<button onclick="cmd({aksi:'uji',mode:'jelajah',detik:3})">uji lurus 3 s</button><br>
<small>melenceng ke KANAN -> kecilkan KIRI; melenceng ke KIRI -> kecilkan KANAN</small></div>
<div class="b"><h3>PWM MIN (duty mentah tanpa kompensasi): <span id="v_duty">50</span> %</h3>
<input type="range" min="0" max="100" value="50" id="r_duty" oninput="v_duty.textContent=this.value"><br>
<button onclick="cmd({aksi:'duty',duty:+r_duty.value,detik:1})">uji 1 s</button>
<button class="s" onclick="cmd({aksi:'pwmmin',nilai:+r_duty.value})">jadikan PWM MIN</button>
<small id="u_pwm"></small><br>
kick <input type="number" id="kick" step="0.05" min="0" max="0.5"> s
<button onclick="cmd({aksi:'kick',nilai:+kick.value})">pakai</button></div>
<div class="b"><h3>KERUK &amp; BUANG</h3>
lama keruk <input type="number" id="ks" step="0.5"> s
<button onclick="cmd({aksi:'set',kunci:'KERUK_S',nilai:+ks.value})">pakai</button>
<button onclick="cmd({aksi:'uji_keruk'})">uji keruk</button><br>
buang: <input type="number" id="bu" step="1"> x maju-mundur <input type="number" id="bc" step="1"> cm,
mundur akhir <input type="number" id="bm" step="5"> cm
<button onclick="cmd({aksi:'buang_set',ulang:+bu.value,cm:+bc.value,akhir:+bm.value})">pakai</button>
<button onclick="cmd({aksi:'uji_buang'})">uji buang</button></div>
<div class="b"><pre id="hs" style="text-align:left;font-size:13px;white-space:pre-wrap;margin:4px"></pre>
<button class="s" onclick="if(confirm('Tulis hasil ke config.py?'))cmd({aksi:'simpan'})">SIMPAN ke config.py</button></div>
<script>
const M={jelajah:'MENJELAJAH (jalan di jalur)',keruk:'MENGERUK (menyerok daun)',buang:'MEMBUANG (maju-mundur di mark)'};
let html='';for(const m in M){html+=`<div class="b"><h3>${M[m]}: kecepatan <span id="v_${m}">-</span> <small id="u_${m}"></small></h3>
<input type="range" min="0" max="100" id="r_${m}" oninput="kec('${m}',this.value)"><br>
<button onclick="cmd({aksi:'uji',mode:'${m}',detik:2})">uji maju 2 s</button>
<button onclick="cmd({aksi:'uji',mode:'${m}',detik:2,mundur:true})">uji mundur 2 s</button><br>
ukur: <input type="number" id="d_${m}" value="3" step="0.5"> detik
<button onclick="cmd({aksi:'ukur',mode:'${m}',detik:+document.getElementById('d_${m}').value})">jalankan ukur</button><br>
jarak terukur <input type="number" id="h_${m}" placeholder="cm">
<button class="s" onclick="cmd({aksi:'hitung',mode:'${m}',cm:+document.getElementById('h_${m}').value})">hitung cm/detik</button></div>`}
document.getElementById('mode').innerHTML=html;
let sibuk=0,isi=0;
function cmd(d){return fetch('/cmd',{method:'POST',body:JSON.stringify(d)}).then(r=>r.json()).then(tampil)}
function kec(m,v){sibuk=Date.now();document.getElementById('v_'+m).textContent=v;cmd({aksi:'kecepatan',mode:m,nilai:+v})}
function tampil(d){st.textContent=d.error?('ERROR: '+d.error):(d.pesan||d.status);let i=d.info;if(!i)return;
  const h=i.hasil;
  if(Date.now()-sibuk>800){for(const m of ['jelajah','keruk','buang','putar']){
    const k=m=='putar'?'SPEED_PUTAR':'SPEED_'+m.toUpperCase();document.getElementById('r_'+m).value=h[k];
    document.getElementById('v_'+m).textContent=h[k];}}
  for(const m of ['jelajah','keruk','buang'])document.getElementById('u_'+m).textContent=
    h[m.toUpperCase()+'_CM_S']+' cm/s'+(i.perlu_ukur.includes(m)?'  (UKUR ULANG!)':'');
  u_putar.textContent=h.PUTAR_DERAJAT_S+' °/s'+(i.perlu_ukur.includes('putar')?'  (UKUR ULANG!)':'');
  u_pwm.textContent='PWM MIN sekarang '+h.MOTOR_PWM_MIN+' %';
  if(!isi){sk.value=h.MOTOR_SKALA_KIRI;sn.value=h.MOTOR_SKALA_KANAN;kick.value=h.MOTOR_KICK_S;ks.value=h.KERUK_S;
    bu.value=h.BUANG_ULANG;bc.value=h.BUANG_MAJU_CM;bm.value=h.BUANG_MUNDUR_AKHIR_CM;isi=1;}
  hs.textContent=Object.entries(h).map(([k,v])=>k+' = '+v).join('\\n');}
setInterval(()=>fetch('/status').then(r=>r.json()).then(tampil).catch(()=>st.textContent='tidak terhubung'),600);
</script></body></html>""".encode()


def tulis_config(hasil):
    """Ganti nilai di config.py, komentar di belakang baris dipertahankan. Cadangan: config.py.bak."""
    p = HERE / "config.py"
    s = p.read_text()
    (HERE / "config.py.bak").write_text(s)
    for k, v in hasil.items():
        nilai = repr(round(v, 3)) if isinstance(v, float) else repr(v)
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


class KalMotor:
    def __init__(self, dummy=False, servo=None):
        from motor import Motor, MotorDummy
        self.servo = servo                  # PanTilt atau None
        self.motor = MotorDummy() if dummy else Motor()
        self.g = Gerak(self.motor)
        self.hasil = {k: getattr(C, k) for k in KUNCI}
        self.perlu_ukur = set()
        self.ukur = None                    # (mode, detik) ukur terakhir menunggu hasil meteran
        self.ukur_putar = None
        self._duty_timer = None

    def _servo_default(self):
        """Tidak melakukan apa-apa: servo sudah dibawa ke posisi awal lalu dimatikan saat program mulai
        (servo yang menyala bergetar dan berisik selama kalibrasi motor)."""
        return

    def _pakai(self, k, v):
        """Nilai baru langsung dipakai uji berikutnya (config di memori), disimpan ke file saat SIMPAN."""
        self.hasil[k] = v
        setattr(C, k, v)

    def stop(self):
        if self._duty_timer:
            self._duty_timer.cancel()
        self.g.stop()
        self.motor.drive(0, 0)
        return "STOP"

    # ---- perintah
    def kecepatan(self, mode, v):
        v = int(max(0, min(100, v)))
        k = "SPEED_PUTAR" if mode == "putar" else MODE[mode][0]
        if self.hasil[k] != v:
            self._pakai(k, v)
            self.perlu_ukur.add(mode)
        return f"kecepatan {mode} = {v}" + ("  -> UKUR ULANG cm/s" if mode != "putar" else "  -> UKUR ULANG °/s")

    def uji(self, mode, detik=2.0, mundur=False):
        self._servo_default()
        detik = max(0.2, min(5.0, float(detik)))
        self.g.jalankan(G.maju_waktu(detik, mode, mundur=mundur))
        return f"{'mundur' if mundur else 'maju'} {detik:.1f} s, kecepatan {mode} {self.hasil[MODE[mode][0]]}"

    def mulai_ukur(self, mode, detik=3.0):
        self._servo_default()
        detik = max(1.0, min(10.0, float(detik)))
        self.ukur = (mode, detik)
        self.g.jalankan(G.maju_waktu(detik, mode))
        return f"UKUR {mode}: maju {detik:.1f} s. Ukur jaraknya dengan meteran, lalu isi cm dan tekan hitung"

    def uji_langkah(self, n=10):
        n = max(1, min(30, int(n)))
        if self.hasil["JELAJAH_BERHENTI_S"] <= 0:
            raise ValueError("jalan-berhenti sedang mati (henti 0). Ketik: henti 1.5")
        self.langkah_terakhir = n
        self.g.jalankan(G.maju_cm(n * float(self.hasil["JELAJAH_LANGKAH_CM"]), "jelajah"))
        return (f"{n} langkah: maju {self.hasil['JELAJAH_MAJU_S']} s, berhenti {self.hasil['JELAJAH_BERHENTI_S']} s. "
                "Ukur jarak totalnya, lalu ketik:  cml <cm>")

    def hitung_langkah(self, cm):
        if not getattr(self, "langkah_terakhir", None):
            raise ValueError("jalankan 'langkah 10' dulu")
        if cm <= 0:
            raise ValueError("isi jarak (cm) lebih dari 0")
        self._pakai("JELAJAH_LANGKAH_CM", round(cm / self.langkah_terakhir, 2))
        return f"JELAJAH_LANGKAH_CM = {self.hasil['JELAJAH_LANGKAH_CM']} cm. Ketik simpan"

    def melenceng(self, sisi, langkah=0.03):
        """Robot melenceng ke sisi itu -> sisi itu dikuatkan. Sisi yang lebih kuat selalu 1.0 supaya tidak macet."""
        langkah = max(0.005, min(0.2, float(langkah)))
        r = float(self.hasil["MOTOR_SKALA_KIRI"]) / max(float(self.hasil["MOTOR_SKALA_KANAN"]), 0.01)
        r = max(0.6, min(1.6, r + (langkah if sisi == "kiri" else -langkah)))
        self._pakai("MOTOR_SKALA_KIRI", round(max(r, 1.0), 3))
        self._pakai("MOTOR_SKALA_KANAN", round(max(1.0 / r, 1.0), 3))
        return (f"MOTOR_SKALA_KIRI = {self.hasil['MOTOR_SKALA_KIRI']}, MOTOR_SKALA_KANAN = "
                f"{self.hasil['MOTOR_SKALA_KANAN']}. Uji lagi: langkah 10. Sudah lurus -> simpan")

    def hitung(self, mode, cm):
        if not self.ukur or self.ukur[0] != mode:
            raise ValueError(f"jalankan ukur {mode} dulu")
        if cm <= 0:
            raise ValueError("isi jarak (cm) lebih dari 0")
        v = round(cm / self.ukur[1], 2)
        self._pakai(MODE[mode][1], v)
        self.perlu_ukur.discard(mode)
        self.ukur = None
        return f"{MODE[mode][1]} = {v} cm/detik (kecepatan {self.hasil[MODE[mode][0]]})"

    def mulai_ukur_putar(self, detik=2.0):
        self._servo_default()
        detik = max(0.5, min(6.0, float(detik)))
        self.ukur_putar = detik
        s = float(self.hasil["SPEED_PUTAR"])
        self.g.jalankan({"nama": f"ukur putar {detik:.1f} s", "kiri": s, "kanan": -s, "durasi": detik,
                         "v": 0.0, "w": 0.0})
        return f"UKUR PUTAR: putar kanan {detik:.1f} s. Ukur sudutnya, isi derajat, tekan hitung"

    def hitung_putar(self, deg):
        if not self.ukur_putar:
            raise ValueError("jalankan ukur putar dulu")
        if deg <= 0:
            raise ValueError("isi sudut (derajat) lebih dari 0")
        w = round(deg / self.ukur_putar, 1)
        self._pakai("PUTAR_DERAJAT_S", w)
        self.perlu_ukur.discard("putar")
        self.ukur_putar = None
        return f"PUTAR_DERAJAT_S = {w} derajat/detik (kecepatan {self.hasil['SPEED_PUTAR']})"

    def putar(self, deg):
        self._servo_default()
        aksi = G.putar(float(deg))
        self.g.jalankan(aksi)
        self.putar_terakhir = abs(float(deg))
        return (f"putar {deg:+.0f}° ({aksi['durasi']:.2f} s = {abs(deg):.0f}/{self.hasil['PUTAR_DERAJAT_S']} + tunda "
                f"{self.hasil['PUTAR_TUNDA_S']} s). Ukur sudut sebenarnya lalu ketik:  dapat <derajat>")

    def dapat(self, deg_nyata):
        """Sudut putar sebenarnya dari perintah kanan/kiri terakhir -> PUTAR_TUNDA_S dikoreksi otomatis."""
        if not getattr(self, "putar_terakhir", None):
            raise ValueError("jalankan 'kanan 90' atau 'kiri 90' dulu")
        kurang = self.putar_terakhir - float(deg_nyata)       # derajat yang kurang (+) atau kebablasan (-)
        lama = float(self.hasil["PUTAR_TUNDA_S"])
        baru = round(max(0.0, lama + kurang / max(float(self.hasil["PUTAR_DERAJAT_S"]), 1.0)), 3)
        self._pakai("PUTAR_TUNDA_S", baru)
        return (f"perintah {self.putar_terakhir:.0f}°, nyata {float(deg_nyata):.0f}° -> PUTAR_TUNDA_S {lama} -> {baru} s. "
                "Ulangi 'kanan 90' untuk cek, lalu simpan")

    def duty(self, persen, detik=1.0):
        self._servo_default()
        self.stop()
        d = max(0.0, min(100.0, float(persen))) / 100.0
        self.motor.drive_duty(d, d)
        self._duty_timer = threading.Timer(max(0.2, min(3.0, float(detik))), lambda: self.motor.drive(0, 0))
        self._duty_timer.start()
        return f"duty mentah {persen:.0f} % selama {detik:.1f} s. Robot tepat mulai jalan? -> jadikan PWM MIN"

    def uji_keruk(self):
        self._servo_default()
        self.g.jalankan(G.maju_waktu(self.hasil["KERUK_S"], "keruk"))
        return f"keruk: maju {self.hasil['KERUK_S']} s kecepatan {self.hasil['SPEED_KERUK']} " \
               f"(≈ {self.hasil['KERUK_S'] * self.hasil['KERUK_CM_S']:.0f} cm)"

    def uji_buang(self):
        self._servo_default()
        aksi = []
        for _ in range(int(self.hasil["BUANG_ULANG"])):
            aksi += [G.maju_cm(self.hasil["BUANG_MAJU_CM"], "buang"), G.maju_cm(-self.hasil["BUANG_MAJU_CM"], "buang")]
        aksi.append(G.maju_cm(-self.hasil["BUANG_MUNDUR_AKHIR_CM"], "buang"))
        self.g.jalankan(*aksi)
        return f"buang: {self.hasil['BUANG_ULANG']}x maju-mundur {self.hasil['BUANG_MAJU_CM']} cm, mundur " \
               f"{self.hasil['BUANG_MUNDUR_AKHIR_CM']} cm"

    def simpan(self):
        tulis_config(self.hasil)
        peringatan = f"  PERINGATAN: belum diukur ulang: {', '.join(sorted(self.perlu_ukur))}" if self.perlu_ukur else ""
        return "config.py diperbarui (cadangan config.py.bak)." + peringatan

    def info(self):
        return {"hasil": self.hasil, "perlu_ukur": sorted(self.perlu_ukur)}

    def status(self):
        return f"motor: {self.g.nama_aksi} | perintah kiri {self.motor.perintah[0]:.0f}, kanan {self.motor.perintah[1]:.0f}"

    def perintah_web(self, d):
        a = d.get("aksi")
        aksi = {
            "stop": lambda: self.stop(),
            "kecepatan": lambda: self.kecepatan(d["mode"], d["nilai"]),
            "uji": lambda: self.uji(d["mode"], d.get("detik", 2), d.get("mundur", False)),
            "ukur": lambda: self.mulai_ukur(d["mode"], d.get("detik", 3)),
            "hitung": lambda: self.hitung(d["mode"], float(d.get("cm") or 0)),
            "ukur_putar": lambda: self.mulai_ukur_putar(d.get("detik", 2)),
            "hitung_putar": lambda: self.hitung_putar(float(d.get("deg") or 0)),
            "putar": lambda: self.putar(d["deg"]),
            "skala": lambda: (self._pakai("MOTOR_SKALA_KIRI", round(float(d["kiri"]), 3)),
                              self._pakai("MOTOR_SKALA_KANAN", round(float(d["kanan"]), 3)),
                              f"skala kiri {d['kiri']}, kanan {d['kanan']}")[-1],
            "duty": lambda: self.duty(d["duty"], d.get("detik", 1)),
            "pwmmin": lambda: (self._pakai("MOTOR_PWM_MIN", int(d["nilai"])), self.perlu_ukur.update(MODE),
                               self.perlu_ukur.add("putar"), f"MOTOR_PWM_MIN = {int(d['nilai'])} % -> ukur ulang semua")[-1],
            "kick": lambda: (self._pakai("MOTOR_KICK_S", round(float(d["nilai"]), 2)), f"kick {d['nilai']} s")[-1],
            "set": lambda: (self._pakai(d["kunci"], float(d["nilai"])), f"{d['kunci']} = {d['nilai']}")[-1]
            if d.get("kunci") in ("KERUK_S",) else "tidak boleh",
            "buang_set": lambda: (self._pakai("BUANG_ULANG", int(d["ulang"])), self._pakai("BUANG_MAJU_CM", float(d["cm"])),
                                  self._pakai("BUANG_MUNDUR_AKHIR_CM", float(d["akhir"])), "pengaturan buang dipakai")[-1],
            "uji_keruk": lambda: self.uji_keruk(),
            "uji_buang": lambda: self.uji_buang(),
            "simpan": lambda: self.simpan(),
        }.get(a)
        return {"pesan": aksi()} if aksi else {}

    def close(self):
        self.stop()
        self.g.close()
        self.motor.close()
        if self.servo is not None:            # servo sudah lemas sejak awal -> pastikan tetap mati
            self.servo.pan.lepas()            # tilt tetap ditahan


def interaktif(k):
    print(BANTUAN)
    kode = {"j": "jelajah", "k": "keruk", "b": "buang"}
    while True:
        try:
            b = input(f"[{k.status()}] > ").strip().lower().split()
        except EOFError:
            break
        if not b:
            continue
        c, arg = b[0], b[1:]
        try:
            if c == "q":
                break
            elif c in ("s", "stop"):
                print(" ", k.stop())
            elif c == "?":
                print(BANTUAN)
            elif c in ("j", "k", "b") and arg:
                print(" ", k.kecepatan(kode[c], float(arg[0])))
            elif c == "p" and arg:
                print(" ", k.kecepatan("putar", float(arg[0])))
            elif c in ("uji", "mundur") and arg and arg[0] in kode:
                print(" ", k.uji(kode[arg[0]], float(arg[1]) if len(arg) > 1 else 2.0, mundur=c == "mundur"))
            elif c == "ukur" and arg and arg[0] in kode:
                print(" ", k.mulai_ukur(kode[arg[0]], float(arg[1]) if len(arg) > 1 else 3.0))
            elif c == "cm" and arg:
                if not k.ukur:
                    print("  jalankan 'ukur j|k|b' dulu")
                else:
                    print(" ", k.hitung(k.ukur[0], float(arg[0])))
            elif c in ("kekiri", "kekanan"):
                print(" ", k.melenceng(c[2:], float(arg[0]) if arg else 0.03))
            elif c == "langkah":
                print(" ", k.uji_langkah(float(arg[0]) if arg else 10))
            elif c == "cml" and arg:
                print(" ", k.hitung_langkah(float(arg[0])))
            elif c in ("maju", "henti") and arg:
                kunci = "JELAJAH_MAJU_S" if c == "maju" else "JELAJAH_BERHENTI_S"
                k._pakai(kunci, max(0.1 if c == "maju" else 0.0, min(5.0, float(arg[0]))))
                print(f"  {kunci} = {k.hasil[kunci]} s" + ("  -> ukur ulang: langkah 10" if c == "maju" else ""))
            elif c == "ukurputar":
                print(" ", k.mulai_ukur_putar(float(arg[0]) if arg else 2.0))
            elif c == "deg" and arg:
                print(" ", k.hitung_putar(float(arg[0])))
            elif c == "dapat" and arg:
                print(" ", k.dapat(float(arg[0])))
            elif c == "tunda" and arg:
                k._pakai("PUTAR_TUNDA_S", max(0.0, float(arg[0])))
                print(f"  PUTAR_TUNDA_S = {k.hasil['PUTAR_TUNDA_S']} s")
            elif c in ("kanan", "kiri"):
                print(" ", k.putar((1 if c == "kanan" else -1) * float(arg[0] if arg else 90)))
            elif c == "lurus":
                print(" ", k.uji("jelajah", float(arg[0]) if arg else 3.0))
            elif c == "skala" and len(arg) == 2:
                print(" ", k.perintah_web({"aksi": "skala", "kiri": arg[0], "kanan": arg[1]})["pesan"])
            elif c == "duty" and arg:
                print(" ", k.duty(float(arg[0]), float(arg[1]) if len(arg) > 1 else 1.0))
            elif c == "pwmmin" and arg:
                print(" ", k.perintah_web({"aksi": "pwmmin", "nilai": arg[0]})["pesan"])
            elif c == "kick" and arg:
                print(" ", k.perintah_web({"aksi": "kick", "nilai": arg[0]})["pesan"])
            elif c == "keruk" and arg:
                print(" ", k.perintah_web({"aksi": "set", "kunci": "KERUK_S", "nilai": arg[0]})["pesan"])
            elif c == "ujikeruk":
                print(" ", k.uji_keruk())
            elif c == "buang" and len(arg) == 3:
                print(" ", k.perintah_web({"aksi": "buang_set", "ulang": arg[0], "cm": arg[1], "akhir": arg[2]})["pesan"])
            elif c == "ujibuang":
                print(" ", k.uji_buang())
            elif c == "hasil":
                for kk, v in k.hasil.items():
                    print(f"  {kk} = {v}")
                if k.perlu_ukur:
                    print("  belum diukur ulang:", ", ".join(sorted(k.perlu_ukur)))
            elif c == "simpan":
                print(" ", k.simpan())
            else:
                print("  perintah tidak dikenal, ketik ? untuk bantuan")
        except (ValueError, KeyError, IndexError) as e:
            print("  ", e)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stream", type=int, default=8080, metavar="PORT", help="port halaman browser (0 = mati)")
    ap.add_argument("--dummy", action="store_true", help="tanpa motor")
    ap.add_argument("--tanpa-servo", action="store_true", help="servo kamera tidak disentuh")
    a = ap.parse_args()
    servo = None
    if not a.tanpa_servo:
        from servo import PanTilt
        servo = PanTilt(dummy=a.dummy)
        from servo import POSISI_PAN, POSISI_TILT
        print(f"Servo: {servo.driver}" if servo.mati else
              f"Servo ke posisi awal manual: pan {POSISI_PAN} | tilt {POSISI_TILT} ({servo.driver})", flush=True)
    k = KalMotor(dummy=a.dummy, servo=servo)
    if servo is not None and not servo.mati:   # posisi awal sudah dikirim -> tunggu servo sampai, lalu MATIKAN pulsa
        time.sleep(1.0)
        servo.pan.lepas()                   # tilt tetap ditahan
        print("Servo sudah di posisi awal. Pan DIMATIKAN (lemas), tilt tetap ditahan, selama kalibrasi motor.",
              flush=True)
    print(f"Motor: {k.motor.nama}. Robot di LANTAI, siap dengan meteran. Tombol STOP / perintah 's' menghentikan motor.",
          flush=True)
    stream = None
    berhenti = threading.Event()
    if a.stream:
        from stream import MjpegStream
        stream = MjpegStream(a.stream, halaman=HALAMAN, perintah=k.perintah_web, info=k.info)

        def status_loop():
            while not berhenti.is_set():
                stream.status = k.status()
                time.sleep(0.1)
        threading.Thread(target=status_loop, daemon=True).start()
    try:
        interaktif(k)
    except KeyboardInterrupt:
        print()
    finally:
        berhenti.set()
        k.close()
        if stream:
            stream.close()
        print("Selesai, motor berhenti.")


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
