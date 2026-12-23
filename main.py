"""
ROBOT DETEKSI DAUN BERJALUR — program utama.

  python main.py                      # jalan penuh, lihat di browser: http://<ip-pi>:8080 (tombol JEDA / LANJUT)
  python main.py --tunda 15           # tunggu 15 detik sebelum bergerak (waktu meletakkan robot di titik awal)
  python main.py --tanpa-motor        # motor tidak bergerak (kamera, YOLO, servo, logika jalan) -> uji aman
  python main.py --dummy              # motor & servo tidak bergerak
  python main.py --source video.mp4 --dummy    # uji dari file video

Sebelum menjalankan: letakkan robot di TITIK AWAL jalur JALUR_MULAI (bawaan jalur 1 = titik tengah area),
menghadap arah jalur itu (jalur 1 = ke "atas" gambar jalur). Ukur dulu kecepatan dengan kalibrasi_motor.py.
Berhenti: Ctrl+C, tombol JEDA di browser, atau sudo systemctl stop robot (kalau dipasang otomatis).
Motor berhenti dan servo kembali ke posisi default setiap kali program selesai (Ctrl+C, kill, SSH putus).
"""
import argparse
import csv
import math
import os
import signal
import time
from pathlib import Path

import cv2

import config as C
from gerak import Gerak
from jalur import Jalur
from kamera import Kamera
from kolom import di_kotak_keruk, gambar_kolom, kolom_dari_x
from otak import Otak
from pelacak import PelacakTemplate
from servo import PanTilt

HERE = Path(__file__).resolve().parent
WARNA = {"daun": (40, 200, 40), "mark": (0, 0, 255), "Manusia": (255, 0, 200), "Object": (0, 165, 255)}


def _berhenti_rapi(*_):
    """SIGTERM (Pi dimatikan / systemctl stop / kill) atau SIGHUP (SSH putus) = Ctrl+C: blok finally tetap jalan."""
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, _berhenti_rapi)
signal.signal(signal.SIGHUP, _berhenti_rapi)

HALAMAN = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Robot Daun Berjalur</title>
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{width:100%;max-width:800px;background:#000;display:block;margin:6px auto}#st{font-size:15px;margin:6px}
button{font-size:20px;padding:12px 26px;margin:6px;border:0;border-radius:10px;color:#fff}
#jeda{background:#c62828}#lanjut{background:#2e7d32}
pre{text-align:left;max-width:800px;margin:6px auto;font-size:12px;white-space:pre-wrap;color:#aaa}</style>
</head><body><div id="st">menghubungkan...</div><img src="/video" alt="menunggu gambar kamera...">
<button id="jeda" onclick="cmd('jeda')">JEDA</button><button id="lanjut" onclick="cmd('lanjut')">LANJUT</button>
<pre id="lg"></pre>
<script>
function tampil(d){st.textContent=d.status;if(d.info)lg.textContent=d.info.peristiwa.join('\\n')}
function cmd(a){fetch('/cmd',{method:'POST',body:JSON.stringify({aksi:a})}).then(r=>r.json()).then(tampil)}
setInterval(()=>fetch('/status').then(r=>r.json()).then(tampil).catch(()=>{}),700)
</script></body></html>""".encode()


def peta_mini(frame, otak, x0, y0, ukuran=130):
    """Peta jalur kecil: garis jalur (kuning = jalur sekarang), posisi & arah robot dari odometri."""
    titik = [p for _, a, b in otak.jalur.daftar for p in (a, b)]
    xs, ys = [p[0] for p in titik], [p[1] for p in titik]
    rentang = max(max(xs) - min(xs), max(ys) - min(ys), 1.0)
    s = (ukuran - 24) / rentang
    cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2

    def px(p):
        return int(x0 + ukuran / 2 + (p[0] - cx) * s), int(y0 + ukuran / 2 - (p[1] - cy) * s)
    sub = frame[y0:y0 + ukuran, x0:x0 + ukuran]
    sub[:] = (sub * 0.35).astype(sub.dtype)
    for i, (n, a, b) in enumerate(otak.jalur.daftar):
        aktif = i == otak.jalur.i
        cv2.line(frame, px(a), px(b), (0, 220, 255) if aktif else (120, 120, 120), 2 if aktif else 1)
        m = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        cv2.putText(frame, str(n), (px(m)[0] + 2, px(m)[1] - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                    (0, 220, 255) if aktif else (160, 160, 160), 1, cv2.LINE_AA)
    x, y, th = otak.g.pose()
    p = px((x, y))
    ujung = (int(p[0] + 12 * math.sin(math.radians(th))), int(p[1] - 12 * math.cos(math.radians(th))))
    cv2.circle(frame, p, 5, (0, 0, 255) if otak.membawa else (255, 255, 255), -1)
    cv2.line(frame, p, ujung, (0, 0, 255) if otak.membawa else (255, 255, 255), 2)
    cv2.rectangle(frame, (x0, y0), (x0 + ukuran, y0 + ukuran), (90, 90, 90), 1)


def gambar(frame, otak, latar, fps, info_atas):
    s = 640 / frame.shape[1] if frame.shape[1] < 640 else 1.0
    if s != 1.0:
        frame = cv2.resize(frame, None, fx=s, fy=s, interpolation=cv2.INTER_LINEAR)
    h, w = frame.shape[:2]
    kunci = otak.state == "KUNCI" and otak.pengunci is not None
    hs = otak.hasil
    segar = hs is not None and time.monotonic() - hs["t_frame"] < 2.0
    terkunci = kunci and otak.pengunci.ket.startswith("TERKUNCI")
    if C.KERUK_LANGSUNG:                       # kotak yang berisi daun menjadi hijau
        terkunci = [kolom_dari_x((d[1] + d[3]) / 2, hs["W"], hs["H"]) for d in hs.get("daun", [])
                    if di_kotak_keruk(d[1:], hs["W"], hs["H"])] if segar else []
    gambar_kolom(frame, otak.pengunci.kolom if kunci else None, terkunci=terkunci, y_atas=56,
                 garis_halangan=C.HALANGAN_Y_BAWAH if otak.state in ("JALAN", "HINDAR", "KEMBALI", "DEKATI") else None)
    if hs is not None and time.monotonic() - hs["t_frame"] < 1.0:     # kotak dari frame lama tidak digambar
        for label in ("daun", "mark", "Manusia", "Object"):
            for conf, x1, y1, x2, y2 in hs.get(label, []):
                p1, p2 = (int(x1 * s), int(y1 * s)), (int(x2 * s), int(y2 * s))
                cv2.rectangle(frame, p1, p2, WARNA[label], 2)
                cv2.putText(frame, f"{label} {conf:.2f}", (p1[0], max(70, p1[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, WARNA[label], 1, cv2.LINE_AA)
    if kunci and otak.pengunci.box is not None:                    # posisi daun/mark yang sedang dikunci
        x1, y1, x2, y2 = (int(v * s) for v in otak.pengunci.box)
        cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 200, 0), 3)
        cv2.circle(frame, ((x1 + x2) // 2, (y1 + y2) // 2), 5, (0, 0, 255), -1)
    peta_mini(frame, otak, w - 136, 62)
    cv2.rectangle(frame, (0, 0), (w, 56), (0, 0, 0), -1)
    for i, teks in enumerate([info_atas, otak.status]):
        cv2.putText(frame, teks[:90], (8, 22 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1, cv2.LINE_AA)
    return frame


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stream", type=int, default=8080, metavar="PORT", help="port halaman browser (0 = mati)")
    ap.add_argument("--tunda", type=float, default=0, help="tunggu N detik (robot diam) sebelum mulai")
    ap.add_argument("--tanpa-motor", action="store_true", help="motor tidak bergerak (servo & kamera tetap)")
    ap.add_argument("--dummy", action="store_true", help="motor dan servo tidak bergerak")
    ap.add_argument("--source", default=None, help="file video untuk uji (default: webcam)")
    ap.add_argument("--tunggu-kamera", action="store_true", help="kamera gagal dibuka -> coba lagi tiap 3 detik")
    ap.add_argument("--log", default="log_robot.csv", help="'auto' = logs/robot_<tanggal_jam>.csv")
    a = ap.parse_args()

    from deteksi_latar import DeteksiLatar, Detektor
    from motor import Motor, MotorDummy
    stream = None
    if a.stream:
        from stream import MjpegStream
        kendali = {"jeda": a.tunda > 0, "t_mulai": time.monotonic() + a.tunda if a.tunda > 0 else None}

        def perintah(d):
            if d.get("aksi") == "jeda":
                kendali["jeda"], kendali["t_mulai"] = True, None
            elif d.get("aksi") == "lanjut":
                kendali["jeda"], kendali["t_mulai"] = False, None
            return {}
        stream = MjpegStream(a.stream, halaman=HALAMAN, perintah=perintah,
                             info=lambda: {"peristiwa": [p for _, p in (otak.peristiwa[-10:] if otak else [])]})
        stream.status = "memuat model YOLO..."
    else:
        kendali = {"jeda": a.tunda > 0, "t_mulai": time.monotonic() + a.tunda if a.tunda > 0 else None}
    otak = None
    latar = DeteksiLatar(Detektor())
    while True:
        try:
            kamera = Kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS, a.source)
            break
        except RuntimeError as e:
            if not a.tunggu_kamera:
                raise
            print(f"{str(e).splitlines()[0]} -> coba lagi 3 detik", flush=True)
            time.sleep(3)
    motor = MotorDummy() if (a.dummy or a.tanpa_motor or a.source) else Motor()
    servo = PanTilt(dummy=a.dummy or a.source is not None)
    gerak = Gerak(motor)
    jalur = Jalur()
    gerak.set_pose(*jalur.awal, jalur.arah)                  # robot diletakkan di titik awal jalur, menghadap jalur
    otak = Otak(gerak, servo, jalur, latar, PelacakTemplate())
    print(f"Kendali arah badan: {otak.pid.mode if otak.pid else 'TANPA'} (KENDALI_MODE = {C.KENDALI_MODE!r}); "
          f"servo kamera tanpa sistem kendali", flush=True)
    print(f"Motor: {motor.nama} | servo: {servo.driver} | jalur mulai {jalur.nomor} | area "
          f"{C.AREA_LEBAR_CM}x{C.AREA_TINGGI_CM} cm | kecepatan jelajah {C.SPEED_JELAJAH} ({C.JELAJAH_CM_S} cm/s)",
          flush=True)
    if kendali["jeda"]:
        gerak.jeda()

    if a.log == "auto":
        (HERE / "logs").mkdir(exist_ok=True)
        a.log = str(HERE / "logs" / time.strftime("robot_%Y%m%d_%H%M%S.csv"))
    logf = open(a.log, "w", newline="")
    log = csv.writer(logf)
    log.writerow(["t", "state", "jalur", "x", "y", "arah", "membawa", "muatan", "aksi", "kiri", "kanan",
                  "n_daun", "n_mark", "n_manusia", "n_objek", "pan", "tilt", "fps",
                  "kendali", "e_deg", "p", "i", "d", "w_deg_s", "u_motor", "dt", "status"])
    t0, t_frame_lama, fps, n, jeda_lama = time.monotonic(), 0.0, 0.0, 0, None
    try:
        while True:
            frame = kamera.read(lebih_baru_dari=t_frame_lama)
            if frame is None:
                if a.source:
                    break
                print("PERINGATAN: frame kamera tidak datang", flush=True)
                gerak.stop()
                continue
            t_frame = kamera.t
            if t_frame_lama:
                fps = 0.8 * fps + 0.2 / max(t_frame - t_frame_lama, 1e-3) if fps else 1 / max(t_frame - t_frame_lama, 1e-3)
            t_frame_lama = t_frame
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            hasil = latar.ambil()

            # ---- jeda: hitung mundur --tunda atau tombol JEDA di browser
            now = time.monotonic()
            if kendali["t_mulai"] is not None and now >= kendali["t_mulai"]:
                kendali["jeda"], kendali["t_mulai"] = False, None
            if kendali["jeda"] != jeda_lama:
                (gerak.jeda if kendali["jeda"] else gerak.lanjut)()
                print("JEDA" if kendali["jeda"] else "LANJUT", flush=True)
                jeda_lama = kendali["jeda"]
            if not kendali["jeda"]:
                otak.update(hasil, gray, t_frame)
            elif hasil is not None:
                otak.hasil = hasil
            latar.kirim(frame, t_frame)

            x, y, th = gerak.pose()
            hs = otak.hasil or {}
            pan, tilt = servo.sudut
            ms = latar.ms
            info = (f"{otak.state} | jalur {jalur.nomor} | {'MEMBAWA ' + str(otak.muatan) if otak.membawa else 'kosong'}"
                    f" | {fps:.0f} FPS | YOLO " + " ".join(f"{k} {v:.0f}" for k, v in ms.items()) + " ms")
            if kendali["jeda"]:
                info = ("MULAI DALAM %.0f s | " % (kendali["t_mulai"] - now) if kendali["t_mulai"] else "JEDA | ") + info
            log.writerow([round(now - t0, 2), otak.state, jalur.nomor, round(x), round(y), round(th), int(otak.membawa),
                          otak.muatan, gerak.nama_aksi, *[round(v) for v in motor.perintah],
                          len(hs.get("daun", [])), len(hs.get("mark", [])), len(hs.get("Manusia", [])),
                          len(hs.get("Object", [])), round(pan), round(tilt), round(fps, 1),
                          *((k["mode"], round(k["e"], 2), round(k["p"], 2), round(k["i"], 2), round(k["d"], 2),
                             round(k["u"], 2), round(k["u_motor"], 2), round(k["dt"], 3))
                           if (k := otak.kendali_terakhir) else [""] * 8),
                          otak.status])
            n += 1
            if stream:
                stream.status = info + " | " + otak.status
                if stream.ditonton:
                    stream.update(gambar(frame, otak, latar, fps, info))
    except KeyboardInterrupt:
        pass
    finally:
        gerak.stop()
        gerak.close()
        motor.close()
        latar.close()
        servo.close()
        kamera.close()
        logf.close()
        if stream:
            stream.close()
        print(f"Selesai: {n} frame | kerukan {otak.total_keruk if otak else 0}, buang {otak.total_buang if otak else 0}"
              f" | log di {a.log}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
