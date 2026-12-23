"""
UJI KAMERA + SERVO SAJA (seperti tracking_daun) — motor TIDAK disentuh, robot diam di tempat.

Webcam + YOLO mendeteksi daun (atau mark), lalu servo pan-tilt mengikuti target dengan logika 5 kolom + kotak tengah
yang SAMA dengan robot (kolom.py):
  daun di kolom 1/5 -> pan langkah besar | kolom 2/4 -> pan langkah kecil | kolom 3 -> pan halus + tilt ke kotak tengah
  daun di kotak tengah -> TERKUNCI (servo diam)
Tanpa sistem kendali (langkah tetap). Target hilang > HILANG_S detik -> servo kembali ke posisi awal (pan 115 / tilt 170).

  python uji_kamera_servo.py                  # ikuti DAUN, lihat di browser: http://<ip-pi>:8080
  python uji_kamera_servo.py --target mark    # ikuti MARK
  python uji_kamera_servo.py --coco           # tampilkan juga Manusia / Object (COCO), lebih lambat
  python uji_kamera_servo.py --diam           # servo TIDAK digerakkan: cek kamera + deteksi saja
  python uji_kamera_servo.py --source v.mp4 --diam
Berhenti: Ctrl+C (servo kembali ke posisi awal, pan dilepas, tilt tetap menahan kamera).
"""
import argparse
import signal
import time

import cv2

import config as C
import deteksi_latar
from deteksi_latar import Detektor, DeteksiLatar
from kamera import Kamera
from kolom import gambar_kolom, kolom_dari_x, tentukan_langkah
from pelacak import PelacakTemplate
from servo import PanTilt, POSISI_PAN, POSISI_TILT

HILANG_S = 3.0
WARNA = {"daun": (40, 200, 40), "mark": (0, 140, 255), "Manusia": (0, 0, 255), "Object": (200, 0, 200)}


def _berhenti_rapi(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, _berhenti_rapi)
signal.signal(signal.SIGHUP, _berhenti_rapi)


def pilih(daftar, box_lama):
    """Target yang diikuti: paling dekat ke posisi sebelumnya, atau kotak terbesar. daftar: (conf, x1, y1, x2, y2)."""
    if not daftar:
        return None
    if box_lama is not None:
        bx, by = (box_lama[0] + box_lama[2]) / 2, (box_lama[1] + box_lama[3]) / 2
        return min(daftar, key=lambda d: ((d[1] + d[3]) / 2 - bx) ** 2 + ((d[2] + d[4]) / 2 - by) ** 2)
    return max(daftar, key=lambda d: (d[3] - d[1]) * (d[4] - d[2]))


def gambar(frame, hasil, target, box, sumber, kol, terkunci, baris):
    s = 640 / frame.shape[1] if frame.shape[1] < 640 else 1.0
    if s != 1.0:
        frame = cv2.resize(frame, None, fx=s, fy=s, interpolation=cv2.INTER_LINEAR)
    gambar_kolom(frame, kol_aktif=kol, terkunci=terkunci, y_atas=50)
    if hasil is not None:                                     # semua deteksi YOLO terakhir (garis tipis)
        for label, col in WARNA.items():
            for c, x1, y1, x2, y2 in hasil.get(label, []):
                p1, p2 = (int(x1 * s), int(y1 * s)), (int(x2 * s), int(y2 * s))
                cv2.rectangle(frame, p1, p2, col, 1)
                cv2.putText(frame, f"{label} {c:.2f}", (p1[0], max(64, p1[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            col, 1, cv2.LINE_AA)
    if box is not None:                                       # target yang diikuti servo (garis tebal)
        x1, y1, x2, y2 = (int(v * s) for v in box)
        col = (40, 200, 40) if sumber == "YOLO" else (255, 200, 0)
        cv2.rectangle(frame, (x1, y1), (x2, y2), col, 3)
        cv2.circle(frame, ((x1 + x2) // 2, (y1 + y2) // 2), 5, (0, 0, 255), -1)
        cv2.putText(frame, f"{target} ({sumber})", (x1, max(64, y1 - 18)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2,
                    cv2.LINE_AA)
    cv2.rectangle(frame, (0, 0), (frame.shape[1], 50), (0, 0, 0), -1)
    for i, t in enumerate(baris):
        cv2.putText(frame, t, (8, 20 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1, cv2.LINE_AA)
    return frame


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", choices=["daun", "mark"], default="daun")
    ap.add_argument("--coco", action="store_true", help="tampilkan juga Manusia / Object (COCO), lebih lambat")
    ap.add_argument("--diam", action="store_true", help="servo tidak digerakkan")
    ap.add_argument("--source", default=None, help="file video (default: webcam)")
    ap.add_argument("--stream", type=int, default=8080, metavar="PORT")
    a = ap.parse_args()

    stream = None
    if a.stream:
        from stream import MjpegStream
        stream = MjpegStream(a.stream)
        stream.status = "memuat model YOLO..."
    if not a.coco:
        C.COCO_MODEL = None                                   # tidak memuat model COCO -> lebih cepat
    deteksi_latar.MODE["uji_cari"] = ("cari", a.coco)         # belum ada target: model cari (kecil)
    deteksi_latar.MODE["uji_ikuti"] = ("utama", a.coco)       # sedang mengikuti: model utama
    det = Detektor(threads=max(1, C.THREADS - 1))             # sisakan 1 core untuk kamera + template + servo
    latar = DeteksiLatar(det)
    kamera = Kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS, a.source)   # kamera dulu, baru servo
    servo = PanTilt(dummy=a.diam or a.source is not None)
    pelacak = PelacakTemplate()
    print(f"Target: {a.target}. Servo: {servo.driver}, posisi awal pan {POSISI_PAN} | tilt {POSISI_TILT}. "
          f"Motor tidak disentuh. Ctrl+C untuk berhenti.", flush=True)

    t0 = time.monotonic()
    t_siap = time.monotonic() + 0.3                # frame dipakai hanya yang diambil setelah servo berhenti
    t_lihat, di_rumah = time.monotonic(), True
    gagal, fps, t_lama, jenis_lama = 0, 0.0, None, None
    hasil_tampil, box_yolo_lama = None, None
    try:
        while True:
            frame = kamera.read(lebih_baru_dari=t_siap)
            if frame is None:
                if a.source:
                    break
                print("PERINGATAN: frame kamera tidak datang", flush=True)
                continue
            t_frame = time.monotonic()
            H, W = frame.shape[:2]
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            # ---- 1. posisi target: hasil YOLO terbaru (dari thread) + template matching tiap frame
            box, sumber = None, "TEMPLATE"
            h = latar.ambil()
            if h is not None:
                hasil_tampil = h
                d = pilih(h[a.target], pelacak.box or box_yolo_lama)
                if d is None:
                    gagal += 1
                    if gagal >= 2:                     # YOLO 2x berturut-turut tidak melihat target
                        pelacak.hentikan()
                        box_yolo_lama = None
                else:
                    gagal = 0
                    if pelacak.mulai(h["gray"], d[1:]):              # template dari frame tempat YOLO melihat target
                        box = pelacak.cari(gray, radius=2 * C.TEMPLATE_RADIUS_PX)   # cari di frame terbaru
                        sumber = "YOLO"
                    elif h["t_frame"] >= t_siap - C.JEDA_SETELAH_GERAK_S:
                        box, sumber = d[1:], "YOLO"                   # target polos (mis. mark): pakai kotak YOLO
                    box_yolo_lama = d[1:]
            if box is None and pelacak.aktif:
                box = pelacak.cari(gray)
            if not latar.sibuk:
                latar.mode = "uji_ikuti" if (pelacak.aktif or box is not None) else "uji_cari"
                latar.kirim(frame, t_frame)

            # ---- 2. servo: langkah tetap menurut kolom (sama seperti robot)
            now = time.monotonic()
            kol, terkunci = None, False
            if box is not None:
                t_lihat, di_rumah = now, False
                dpan, dtilt, ket, kol, _ = tentukan_langkah(box, W, H)
                if dpan or dtilt:
                    if servo.geser(dpan, dtilt):
                        t_siap = time.monotonic() + C.JEDA_SETELAH_GERAK_S
                        status = f"MENGIKUTI: {ket} | pan {dpan:+.0f} tilt {dtilt:+.0f}"
                    else:
                        status = f"SERVO DIMATIKAN: {ket}" if servo.mati else f"DI BATAS SERVO: {ket}"
                else:
                    terkunci, status = True, f"TERKUNCI di kotak tengah"
            elif not di_rumah and now - t_lihat > HILANG_S:
                pelacak.hentikan()
                box_yolo_lama = None
                servo.rumah()
                t_siap = time.monotonic() + 0.6
                di_rumah, status = True, f"{a.target} hilang -> kembali ke posisi awal"
            else:
                status = f"MENCARI {a.target} (servo diam)"

            if t_lama is not None:
                f_now = 1.0 / max(now - t_lama, 1e-3)
                fps = 0.8 * fps + 0.2 * f_now if fps else f_now
            t_lama = now
            pan, tilt = servo.sudut
            jenis = status.split(" ")[0]
            if jenis != jenis_lama:
                print(f"[{now - t0:6.1f} s] {status}   (pan {pan:.0f}, tilt {tilt:.0f})", flush=True)
                jenis_lama = jenis
            ms = " ".join(f"{k} {v:.0f}ms" for k, v in latar.ms.items())
            if stream:
                stream.status = f"{status} | pan {pan:.0f} tilt {tilt:.0f} | {fps:.1f} FPS | {ms}"
                if stream.ditonton:
                    segar = hasil_tampil if hasil_tampil and now - hasil_tampil["t_selesai"] < 1.0 else None
                    stream.update(gambar(frame, segar, a.target, box, sumber,
                                         kol if kol else (kolom_dari_x((box[0] + box[2]) / 2, W, H) if box else None),
                                         terkunci, [f"pan {pan:.0f} tilt {tilt:.0f} | {fps:.1f} FPS | {ms}", status]))
    except KeyboardInterrupt:
        pass
    finally:
        latar.close()
        servo.close()
        kamera.close()
        if stream:
            stream.close()
        print("Selesai. " + ("Servo dimatikan." if servo.mati else
                             "Servo kembali ke posisi awal; pan dilepas, tilt tetap menahan kamera."), flush=True)


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
