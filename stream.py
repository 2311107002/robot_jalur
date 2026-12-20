"""
Siaran kamera (MJPEG) lewat WiFi -> buka di browser laptop/HP yang satu jaringan:  http://<ip-pi>:8080
Gambar hanya di-encode kalau ada yang menonton (hemat CPU Pi 3).

Program lain (mis. kalibrasi_servo.py) bisa memberi halaman & perintah sendiri:
    MjpegStream(port, halaman=b"<html>...", perintah=fungsi(dict)->dict, info=fungsi()->dict)
    POST /cmd (JSON) -> perintah(dict)      GET /status -> {"status", "info": info()}
"""
import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

HALAMAN = b"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Tracking Daun</title>
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{width:100%;max-width:800px;background:#000;display:block;margin:6px auto}#st{margin:6px;font-size:15px}</style>
</head><body><div id="st">menghubungkan...</div><img src="/video" alt="menunggu gambar kamera...">
<script>setInterval(()=>fetch('/status').then(r=>r.json()).then(j=>st.textContent=j.status).catch(()=>{}),500)</script>
</body></html>"""


def ip_pi():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "<ip-pi>"


class MjpegStream:
    def __init__(self, port=8080, quality=70, halaman=None, perintah=None, info=None):
        self.quality, self.status = quality, ""
        self.halaman, self.perintah, self.info = halaman or HALAMAN, perintah, info
        self._jpg, self._penonton = None, 0
        self._cv = threading.Condition()
        induk = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path == "/status":
                    self._json({})
                elif self.path.startswith("/video"):
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    induk._penonton += 1
                    try:
                        while True:
                            with induk._cv:
                                induk._cv.wait(timeout=2)
                                jpg = induk._jpg
                            if jpg is None:
                                continue
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                    except (BrokenPipeError, ConnectionResetError):
                        pass
                    finally:
                        induk._penonton -= 1
                else:
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.end_headers()
                    self.wfile.write(induk.halaman)

            def do_POST(self):
                n = int(self.headers.get("Content-Length", 0) or 0)
                try:
                    d = json.loads(self.rfile.read(n) or b"{}")
                    balas = induk.perintah(d) if induk.perintah else {}
                except Exception as e:                    # pesan error tampil di halaman, program tetap jalan
                    balas = {"error": str(e)}
                self._json(balas or {})

            def _json(self, extra):
                d = {"status": induk.status}
                if induk.info:
                    try:
                        d["info"] = induk.info()
                    except Exception as e:
                        d["error"] = str(e)
                d.update(extra)
                b = json.dumps(d).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(b)

        self.server = ThreadingHTTPServer(("0.0.0.0", port), H)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        print(f"Tampilan kamera: http://{ip_pi()}:{port}", flush=True)

    @property
    def ditonton(self):
        return self._penonton > 0

    def update(self, frame):
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if ok:
            with self._cv:
                self._jpg = buf.tobytes()
                self._cv.notify_all()

    def close(self):
        self.server.shutdown()
        time.sleep(0.1)
