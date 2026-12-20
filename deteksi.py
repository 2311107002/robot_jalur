"""
Detektor YOLOv8 (NCNN) tanpa PyTorch / Ultralytics. Butuh: numpy, opencv, ncnn, pyyaml.
Sama dengan detector.NcnnYolo di robot_daun.
"""
import time
from pathlib import Path

import cv2
import ncnn
import numpy as np
import yaml


class NcnnYolo:
    def __init__(self, model_dir, threads=4):
        model_dir = Path(model_dir)
        self.net = ncnn.Net()
        self.net.opt.num_threads = threads
        self.net.opt.use_vulkan_compute = False
        if self.net.load_param(str(model_dir / "model.ncnn.param")) != 0:
            raise RuntimeError(f"Gagal memuat {model_dir / 'model.ncnn.param'}")
        if self.net.load_model(str(model_dir / "model.ncnn.bin")) != 0:
            raise RuntimeError(f"Gagal memuat {model_dir / 'model.ncnn.bin'}")
        with open(model_dir / "metadata.yaml") as f:
            meta = yaml.safe_load(f)
        self.names = {int(k): v for k, v in meta["names"].items()}
        # ukuran input saat export: [tinggi, lebar]. Persegi (320) atau persegi panjang (mis. [256, 320])
        sz = meta["imgsz"] if isinstance(meta["imgsz"], (list, tuple)) else [meta["imgsz"]]
        self.in_h, self.in_w = int(sz[0]), int(sz[-1])
        self.last_ms = 0.0

    def _letterbox(self, img):
        h, w = img.shape[:2]
        r = min(self.in_h / h, self.in_w / w)
        nw, nh = round(w * r), round(h * r)
        dx, dy = (self.in_w - nw) // 2, (self.in_h - nh) // 2
        out = np.full((self.in_h, self.in_w, 3), 114, np.uint8)
        out[dy:dy + nh, dx:dx + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
        return out, r, dx, dy

    def __call__(self, bgr, conf=0.35, iou=0.5, classes=None):
        """list (cls_id, score, x1, y1, x2, y2) dalam koordinat frame asli."""
        t0 = time.perf_counter()
        img, r, dx, dy = self._letterbox(bgr)
        x = np.ascontiguousarray(img[:, :, ::-1].transpose(2, 0, 1), dtype=np.float32) / 255.0
        ex = self.net.create_extractor()
        ex.input("in0", ncnn.Mat(x).clone())
        _, out = ex.extract("out0")
        p = np.array(out).T                          # (N, 4 + jumlah_kelas)
        scores_all = p[:, 4:]
        cls = scores_all.argmax(1)
        score = scores_all[np.arange(len(cls)), cls]
        keep = score > conf
        if classes is not None:
            keep &= np.isin(cls, list(classes))
        p, cls, score = p[keep], cls[keep], score[keep]
        dets = []
        if len(p):
            cx, cy, w, h = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
            off = cls * 4096.0                        # NMS per kelas
            boxes = np.stack([cx - w / 2 + off, cy - h / 2, w, h], 1)
            idx = cv2.dnn.NMSBoxes(boxes.tolist(), score.tolist(), conf, iou)
            H0, W0 = bgr.shape[:2]
            for i in np.array(idx).reshape(-1):
                x1 = (cx[i] - w[i] / 2 - dx) / r
                y1 = (cy[i] - h[i] / 2 - dy) / r
                x2 = (cx[i] + w[i] / 2 - dx) / r
                y2 = (cy[i] + h[i] / 2 - dy) / r
                dets.append((int(cls[i]), float(score[i]),
                             float(np.clip(x1, 0, W0)), float(np.clip(y1, 0, H0)),
                             float(np.clip(x2, 0, W0)), float(np.clip(y2, 0, H0))))
        self.last_ms = (time.perf_counter() - t0) * 1000
        return dets
