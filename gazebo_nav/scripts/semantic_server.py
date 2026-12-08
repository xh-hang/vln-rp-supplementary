#!/usr/bin/env python3
"""YOLOE semantic detection sidecar for the Gazebo planner.

Run this with the HSGM environment (ultralytics + CUDA) on the rental:

  ~/workspace/hsgm_repro/env/bin/python scripts/semantic_server.py

GET /detect?image=/abs/path.jpg&classes=sofa|table|fireplace
returns {"detections":[{"label":..., "score":..., "box":[x1,y1,x2,y2]}]}
"""

from __future__ import annotations

import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
from ultralytics import YOLOE

MODEL_PATH = os.environ.get(
    "YOLOE_MODEL",
    os.path.expanduser("~/workspace/hsgm_repro/HSGM_public/ckpt/yoloe-26l-seg.pt"),
)
PORT = int(os.environ.get("SEMANTIC_PORT", "8092"))

model = YOLOE(MODEL_PATH)
_lock = threading.Lock()
_current_classes: tuple[str, ...] | None = None


def _ensure_classes(classes: list[str]) -> None:
    global _current_classes
    key = tuple(classes)
    if key == _current_classes:
        return
    model.set_classes(classes, model.get_text_pe(classes))
    _current_classes = key


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, code: int, payload: dict) -> None:
        data = json.dumps(payload).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        q = parse_qs(urlparse(self.path).query)
        image = q.get("image", [""])[0]
        classes = [c for c in q.get("classes", [""])[0].split("|") if c.strip()]
        if not image or not os.path.exists(image):
            self._send(400, {"error": "missing image"})
            return
        img = cv2.imread(image)
        if img is None:
            self._send(400, {"error": "unreadable image"})
            return
        try:
            with _lock:
                if classes:
                    _ensure_classes(classes)
                result = model.predict(
                    img, conf=0.25, iou=0.5, imgsz=1280, retina_masks=False, verbose=False
                )[0]
            dets = []
            boxes = result.boxes
            if boxes is not None:
                for i in range(len(boxes)):
                    xy = boxes.xyxy[i].cpu().numpy().tolist()
                    cls = int(boxes.cls[i].item())
                    dets.append(
                        {
                            "label": result.names.get(cls, str(cls)),
                            "score": float(boxes.conf[i].item()),
                            "box": xy,
                        }
                    )
            self._send(200, {"detections": dets})
        except Exception as exc:  # noqa: BLE001
            self._send(500, {"error": str(exc)})


def main() -> None:
    print("semantic server on http://127.0.0.1:%d model=%s"
          % (PORT, MODEL_PATH), flush=True)
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
