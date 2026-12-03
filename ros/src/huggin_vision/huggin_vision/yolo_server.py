"""Standalone YOLO inference server (no ROS). Runs where the GPU is, e.g. in
the Ultralytics Jetson container, and answers the yolo_recognition node:

    python3 yolo_server.py --model ~/prometeo_modelos/best.pt --port 8765

POST /predict?imgsz=640&conf=0.4&device=0   body: a JPEG   ->
    {"detections": [{"name", "conf", "xyxy", "kp", "kp_conf"}, ...], "ms": n}
GET /health -> {"ok": true, "names": {...}}
"""
import argparse
import json
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
from ultralytics import YOLO


# Single-threaded on purpose: PyTorch/CUDA is slow (~6x) when every request
# runs in a new thread, and the GPU does one inference at a time anyway.
def make_handler(model, default_device):

    class Handler(BaseHTTPRequestHandler):
        def _send(self, code, payload):
            body = json.dumps(payload).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if urlparse(self.path).path == '/health':
                self._send(200, {'ok': True, 'names': model.names})
            else:
                self._send(404, {'error': 'not found'})

        def do_POST(self):
            url = urlparse(self.path)
            if url.path != '/predict':
                return self._send(404, {'error': 'not found'})
            query = {k: v[0] for k, v in parse_qs(url.query).items()}
            data = self.rfile.read(int(self.headers.get('Content-Length', 0)))
            frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                return self._send(400, {'error': 'body is not an image'})
            device = query.get('device', default_device)
            # The node's default device is 'cpu'; the GPU lives here
            if device == 'cpu':
                device = default_device
            started = time.perf_counter()
            result = model.predict(
                frame, imgsz=int(query.get('imgsz', 640)),
                conf=float(query.get('conf', 0.4)),
                device=device, verbose=False)[0]
            self._send(200, {
                'detections': to_records(result),
                'ms': 1e3 * (time.perf_counter() - started)})

        def log_message(self, *args):
            pass

    return Handler


def to_records(result):
    if result.boxes is None:
        return []
    points = confs = None
    if result.keypoints is not None and result.keypoints.conf is not None:
        points = result.keypoints.xy.cpu().numpy()
        confs = result.keypoints.conf.cpu().numpy()
    return [{'name': result.names[int(cls)], 'conf': float(conf),
             'xyxy': xyxy,
             'kp': points[i].tolist() if points is not None else None,
             'kp_conf': confs[i].tolist() if confs is not None else None}
            for i, (xyxy, cls, conf) in enumerate(zip(
                result.boxes.xyxy.tolist(), result.boxes.cls.tolist(),
                result.boxes.conf.tolist()))]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--device', default='0', help="'0' = GPU, 'cpu'")
    args = parser.parse_args()
    model = YOLO(args.model, task='pose')
    # Warm-up: the first inference loads CUDA kernels (seconds)
    model.predict(np.zeros((480, 640, 3), np.uint8), device=args.device,
                  verbose=False)
    print(f'YOLO {args.model} listo en {args.host}:{args.port} '
          f'(device {args.device}) clases {model.names}', flush=True)
    HTTPServer((args.host, args.port),
                        make_handler(model, args.device)).serve_forever()


if __name__ == '__main__':
    main()
