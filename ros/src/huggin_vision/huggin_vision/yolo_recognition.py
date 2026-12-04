"""Vision node with YOLO: same inputs, outputs and parameters as
object_recognition, but the cubes and arrows are found by YOLO and OpenCV
only measures them (see yolo_detect).

Chosen with  panel.launch.py vision_mode:=yolo . Extra parameters (yolo.*):
server_url (YOLO runs in yolo_server.py, e.g. on the Jetson GPU, instead of
inside this node), model_path, confidence, imgsz, device, box_padding,
keypoint_min_confidence (arrows without color confirmation), zones (off by default:
no node uses the zones, and bright windows were taken for blue zones).
"""
import json
import time
import urllib.error
import urllib.request
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException

from huggin_vision.detections import BOX
from huggin_vision.object_recognition import VisionNode
from huggin_vision.segmentation import color_masks, preprocess
from huggin_vision.yolo_detect import (
    BOX_PADDING, KEYPOINT_ONLY_MIN_CONFIDENCE, box_from_yolo,
    boxes_from_records, detect_zones, measure_box, merge_same_object,
    one_tray, yolo_boxes)

YOLO_CONFIDENCE = 0.40  # boxes below this are dropped by YOLO itself
YOLO_IMGSZ = 640  # input size of the network (the frame is 640x480)
YOLO_DEVICE = 'cpu'
YOLO_ZONES = False  # also look for zones in the color masks
STATS_PERIOD = 5.0  # seconds between timing logs

INSTALL_HINT = ('Instalar con install_yolo.sh, o lanzar con '
                'vision_mode:=opencv para usar la vision sin YOLO')


class YoloVisionNode(VisionNode):
    def __init__(self):
        super().__init__()
        self.declare_parameter('yolo.model_path', '')
        self.declare_parameter('yolo.server_url', '')
        self.declare_parameter('yolo.confidence', YOLO_CONFIDENCE)
        self.declare_parameter('yolo.imgsz', YOLO_IMGSZ)
        self.declare_parameter('yolo.device', YOLO_DEVICE)
        self.declare_parameter('yolo.box_padding', BOX_PADDING)
        self.declare_parameter('yolo.zones', YOLO_ZONES)
        self.declare_parameter('yolo.keypoint_min_confidence',
                               KEYPOINT_ONLY_MIN_CONFIDENCE)
        self.server_url = self._param('yolo.server_url')
        self.model = None if self.server_url else self._load_model()
        if self.server_url:
            self.get_logger().info(
                f'YOLO remoto en {self.server_url} (sin cargar el modelo aqui)')
        self.stats = {'frames': 0, 'yolo_ms': 0.0, 'total_ms': 0.0,
                      'since': time.monotonic()}

    def _load_model(self):
        try:
            from ultralytics import YOLO
        except ImportError as e:
            raise RuntimeError(
                f'No se encontro ultralytics ({e}). {INSTALL_HINT}') from e
        path = Path(self._param('yolo.model_path')).expanduser()
        if not path.exists():
            raise RuntimeError(
                f'No se encontro el modelo YOLO en "{path}" '
                f'(parametro yolo.model_path). {INSTALL_HINT}')
        model = YOLO(str(path), task='pose')
        self.get_logger().info(
            f'Modelo YOLO {path.name}: clases {model.names}, '
            f'imgsz {self._param("yolo.imgsz")}, '
            f'device {self._param("yolo.device")}')
        return model

    def _remote_boxes(self, frame):
        """Boxes from yolo_server.py, or None if it did not answer."""
        ok, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
        query = (f'imgsz={self._param("yolo.imgsz")}'
                 f'&conf={self._param("yolo.confidence")}'
                 f'&device={self._param("yolo.device")}')
        request = urllib.request.Request(
            f'{self.server_url.rstrip("/")}/predict?{query}',
            data=jpg.tobytes(), headers={'Content-Type': 'image/jpeg'})
        try:
            with urllib.request.urlopen(request, timeout=2.0) as reply:
                return boxes_from_records(json.load(reply)['detections'])
        except (urllib.error.URLError, OSError, ValueError, KeyError) as e:
            self.get_logger().warning(
                f'El servidor YOLO {self.server_url} no responde: {e}',
                throttle_duration_sec=5.0)
            return None

    def image_cb(self, msg):
        if self.camera_matrix is None or self._too_soon():
            return
        camera = self._camera_view(msg.header)
        if camera is None:
            return

        started = time.perf_counter()
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        frame, hsv = preprocess(bgr, self._frame_size())
        if self.server_url:
            boxes = self._remote_boxes(frame)
            if boxes is None:
                return
        else:
            result = self.model.predict(
                frame, imgsz=self._param('yolo.imgsz'),
                conf=self._param('yolo.confidence'),
                device=self._param('yolo.device'), verbose=False)[0]
            boxes = yolo_boxes(result)
        yolo_done = time.perf_counter()

        # Every color is segmented, also those YOLO did not name: a cube's
        # color is checked against all of them (merge_same_object)
        masks = color_masks(hsv, self._hsv_ranges(),
                            self._param('saturation_margin')) \
            if boxes or self._param('yolo.zones') else {}

        boxes = one_tray(merge_same_object(boxes, masks))
        config = self._detector_config()
        padding = self._param('yolo.box_padding')
        detections = []
        for box in boxes:
            try:
                if box.kind == BOX:
                    # The tray and its colored parts, from every mask
                    detections += box_from_yolo(box, masks, camera,
                                                frame.shape)
                    continue
                detection = measure_box(
                    box, masks[box.color], camera, config, padding,
                    self._param('yolo.keypoint_min_confidence'))
            except (cv2.error, ValueError, np.linalg.LinAlgError) as e:
                self.get_logger().warn(
                    f'Geometria no valida ({box.kind} {box.color}): {e}',
                    throttle_duration_sec=2.0)
                detection = None
            if detection is not None:
                detections.append(detection)
        if self._param('yolo.zones'):
            for color, mask in masks.items():
                detections += detect_zones(color, mask, camera, config, boxes)

        self._draw_boxes(frame, boxes)
        self._publish(msg.header, frame, detections)
        self._log_stats(1e3 * (yolo_done - started),
                        1e3 * (time.perf_counter() - started))

    @staticmethod
    def _draw_boxes(frame, boxes):
        """Thin gray YOLO boxes, so what YOLO saw shows on the panel even
        when OpenCV could not measure it."""
        for b in boxes:
            x1, y1, x2, y2 = map(int, b.box)
            cv2.rectangle(frame, (x1, y1), (x2, y2), (200, 200, 200), 1)
            cv2.putText(frame, f'{b.confidence:.2f}', (x1, y2 + 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)

    def _log_stats(self, yolo_ms, total_ms):
        s = self.stats
        s['frames'] += 1
        s['yolo_ms'] += yolo_ms
        s['total_ms'] += total_ms
        elapsed = time.monotonic() - s['since']
        if elapsed >= STATS_PERIOD:
            n = s['frames']
            self.get_logger().info(
                f'{n / elapsed:.1f} img/s, YOLO {s["yolo_ms"] / n:.0f} ms, '
                f'total {s["total_ms"] / n:.0f} ms por imagen')
            self.stats = {'frames': 0, 'yolo_ms': 0.0, 'total_ms': 0.0,
                          'since': time.monotonic()}


def main(args=None):
    rclpy.init(args=args)
    try:
        node = YoloVisionNode()
    except RuntimeError as e:
        rclpy.logging.get_logger('vision_node').fatal(str(e))
        rclpy.shutdown()
        raise SystemExit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
