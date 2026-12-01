
"""PROMETEO: YOLO Pose detection + OpenCV geometry."""

import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy

from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO

from huggin_vision.object_recognition import VisionNode

from huggin_vision.segmentation import (
    preprocess,
    color_masks,
)

from huggin_vision.blobs import (
    detect_arrow,
    detect_cube,
)

from huggin_vision.cube_fit import is_cube_shaped
from huggin_vision.visualization import annotate_frame

from prometeo_yolo.association import (
    extract_yolo,
    extract_contours,
    associate,
    recover_local_contour,
    bbox_iou,
)


class HybridNode(VisionNode):

    def __init__(self):

        super().__init__()

        # =============================
        # YOLO parameters
        # =============================

        self.declare_parameter('model_path', '')
        self.declare_parameter('yolo_device', 'cpu')
        self.declare_parameter('yolo_confidence', 0.40)
        self.declare_parameter('yolo_imgsz', 640)

        self.declare_parameter('association_iou', 0.30)

        # Local contour recovery parameters.

        self.declare_parameter(
            'green_recovery_enabled',
            True
        )

        self.declare_parameter(
            'recovery_padding',
            0.20
        )

        model_path = Path(
            self._param('model_path')
        ).expanduser()

        if not model_path.is_file():

            raise FileNotFoundError(
                f'Modelo no encontrado: {model_path}'
            )

        self.get_logger().info(
            f'Cargando modelo YOLO: {model_path}'
        )

        self.model = YOLO(str(model_path))

        if self.model.task != 'pose':

            raise ValueError(
                'Se esperaba un modelo YOLO Pose'
            )

        # =============================
        # Hybrid publishers
        # =============================

        self.status_pub = self.create_publisher(
            String,
            '/hybrid/status',
            10
        )

        self.combined_pub = self.create_publisher(
            Image,
            '/hybrid/combined',
            10
        )

        self.get_logger().info(
            f'Clases YOLO: {self.model.names}'
        )

        self.get_logger().info(
            'Sistema hibrido iniciado: '
            'YOLO detecta, OpenCV calcula geometria'
        )

        self.get_logger().info(
            'Recuperacion local de flechas verdes: '
            f'{self._param("green_recovery_enabled")}'
        )

    def guided_detection(
        self,
        match,
        camera,
        config,
        shape
    ):
        """
        Calculate geometry exclusively for
        objects previously detected by YOLO.
        """

        yolo = match['yolo']
        candidate = match['candidate']

        contour = candidate['contour']

        color = yolo['color']
        kind = yolo['kind']

        # =============================
        # Arrow geometry
        # =============================

        if kind == 'arrow':

            return detect_arrow(
                color,
                contour,
                camera,
                config,
                shape
            )

        # =============================
        # Cube geometry
        # =============================

        if kind == 'cube':

            if not is_cube_shaped(
                contour,
                config.min_area_cube
            ):
                return None

            return detect_cube(
                color,
                contour,
                camera,
                config
            )

        return None

    def image_cb(self, msg):

        if self._too_soon():
            return

        started = time.perf_counter()

        try:

            # =============================
            # 1. Original camera image
            # =============================

            bgr = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            frame, hsv = preprocess(
                bgr,
                self._frame_size()
            )

            # =============================
            # 2. YOLO detection
            # =============================

            result = self.model.predict(
                source=frame,
                imgsz=self._param('yolo_imgsz'),
                conf=self._param('yolo_confidence'),
                device=self._param('yolo_device'),
                verbose=False
            )[0]

            yolo_detections = extract_yolo(result)

            yolo_finished = time.perf_counter()

            detections = []
            status = []

            matches = []
            unmatched = yolo_detections

            recovered_count = 0

            # =============================
            # 3. Original camera geometry
            # =============================

            camera = None

            if (
                yolo_detections
                and self.camera_matrix is not None
            ):

                camera = self._camera_view(
                    msg.header
                )

            # OpenCV never detects objects
            # independently of YOLO.

            if camera is not None:

                config = self._detector_config()

                ranges = self._hsv_ranges()

                detected_colors = {
                    item['color']
                    for item in yolo_detections
                }

                selected_ranges = {
                    color: ranges[color]
                    for color in detected_colors
                    if color in ranges
                }

                # =============================
                # 4. Original HSV segmentation
                # =============================

                masks = color_masks(
                    hsv,
                    selected_ranges,
                    self._param('saturation_margin')
                )

                candidates = extract_contours(masks)

                matches, unmatched = associate(
                    yolo_detections,
                    candidates,
                    self._param('association_iou')
                )

                # =============================
                # 5. Recover missing green arrows
                # =============================

                remaining = []

                for yolo in unmatched:

                    recovered = None

                    if (
                        self._param(
                            'green_recovery_enabled'
                        )
                        and yolo['kind'] == 'arrow'
                        and yolo['color'] == 'green'
                    ):

                        recovered = recover_local_contour(
                            yolo,
                            hsv,
                            ranges,
                            min_iou=self._param(
                                'association_iou'
                            ),
                            padding=self._param(
                                'recovery_padding'
                            )
                        )

                    if recovered is not None:

                        duplicate = any(
                            match['candidate']['color']
                            == yolo['color']
                            and bbox_iou(
                                match['candidate']['bbox'],
                                recovered['candidate']['bbox']
                            ) >= 0.70
                            for match in matches
                        )

                        if not duplicate:

                            matches.append(recovered)

                            recovered_count += 1

                            self.get_logger().info(
                                'Contorno verde recuperado',
                                throttle_duration_sec=2.0
                            )

                            continue

                    remaining.append(yolo)

                unmatched = remaining

                # =============================
                # 6. Calculate object geometry
                # =============================

                for match in matches:

                    yolo = match['yolo']

                    detection = None

                    method = match.get(
                        'method',
                        'global_hsv'
                    )

                    try:

                        detection = self.guided_detection(
                            match,
                            camera,
                            config,
                            frame.shape[:2]
                        )

                        # Reject invalid numeric geometry.

                        if detection is not None:

                            position = np.asarray(
                                detection.position
                            )

                            orientation = np.asarray(
                                detection.orientation
                            )

                            if (
                                not np.all(
                                    np.isfinite(position)
                                )
                                or not np.all(
                                    np.isfinite(orientation)
                                )
                                or not np.isfinite(
                                    detection.angle
                                )
                                or not np.isfinite(
                                    detection.confidence
                                )
                            ):

                                detection = None

                    except (
                        IndexError,
                        ValueError,
                        RuntimeError,
                        ArithmeticError,
                        cv2.error,
                        np.linalg.LinAlgError
                    ) as error:

                        self.get_logger().warning(
                            f'Geometria no valida: {error}',
                            throttle_duration_sec=2.0
                        )

                        detection = None

                    # Valid geometry.

                    if detection is not None:

                        detections.append(detection)

                        status.append({
                            **yolo,

                            'source': 'confirmed',

                            'contour_method': method,

                            'iou': float(
                                match['iou']
                            ),

                            'geometry_valid': True,

                            'position': [
                                float(value)
                                for value in
                                detection.position
                            ],

                            'angle': float(
                                detection.angle
                            ),

                            'direction':
                                detection.direction,

                            'length_class':
                                detection.length_class,

                            'geometry_confidence': float(
                                detection.confidence
                            ),
                        })

                    # YOLO detection with invalid geometry.

                    else:

                        status.append({
                            **yolo,

                            'source': 'yolo_only',

                            'contour_method': method,

                            'iou': float(
                                match['iou']
                            ),

                            'geometry_valid': False,

                            'failure_reason':
                                'geometry_rejected',
                        })

            # =============================
            # 7. YOLO objects without contour
            # =============================

            for yolo in unmatched:

                if self.camera_matrix is None:

                    reason = 'no_calibration'

                elif camera is None:

                    reason = 'no_camera_view'

                else:

                    reason = 'no_matching_contour'

                status.append({
                    **yolo,

                    'source': 'yolo_only',

                    'geometry_valid': False,

                    'failure_reason': reason,
                })

            geometry_finished = time.perf_counter()

            # =============================
            # IMPORTANT
            #
            # YOLO is the only object detector.
            #
            # No detect_blobs().
            # No OpenCV fallback detection.
            # No opencv_only objects.
            # =============================

            # =============================
            # 8. Publish geometric results
            # =============================

            if self.camera_matrix is not None:

                self._publish(
                    msg.header,
                    frame,
                    detections
                )

            # =============================
            # 9. Combined visualization
            # =============================

            if detections:

                annotated = annotate_frame(
                    frame.copy(),
                    detections,
                    self.camera_matrix,
                    self._param('cube_size'),
                    self._marker_colors()
                )

            else:

                annotated = frame.copy()

            height, width = annotated.shape[:2]

            for item in status:

                x1, y1, x2, y2 = map(
                    int,
                    item['bbox']
                )

                x1 = max(
                    0,
                    min(width - 1, x1)
                )

                x2 = max(
                    0,
                    min(width - 1, x2)
                )

                y1 = max(
                    0,
                    min(height - 1, y1)
                )

                y2 = max(
                    0,
                    min(height - 1, y2)
                )

                if item['geometry_valid']:

                    # Green: original global geometry.
                    # Cyan: recovered local geometry.

                    if (
                        item.get('contour_method')
                        == 'local_hsv'
                    ):

                        box_color = (255, 255, 0)

                    else:

                        box_color = (0, 255, 0)

                    cv2.rectangle(
                        annotated,
                        (x1, y1),
                        (x2, y2),
                        box_color,
                        2
                    )

                    # The original OpenCV annotation
                    # already contains geometric data.
                    # Avoid duplicating text labels.

                else:

                    # Orange: valid YOLO detection,
                    # but geometry is not available.

                    box_color = (0, 165, 255)

                    label = (
                        f"{item['class_name']} "
                        f"{item['confidence']:.2f}"
                        " | sin geometria"
                    )

                    cv2.rectangle(
                        annotated,
                        (x1, y1),
                        (x2, y2),
                        box_color,
                        2
                    )

                    cv2.putText(
                        annotated,
                        label,
                        (x1, max(15, y1 - 7)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.45,
                        box_color,
                        1,
                        cv2.LINE_AA
                    )

            # =============================
            # 10. Processing statistics
            # =============================

            elapsed = (
                time.perf_counter() - started
            ) * 1000

            summary = (
                f'YOLO: {len(yolo_detections)} | '
                f'Geom: {len(detections)} | '
                f'Rec: {recovered_count} | '
                f'{elapsed:.0f} ms'
            )

            cv2.rectangle(
                annotated,
                (0, height - 25),
                (width - 1, height - 1),
                (0, 0, 0),
                -1
            )

            cv2.putText(
                annotated,
                summary,
                (8, height - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255),
                1,
                cv2.LINE_AA
            )

            annotated_msg = self.bridge.cv2_to_imgmsg(
                annotated,
                encoding='bgr8'
            )

            annotated_msg.header = msg.header

            self.combined_pub.publish(
                annotated_msg
            )

            # =============================
            # 11. Publish complete status
            # =============================

            output = String()

            output.data = json.dumps({

                'header': {

                    'stamp': {

                        'sec':
                            msg.header.stamp.sec,

                        'nanosec':
                            msg.header.stamp.nanosec,
                    },

                    'frame_id':
                        msg.header.frame_id,
                },

                'geometry_frame': self._param(
                    'output_frame'
                ),

                'image_width': width,

                'image_height': height,

                'calibration_available': (
                    self.camera_matrix is not None
                ),

                'processing_ms': elapsed,

                'yolo_stage_ms': (
                    yolo_finished - started
                ) * 1000,

                'geometry_ms': (
                    geometry_finished
                    - yolo_finished
                ) * 1000,

                'yolo_count': len(
                    yolo_detections
                ),

                'geometry_count': len(
                    detections
                ),

                'recovered_count':
                    recovered_count,

                'detections': status,
            })

            self.status_pub.publish(output)

        except Exception as error:

            self.get_logger().error(
                f'Error procesando fotograma: {error}',
                throttle_duration_sec=2.0
            )


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = HybridNode()

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if node is not None:

            node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
