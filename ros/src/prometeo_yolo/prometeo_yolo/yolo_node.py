
import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
)

from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from ultralytics import YOLO


class YoloNode(Node):

    def __init__(self):
        super().__init__('yolo_node')

        self.declare_parameter('model_path', '')
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('confidence', 0.25)
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('max_fps', 8.0)
        self.declare_parameter(
            'image_topic', '/camera/image_raw'
        )

        model_path = Path(
            self.get_parameter('model_path').value
        ).expanduser()

        if not model_path.is_file():
            raise FileNotFoundError(
                f'Modelo no encontrado: {model_path}'
            )

        self.bridge = CvBridge()

        self.device = self.get_parameter('device').value
        self.confidence = self.get_parameter('confidence').value
        self.imgsz = self.get_parameter('imgsz').value
        self.max_fps = self.get_parameter('max_fps').value

        self.last_image_time = 0.0

        self.get_logger().info(
            f'Cargando modelo: {model_path}'
        )

        self.model = YOLO(str(model_path))

        if self.model.task != 'pose':
            raise ValueError('Se esperaba un modelo YOLO Pose')

        self.get_logger().info(
            f'Clases: {self.model.names}'
        )

        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.detections_pub = self.create_publisher(
            String,
            '/yolo/detections',
            10
        )

        self.annotated_pub = self.create_publisher(
            Image,
            '/yolo/annotated',
            10
        )

        self.image_sub = self.create_subscription(
            Image,
            self.get_parameter('image_topic').value,
            self.image_cb,
            image_qos
        )

        self.get_logger().info(
            'Nodo YOLO Pose iniciado correctamente'
        )

    def image_cb(self, msg):

        now = time.monotonic()

        if self.max_fps > 0:
            if now - self.last_image_time < 1.0 / self.max_fps:
                return

        self.last_image_time = now

        try:
            started = time.perf_counter()

            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            result = self.model.predict(
                source=frame,
                imgsz=self.imgsz,
                conf=self.confidence,
                device=self.device,
                verbose=False
            )[0]

            detections = []

            if result.boxes is not None:

                boxes = result.boxes.xyxy.cpu().tolist()
                classes = result.boxes.cls.cpu().tolist()
                scores = result.boxes.conf.cpu().tolist()

                keypoints = None
                kp_conf = None

                if result.keypoints is not None:
                    keypoints = (
                        result.keypoints.xy.cpu().tolist()
                    )

                    if result.keypoints.conf is not None:
                        kp_conf = (
                            result.keypoints.conf.cpu().tolist()
                        )

                for i, box in enumerate(boxes):

                    class_id = int(classes[i])

                    detection = {
                        'class_id': class_id,
                        'class_name': self.model.names[class_id],
                        'confidence': scores[i],
                        'bbox': box,
                        'keypoints': (
                            keypoints[i]
                            if keypoints is not None
                            else []
                        ),
                        'keypoint_confidence': (
                            kp_conf[i]
                            if kp_conf is not None
                            else []
                        )
                    }

                    detections.append(detection)

            output = {
                'header': {
                    'stamp': {
                        'sec': msg.header.stamp.sec,
                        'nanosec': msg.header.stamp.nanosec
                    },
                    'frame_id': msg.header.frame_id
                },
                'image_width': frame.shape[1],
                'image_height': frame.shape[0],
                'detections': detections
            }

            detection_msg = String()
            detection_msg.data = json.dumps(output)

            self.detections_pub.publish(detection_msg)

            annotated = result.plot(kpt_line=False)

            annotated_msg = self.bridge.cv2_to_imgmsg(
                annotated,
                encoding='bgr8'
            )

            annotated_msg.header = msg.header

            self.annotated_pub.publish(annotated_msg)

            elapsed = (
                time.perf_counter() - started
            ) * 1000

            self.get_logger().debug(
                f'{len(detections)} detecciones | '
                f'{elapsed:.1f} ms'
            )

        except Exception as error:
            self.get_logger().error(
                f'Error procesando imagen: {error}'
            )


def main(args=None):

    rclpy.init(args=args)
    node = None

    try:
        node = YoloNode()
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
