"""ROS node detecting colored cubes, arrows, zones and the deposit tray.

Pipeline per image: preprocess -> color masks -> tray -> detections ->
publish. The tray (tray.find_tray) is looked for first and measured like the
one YOLO finds; its box is then erased from the masks, so its panels are
not taken for zones or cubes.
Detections are expressed in a floor frame, so the robot logic does not need
TF: the camera pose comes from the mount parameters and the pan servo angle,
or from TF when camera.use_tf is set (simulation).
"""
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data)
from rclpy.time import Time
import tf2_ros
from sensor_msgs.msg import Image, CameraInfo, Range
from geometry_msgs.msg import Point, PoseArray
from std_msgs.msg import Float32
from visualization_msgs.msg import MarkerArray
from cv_bridge import CvBridge
from huggin_vision_msgs.msg import Detection, DetectionArray

from huggin_vision.arrow import SHAPES, ArrowSpec
from huggin_vision.blobs import DetectorConfig, detect_blobs
from huggin_vision.camera_model import (
    CameraMount, CameraView, view_from_mount)
from huggin_vision.detections import CUBE
from huggin_vision.geometry import quaternion_to_rotation
from huggin_vision.segmentation import (
    HSV_RANGES, MARKER_COLORS, color_masks, preprocess)
from huggin_vision.tray import blank_box, find_tray, TrayConfig
from huggin_vision.visualization import annotate_frame, make_markers
from huggin_vision.yolo_detect import box_from_yolo
from huggin_vision.zone import ZoneConfig

# Defaults of the vision_node parameters (see my_robot_bringup/config/vision.yaml)
FRAME_SIZE = (640, 480)  # (width, height) the frames are resized to
OUTPUT_FRAME = 'base_footprint'  # on the floor, x forward, y left, z up
MAX_FPS = 15.0  # 0 = process every image
# Saturation over the background a color must have; the threshold is found
# in each image (segmentation.auto_saturation). 0 = fixed thresholds
SATURATION_MARGIN = 15.0
# Distance to the wall ahead from the front ultrasonic, to class arrows by
# their real length (see blobs.detect_arrow)
WALL_RANGE_TOPIC = '/ultrasonido/frente'
WALL_RANGE_TO_CAMERA = 0.045  # m the camera lens is behind the ultrasonic
WALL_RANGE_MAX_AGE = 0.5  # s, an older reading is not used
WALL_RANGE_MAX_PAN = 20.0  # deg, camera turned more: it sees another wall

# Latest image wins: drop old ones instead of queueing when we are slow
IMAGE_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST, depth=1)


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.bridge = CvBridge()
        self.camera_matrix = None  # scaled to the resized frame
        self.pan_deg = None  # last servo command
        self.wall_range = None  # (meters, monotonic time) of the front sonar
        self.last_image_time = 0.0
        self._declare_params()

        self.create_subscription(
            CameraInfo, '/camera/camera_info', self.info_cb, IMAGE_QOS)
        self.create_subscription(
            Image, '/camera/image_raw', self.image_cb, IMAGE_QOS)
        self.create_subscription(
            Float32, self._param('camera.pan_topic'), self.pan_cb, 10)
        self.create_subscription(
            Range, self._param('wall_range.topic'), self.wall_range_cb,
            qos_profile_sensor_data)

        self.detections_pub = self.create_publisher(
            DetectionArray, '/vision/detections', 10)
        self.annotated_pub = self.create_publisher(
            Image, '/vision/annotated', 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/vision/markers', 10)
        # Cubes in the camera optical frame, one PoseArray per color
        self.cube_pubs = {
            color: self.create_publisher(
                PoseArray, f'/vision/cubes/{color}', 10)
            for color in HSV_RANGES}

        self.tf_buffer = None
        if self._param('camera.use_tf'):
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _declare_params(self):
        """Declare the tunables; the module constants are the defaults."""
        mount, config = CameraMount(), DetectorConfig()
        self.declare_parameter('output_frame', OUTPUT_FRAME)
        self.declare_parameter('frame_width', FRAME_SIZE[0])
        self.declare_parameter('frame_height', FRAME_SIZE[1])
        self.declare_parameter('max_fps', MAX_FPS)

        self.declare_parameter('camera.use_tf', False)
        self.declare_parameter('camera.pan_topic', 'camara/cmd')
        self.declare_parameter('camera.x', mount.x)
        self.declare_parameter('camera.y', mount.y)
        self.declare_parameter('camera.height', mount.height)
        self.declare_parameter('camera.pitch_deg', mount.pitch_deg)
        self.declare_parameter('camera.pan_center_deg', mount.pan_center_deg)
        self.declare_parameter('camera.pan_sign', mount.pan_sign)

        self.declare_parameter('cube_size', config.cube_size)
        self.declare_parameter('zone_size', config.zone.size)
        self.declare_parameter('zone_tolerance', config.zone.tolerance)
        self.declare_parameter('arrow_tolerance_deg',
                               config.arrow_tolerance_deg)
        self.declare_parameter('arrow.body_width', config.arrow.body_width)
        self.declare_parameter('arrow.head_width', config.arrow.head_width)
        for name, (body, head) in config.arrow.shapes.items():
            self.declare_parameter(f'arrow.body_length.{name}', body)
            self.declare_parameter(f'arrow.head_length.{name}', head)
        self.declare_parameter('min_area.cube', config.min_area_cube)
        self.declare_parameter('min_area.arrow', config.min_area_arrow)
        self.declare_parameter('min_area.zone', config.min_area_zone)
        tray = TrayConfig()
        self.declare_parameter('tray.enabled', True)
        self.declare_parameter('tray.width', tray.width)
        self.declare_parameter('tray.height', tray.height)
        self.declare_parameter('tray.min_area', tray.min_area)
        self.declare_parameter('tray.max_gap', tray.max_gap)
        self.declare_parameter('tray.max_bottom_step', tray.max_bottom_step)
        self.declare_parameter('tray.max_height_ratio',
                               tray.max_height_ratio)
        self.declare_parameter('tray.size_tolerance', tray.size_tolerance)
        self.declare_parameter('saturation_margin', SATURATION_MARGIN)
        self.declare_parameter('wall_range.topic', WALL_RANGE_TOPIC)
        self.declare_parameter('wall_range.to_camera', WALL_RANGE_TO_CAMERA)
        self.declare_parameter('wall_range.max_age', WALL_RANGE_MAX_AGE)
        self.declare_parameter('wall_range.max_pan_deg', WALL_RANGE_MAX_PAN)
        for color, (lower, upper) in HSV_RANGES.items():
            self.declare_parameter(f'hsv.{color}.lower', list(lower))
            self.declare_parameter(f'hsv.{color}.upper', list(upper))
            self.declare_parameter(f'marker_color.{color}',
                                   list(MARKER_COLORS[color]))

    def _param(self, name):
        """Current value of a parameter (read each time so it can be
        retuned live)."""
        return self.get_parameter(name).value

    def _frame_size(self):
        return self._param('frame_width'), self._param('frame_height')

    def _hsv_ranges(self):
        return {color: (self._param(f'hsv.{color}.lower'),
                        self._param(f'hsv.{color}.upper'))
                for color in HSV_RANGES}

    def _marker_colors(self):
        return {color: self._param(f'marker_color.{color}')
                for color in HSV_RANGES}

    def _detector_config(self):
        return DetectorConfig(
            cube_size=self._param('cube_size'),
            min_area_cube=self._param('min_area.cube'),
            min_area_arrow=self._param('min_area.arrow'),
            min_area_zone=self._param('min_area.zone'),
            arrow_tolerance_deg=self._param('arrow_tolerance_deg'),
            arrow=ArrowSpec(
                body_width=self._param('arrow.body_width'),
                head_width=self._param('arrow.head_width'),
                shapes={name: (self._param(f'arrow.body_length.{name}'),
                               self._param(f'arrow.head_length.{name}'))
                        for name in SHAPES}),
            zone=ZoneConfig(self._param('zone_size'),
                            self._param('zone_tolerance')),
            wall_depth=self._wall_depth())

    def _tray_config(self):
        return TrayConfig(
            width=self._param('tray.width'),
            height=self._param('tray.height'),
            min_area=self._param('tray.min_area'),
            max_gap=self._param('tray.max_gap'),
            max_bottom_step=self._param('tray.max_bottom_step'),
            max_height_ratio=self._param('tray.max_height_ratio'),
            size_tolerance=self._param('tray.size_tolerance'))

    def _find_tray(self, masks, camera, shape):
        """Return (tray detections, masks with the tray erased).

        No tray (or tray.enabled false): ([], masks unchanged).
        """
        if not self._param('tray.enabled'):
            return [], masks
        config = self._tray_config()
        box = find_tray(masks, camera, config)
        if box is None:
            return [], masks
        return (box_from_yolo(box, masks, camera, shape, config.width,
                              config.height),
                blank_box(masks, box.box))

    def _mount(self):
        return CameraMount(
            x=self._param('camera.x'), y=self._param('camera.y'),
            height=self._param('camera.height'),
            pitch_deg=self._param('camera.pitch_deg'),
            pan_center_deg=self._param('camera.pan_center_deg'),
            pan_sign=self._param('camera.pan_sign'))

    def info_cb(self, msg):
        """Keep intrinsics scaled to the resized frame used for detection."""
        width, height = self._frame_size()
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        K[0] *= width / msg.width
        K[1] *= height / msg.height
        self.camera_matrix = K

    def pan_cb(self, msg):
        self.pan_deg = msg.data

    def wall_range_cb(self, msg):
        """Keep the last reading of the front ultrasonic, if it saw a wall."""
        if np.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
            self.wall_range = (msg.range, time.monotonic())
        else:
            self.wall_range = None

    def _wall_depth(self):
        """Distance from the camera to the wall ahead (m), or None.

        None if the reading is old or the camera is turned away, so the
        ultrasonic is not measuring the wall the camera sees.
        """
        if self.wall_range is None:
            return None
        meters, stamp = self.wall_range
        if time.monotonic() - stamp > self._param('wall_range.max_age'):
            return None
        if self.pan_deg is not None and abs(
                self.pan_deg - self._param('camera.pan_center_deg')) \
                > self._param('wall_range.max_pan_deg'):
            return None
        return meters + self._param('wall_range.to_camera')

    def _camera_view(self, header):
        """Camera pose in the output frame for this image, or None."""
        if self.tf_buffer is None:
            mount = self._mount()
            pan = mount.pan_center_deg if self.pan_deg is None else self.pan_deg
            return view_from_mount(self.camera_matrix, mount, pan)
        try:
            tf = self.tf_buffer.lookup_transform(
                self._param('output_frame'), header.frame_id, Time())
        except tf2_ros.TransformException as e:
            self.get_logger().warn(
                f'No TF to {self._param("output_frame")}: {e}',
                throttle_duration_sec=5.0)
            return None
        t = tf.transform.translation
        return CameraView(self.camera_matrix,
                          quaternion_to_rotation(tf.transform.rotation),
                          np.array([t.x, t.y, t.z]))

    def _too_soon(self):
        """True if the previous image was processed less than 1/max_fps ago."""
        max_fps = self._param('max_fps')
        now = time.monotonic()
        if max_fps > 0 and now - self.last_image_time < 1.0 / max_fps:
            return True
        self.last_image_time = now
        return False

    def image_cb(self, msg):
        if self.camera_matrix is None or self._too_soon():
            return
        camera = self._camera_view(msg.header)
        if camera is None:
            return

        started = time.perf_counter()
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        frame, hsv = preprocess(bgr, self._frame_size())
        masks = color_masks(hsv, self._hsv_ranges(),
                            self._param('saturation_margin'))
        masked = time.perf_counter()

        detections, masks = self._find_tray(masks, camera, frame.shape)
        config = self._detector_config()
        for color, mask in masks.items():
            detections += detect_blobs(color, mask, camera, config)
        detected = time.perf_counter()

        self._publish(msg.header, frame, detections)
        self.get_logger().debug(
            f'preprocess {1e3 * (masked - started):.0f} ms, '
            f'detect {1e3 * (detected - masked):.0f} ms, '
            f'publish {1e3 * (time.perf_counter() - detected):.0f} ms, '
            f'{len(detections)} detections')

    def _publish(self, header, frame, detections):
        frame_id = self._param('output_frame')
        out = DetectionArray()
        out.header.stamp = header.stamp
        out.header.frame_id = frame_id
        out.detections = [self._to_msg(d) for d in detections]
        self.detections_pub.publish(out)

        for color, pub in self.cube_pubs.items():
            cubes = PoseArray()
            cubes.header = header
            cubes.poses = [d.camera_pose for d in detections
                           if d.kind == CUBE and d.color == color]
            pub.publish(cubes)

        colors = self._marker_colors()
        cube_size = self._param('cube_size')
        self.marker_pub.publish(make_markers(
            detections, frame_id, header.stamp, cube_size, colors))
        annotated = self.bridge.cv2_to_imgmsg(
            annotate_frame(frame, detections, self.camera_matrix, cube_size,
                           colors), 'bgr8')
        annotated.header = header
        self.annotated_pub.publish(annotated)

    @staticmethod
    def _to_msg(d):
        msg = Detection()
        msg.kind, msg.color = d.kind, d.color
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = \
            map(float, d.position)
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = d.orientation
        msg.angle = d.angle
        msg.direction, msg.length_class = d.direction, d.length_class
        msg.polygon = [Point(x=x, y=y, z=z) for x, y, z in d.polygon]
        msg.confidence, msg.partial = float(d.confidence), d.partial
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
