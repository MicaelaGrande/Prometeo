"""YOLO finds the cubes and arrows; OpenCV only measures them.

- YOLO decides what each object is and where it is (box). Two boxes on the
  same object with different colors are merged into one, and a cube's color
  is corrected when the color masks clearly disagree with YOLO
  (merge_same_object, cube_color).
- Arrow direction comes from the two YOLO Pose keypoints (tip and tail),
  which are right also when the color mask is too pale to measure.
- OpenCV measures inside each box: the cube pose, and the arrow position and
  length class (blobs.detect_arrow / detect_cube, as the OpenCV node does).
  If an arrow cannot be measured there, its position comes from the
  keypoints (arrow_from_keypoints).
- OpenCV never adds a cube or arrow YOLO did not see. Zones are not in the
  model; detect_zones finds them in the color masks, if wanted.
- The deposit tray (class 'caja') has three colored parts, one per cube
  color. YOLO finds the tray; the color masks inside its box tell where each
  part is (box_from_yolo).

No ROS here, so it can be tested with plain images.
"""
from dataclasses import dataclass
from types import SimpleNamespace

import cv2
import numpy as np

from huggin_vision.arrow import angle_to_dir, class_from_length
from huggin_vision.blobs import MIN_ARROW_CONFIDENCE, detect_arrow, detect_cube
from huggin_vision.detections import ARROW, BOX, CUBE, Detection
from huggin_vision.zone import detect_zone

# Model class name -> (kind, color). Names of the trained model (best.pt)
CLASS_MAP = {
    'azul': (ARROW, 'blue'),
    'roja': (ARROW, 'red'),
    'verde': (ARROW, 'green'),
    'cubo_azul': (CUBE, 'blue'),
    'cubo_rojo': (CUBE, 'red'),
    'cubo_verde': (CUBE, 'green'),
    'caja': (BOX, ''),   # deposit tray: no color of its own, see box_from_yolo
}
# Keypoints of the arrow classes, in model order (checked against the
# OpenCV axis on real camera images: keypoint 0 is the tip)
TIP, TAIL = 0, 1
# A keypoint less sure than this is not used
MIN_KEYPOINT_CONFIDENCE = 0.5
# An arrow the color mask does not confirm (published from the keypoints
# alone) needs at least this YOLO confidence. Without the mask as a filter,
# YOLO mistakes (dark walls taken for green arrows, about 0.4-0.55) would be
# published; real unconfirmed arrows are mostly 0.7-0.9
KEYPOINT_ONLY_MIN_CONFIDENCE = 0.65

# The box is enlarged by this fraction of its size on each side before
# searching the mask, so a slightly tight box does not cut the blob
BOX_PADDING = 0.15
# A blob smaller than this (pixels) inside a box is noise, not the object
MIN_BLOB_AREA = 20
# Boxes of the same kind overlapping more than this are the same object
SAME_OBJECT_IOU = 0.5
# Color of a doubled object: the mask decides if one color fills at least
# this many times more of the box than the other (and at least
# MIN_COLOR_FILL of it); if not, the more confident YOLO box wins
COLOR_FILL_RATIO = 2.0
MIN_COLOR_FILL = 0.05
# A box this close (pixels) to the image edge holds a cut arrow
BORDER_MARGIN = 2

# Deposit tray (class 'caja'), measured on the real one (2026-12-08). The
# colors are painted on its front face: blue 11.5, green 11, red 11.5 cm
BOX_WIDTH = 0.34  # m, the front face
BOX_DEPTH = 0.093  # m, front to back
BOX_HEIGHT = 0.095  # m, the front face
# The colors are looked for in the bottom strip of the box this many times
# as tall as the face, so a slightly taller face still fits
BOX_FACE_MARGIN = 1.2
# Its colored parts from left to right, seen from the front: each cube goes
# on the part of its color
BOX_ORDER = ('blue', 'green', 'red')
# The parts seen in another order (from behind, or a mistake): the tray and
# its parts are still published, with the confidence times this
BOX_WRONG_ORDER_FACTOR = 0.5


@dataclass
class YoloBox:
    """One object YOLO found, in pixels of the frame it was given."""

    kind: str
    color: str
    confidence: float
    box: tuple  # (x1, y1, x2, y2)
    tip: np.ndarray = None  # arrow keypoints (x, y), None if unsure
    tail: np.ndarray = None


def yolo_boxes(result):
    """YoloBox list from one ultralytics result; unknown classes skipped."""
    if result.boxes is None:
        return []
    points = confs = None
    if result.keypoints is not None and result.keypoints.conf is not None:
        points = result.keypoints.xy.cpu().numpy()
        confs = result.keypoints.conf.cpu().numpy()
    records = []
    for i, (xyxy, cls, conf) in enumerate(zip(result.boxes.xyxy.tolist(),
                                              result.boxes.cls.tolist(),
                                              result.boxes.conf.tolist())):
        records.append({
            'name': result.names[int(cls)], 'conf': float(conf),
            'xyxy': xyxy,
            'kp': points[i].tolist() if points is not None else None,
            'kp_conf': confs[i].tolist() if confs is not None else None})
    return boxes_from_records(records)


def boxes_from_records(records):
    """YoloBox list from plain records, one per detection:
    {'name', 'conf', 'xyxy', 'kp': [[x, y], ...] or None, 'kp_conf': [...]}.
    This is what yolo_server.py sends, so the model can run in another
    process (e.g. on the Jetson GPU) and the ROS node needs no torch."""
    found = []
    for rec in records:
        if rec['name'] not in CLASS_MAP:
            continue
        kind, color = CLASS_MAP[rec['name']]
        box = YoloBox(kind, color, float(rec['conf']), tuple(rec['xyxy']))
        kp, kp_conf = rec.get('kp'), rec.get('kp_conf')
        if kind == ARROW and kp is not None and kp_conf is not None \
                and min(kp_conf[TIP], kp_conf[TAIL]) \
                >= MIN_KEYPOINT_CONFIDENCE:
            box.tip = np.array(kp[TIP], dtype=float)
            box.tail = np.array(kp[TAIL], dtype=float)
        found.append(box)
    return found


def box_iou(a, b):
    """Intersection over union of two (x1, y1, x2, y2) boxes."""
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    inter = w * h
    area = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1])
    return inter / (area - inter)


def color_fill(mask, box):
    """Fraction of the box covered by the mask."""
    x1, y1, x2, y2 = (int(v) for v in box)
    region = mask[max(0, y1):y2, max(0, x1):x2]
    return float(region.mean()) / 255 if region.size else 0.0


def merge_same_object(boxes, masks):
    """Keep one box per object when YOLO gave it two colors.

    A cube that looks turquoise can come both as green and as blue cube.
    Among overlapping boxes of the same kind, the color mask decides when it
    is clearly one color; otherwise the most confident box stays.
    """
    kept = []
    for box in sorted(boxes, key=lambda b: -b.confidence):
        twin = next((k for k in kept if k.kind == box.kind
                     and box_iou(k.box, box.box) > SAME_OBJECT_IOU), None)
        if twin is None:
            kept.append(box)
            continue
        if twin.color == box.color or box.color not in masks \
                or twin.color not in masks:
            continue
        fill_box = color_fill(masks[box.color], twin.box)
        fill_twin = color_fill(masks[twin.color], twin.box)
        if fill_box >= MIN_COLOR_FILL \
                and fill_box >= COLOR_FILL_RATIO * fill_twin:
            # The mask says it is box's color: keep twin's place and
            # keypoints, with box's color
            twin.color = box.color
    for box in kept:
        if box.kind == CUBE:
            box.color = cube_color(box, masks)
    return kept


def cube_color(box, masks):
    """Color of a cube box, corrected by the masks when they are clear.

    YOLO alone sometimes calls the green (turquoise) cube blue. If another
    color fills clearly more of the box than YOLO's color, that one wins.
    """
    if box.color not in masks:
        return box.color
    own = color_fill(masks[box.color], box.box)
    fills = {c: color_fill(m, box.box) for c, m in masks.items()
             if c != box.color}
    if not fills:
        return box.color
    best = max(fills, key=fills.get)
    if fills[best] >= MIN_COLOR_FILL \
            and fills[best] >= COLOR_FILL_RATIO * own:
        return best
    return box.color


def padded_box(box, shape, padding=BOX_PADDING):
    """Integer (x1, y1, x2, y2) of box enlarged by padding, inside shape."""
    x1, y1, x2, y2 = box
    pad_x, pad_y = padding * (x2 - x1), padding * (y2 - y1)
    height, width = shape[:2]
    return (max(0, int(x1 - pad_x)), max(0, int(y1 - pad_y)),
            min(width, int(np.ceil(x2 + pad_x))),
            min(height, int(np.ceil(y2 + pad_y))))


def blob_in_box(mask, box, padding=BOX_PADDING):
    """Biggest blob of mask inside the (padded) box, in frame pixels.

    The rest of the mask is blanked first, so a blob of the same color
    touching the object (another arrow, a zone) is cut at the box.
    """
    x1, y1, x2, y2 = padded_box(box, mask.shape, padding)
    local = np.zeros_like(mask)
    local[y1:y2, x1:x2] = mask[y1:y2, x1:x2]
    contours, _ = cv2.findContours(
        local, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < MIN_BLOB_AREA:
        return None
    return contour


def keypoint_angle(yolo):
    """Arrow direction from the keypoints (degrees, counter-clockwise from
    the image right, as ArrowMeasure.angle_deg)."""
    dx, dy = yolo.tip - yolo.tail
    return float(np.degrees(np.arctan2(-dy, dx)) % 360)


def box_at_border(box, shape):
    x1, y1, x2, y2 = box
    height, width = shape[:2]
    return (x1 <= BORDER_MARGIN or y1 <= BORDER_MARGIN
            or x2 >= width - BORDER_MARGIN or y2 >= height - BORDER_MARGIN)


def arrow_from_keypoints(yolo, camera, config, shape,
                         min_confidence=KEYPOINT_ONLY_MIN_CONFIDENCE):
    """Arrow Detection from the YOLO keypoints alone, or None.

    Used when OpenCV cannot measure the arrow (pale color, odd shape).
    None below min_confidence: nothing else confirms the arrow.
    The distance is the wall distance from the ultrasonic when known, and
    then the length class is measured too; without it the distance assumes
    a 'normal' arrow and the length class is left empty.
    """
    if yolo.tip is None or yolo.confidence < min_confidence \
            or box_at_border(yolo.box, shape):
        return None
    length_px = float(np.linalg.norm(yolo.tip - yolo.tail))
    if length_px < 5:
        return None
    focal = camera.matrix[0, 0]
    length_class = ''
    if config.wall_depth is not None:
        depth = config.wall_depth
        name, confidence = class_from_length(
            SimpleNamespace(tip=yolo.tip, tail=yolo.tail), depth, focal,
            config.arrow)
        if confidence >= MIN_ARROW_CONFIDENCE:
            length_class = name
    else:
        body, head = config.arrow.shapes['normal']
        depth = focal * (body + head) / length_px
    center = (yolo.tip + yolo.tail) / 2
    x1, y1, x2, y2 = (int(v) for v in yolo.box)
    return Detection(
        kind=ARROW, color=yolo.color,
        position=camera.to_floor(camera.pixel_ray(*center) * depth),
        length_class=length_class,
        polygon=[tuple(map(float, camera.to_floor(
            camera.pixel_ray(*p) * depth))) for p in (yolo.tail, yolo.tip)],
        confidence=yolo.confidence,
        contour=np.array([[[x1, y1]], [[x2, y1]], [[x2, y2]], [[x1, y2]]],
                         dtype=np.int32))


def measure_box(yolo, mask, camera, config, padding=BOX_PADDING,
                keypoint_min_confidence=KEYPOINT_ONLY_MIN_CONFIDENCE):
    """Detection of one YOLO box measured by OpenCV, or None.

    None if there is nothing to measure in the box. The confidence is
    YOLO's; an arrow measured by OpenCV keeps its length-class confidence
    if that is lower. An arrow with keypoints takes its direction from
    them.
    """
    contour = blob_in_box(mask, yolo.box, padding)
    if yolo.kind == CUBE:
        if contour is None:
            return None
        detection = detect_cube(yolo.color, contour, camera, config)
        detection.confidence = yolo.confidence
    else:
        detection = None
        if contour is not None:
            detection = detect_arrow(
                yolo.color, contour, camera, config, mask.shape)
        if detection is None:
            detection = arrow_from_keypoints(
                yolo, camera, config, mask.shape, keypoint_min_confidence)
        else:
            detection.confidence = min(detection.confidence, yolo.confidence)
        if detection is not None and yolo.tip is not None:
            angle = keypoint_angle(yolo)
            detection.angle = float(np.radians(angle))
            detection.direction = angle_to_dir(
                angle, config.arrow_tolerance_deg)
            detection.axis_px = (yolo.tail, yolo.tip)
    if detection is None or not np.all(np.isfinite(detection.position)):
        return None
    return detection


def detect_zones(color, mask, camera, config, boxes):
    """Zones in the mask of one color, as the OpenCV node finds them.

    A blob whose center is inside a YOLO box of the same color is the
    object YOLO saw (a nearby arrow can be as big as a zone), so it is
    not tried as a zone. Neither is a blob lying inside a tray box: it is
    a colored part of the tray (the zone around the tray is bigger than the
    tray box, so it is still found).
    """
    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    found = []
    for contour in contours:
        if cv2.contourArea(contour) < config.min_area_zone:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        cx, cy = x + w / 2, y + h / 2
        if any(b.color == color and b.box[0] <= cx <= b.box[2]
               and b.box[1] <= cy <= b.box[3] for b in boxes):
            continue
        if any(b.kind == BOX and inside_box((x, y, x + w, y + h), b.box)
               for b in boxes):
            continue
        zone = detect_zone(color, contour, camera, mask.shape, config.zone)
        if zone is not None:
            found.append(zone)
    return found


def _floor_point(camera, u, v):
    """Floor point of pixel (u, v), or None if it does not reach the floor."""
    point = camera.pixel_to_floor_plane(u, v)
    if point is None or not np.all(np.isfinite(point)):
        return None
    return point


def _pixel(camera, point):
    """Pixel (u, v) of a floor-frame point, or None if behind the camera."""
    p = camera.rotation.T @ (np.asarray(point, float) - camera.translation)
    if p[2] <= 1e-6:
        return None
    return camera.matrix[:2, :2] @ (p[:2] / p[2]) + camera.matrix[:2, 2]


def expected_height(camera, u, v, height):
    """Pixels a vertical post this tall measures standing on pixel (u, v).

    None if (u, v) does not reach the floor.
    """
    foot = _floor_point(camera, u, v)
    if foot is None:
        return None
    top = _pixel(camera, foot + np.array([0.0, 0.0, height]))
    if top is None:
        return None
    return v - top[1]


def part_position(contour, camera, away, depth):
    """Floor point where the cube of one colored part is dropped, or None.

    The part is painted on the front face of the tray, standing up: the
    middle of its bottom edge is on the floor, and the cube goes depth / 2
    behind it along away (unit vector from the camera into the tray).
    Projecting the whole blob to the floor instead would throw its upper
    half far behind the tray.
    """
    x, y, w, h = cv2.boundingRect(contour)
    foot = _floor_point(camera, x + w / 2, y + h)
    if foot is None:
        return None
    return foot + away * depth / 2


def box_from_yolo(yolo, masks, camera, shape, depth=BOX_DEPTH,
                  height=BOX_HEIGHT):
    """Return the whole tray and one detection per colored part seen.

    [] if the tray YOLO found does not reach the floor.
    - Whole tray (color ''): the bottom edge of the box is where the tray
      touches the floor; its center is depth / 2 further from the camera.
      polygon is that front edge.
    - Each part (BOX_ORDER colors): the biggest blob of that color in the
      front face of the tray, the bottom strip of the box as tall as the
      face (height), not enlarged (so a floor zone around or behind the
      tray is left out). The colors are painted on the front face of the tray, standing
      up: the bottom edge of the blob is where that part of the face
      touches the floor, and the cube is dropped depth / 2 behind it, in the
      middle of the tray behind its color (part_position).
      A color too small or missing is left out.
    Measuring the colors, and not cutting the box in thirds, keeps each
    part right also when the tray is seen from a side or from behind.
    """
    x1, y1, x2, y2 = yolo.box
    front = _floor_point(camera, (x1 + x2) / 2, y2)
    if front is None:
        return []
    away = front - camera.translation
    away[2] = 0.0
    distance = float(np.linalg.norm(away))
    if distance < 1e-6:
        return []
    away /= distance
    partial = box_at_border(yolo.box, shape)
    edge = [_floor_point(camera, x, y2) for x in (x1, x2)]
    rectangle = np.array([[[x1, y1]], [[x2, y1]], [[x2, y2]], [[x1, y2]]],
                         dtype=np.int32)
    tray = Detection(
        kind=BOX, color='', position=front + away * depth / 2,
        polygon=[tuple(map(float, p)) for p in edge]
        if all(p is not None for p in edge) else [],
        confidence=yolo.confidence, partial=partial, contour=rectangle)

    face_px = expected_height(camera, (x1 + x2) / 2, y2, height)
    face = yolo.box if face_px is None or face_px <= 0 \
        else (x1, max(y1, y2 - BOX_FACE_MARGIN * face_px), x2, y2)
    box_area = max((x2 - x1) * (face[3] - face[1]), 1.0)
    parts, columns = [], []
    for color in BOX_ORDER:
        if color not in masks:
            continue
        contour = blob_in_box(masks[color], face, padding=0.0)
        if contour is None \
                or cv2.contourArea(contour) < MIN_COLOR_FILL * box_area:
            continue
        moments = cv2.moments(contour)
        if moments['m00'] <= 0:
            continue
        u = moments['m10'] / moments['m00']
        point = part_position(contour, camera, away, depth)
        if point is None:
            continue
        parts.append(Detection(
            kind=BOX, color=color, position=point,
            confidence=yolo.confidence, partial=partial, contour=contour))
        columns.append(u)
    if columns != sorted(columns):
        for detection in [tray] + parts:
            detection.confidence *= BOX_WRONG_ORDER_FACTOR
    return [tray] + parts


def inside_box(rect, box, padding=BOX_PADDING):
    """Whether rect (x1, y1, x2, y2) lies within box enlarged by padding."""
    x1, y1, x2, y2 = box
    pad_x, pad_y = padding * (x2 - x1), padding * (y2 - y1)
    return (rect[0] >= x1 - pad_x and rect[1] >= y1 - pad_y
            and rect[2] <= x2 + pad_x and rect[3] <= y2 + pad_y)


def one_tray(boxes):
    """Keep only the surest tray box: the field has a single deposit tray.

    Another 'caja' YOLO finds elsewhere is a mistake (overlapping ones are
    already merged by merge_same_object). Other boxes are left as they are.
    """
    trays = [b for b in boxes if b.kind == BOX]
    if len(trays) < 2:
        return boxes
    best = max(trays, key=lambda b: b.confidence)
    return [b for b in boxes if b.kind != BOX or b is best]
