"""Deposit tray (YOLO class 'caja'): the whole tray and its colored parts."""
import cv2
import numpy as np
import pytest

from huggin_vision.blobs import DetectorConfig
from huggin_vision.camera_model import CameraMount, view_from_mount
from huggin_vision.detections import ARROW, BOX, ZONE
from huggin_vision.yolo_detect import (
    BOX_WRONG_ORDER_FACTOR, YoloBox, box_from_yolo, boxes_from_records,
    detect_zones, merge_same_object, one_tray)
from huggin_vision.zone import ZoneConfig

K = np.array([[500.0, 0, 320], [0, 500.0, 240], [0, 0, 1]])
SHAPE = (480, 640)
MOUNT = CameraMount(x=0.1, y=0.0, height=0.25, pitch_deg=30.0)
CAMERA = view_from_mount(K, MOUNT, 90.0)
# The real tray (34 cm wide, 9.3 deep, 9.5 tall) on the floor ahead,
# centered at (TRAY_X, TRAY_Y): x is forward, y to the left. The colors are
# painted on its front face, standing up
TRAY_X, TRAY_Y = 0.70, 0.0
TRAY_WIDTH, TRAY_DEPTH, TRAY_HEIGHT = 0.34, 0.093, 0.095
FRONT_X = TRAY_X - TRAY_DEPTH / 2
# Its parts from left (+y) to right (-y): (center y, width)
PARTS = {'blue': (0.1125, 0.115), 'green': (0.0, 0.11),
         'red': (-0.1125, 0.115)}
PART_Y = {color: y for color, (y, _) in PARTS.items()}


def floor_to_pixel(point):
    point = [*point, 0.0] if len(point) == 2 else point
    p = CAMERA.rotation.T @ (np.array(point, float) - CAMERA.translation)
    return K[:2, :2] @ (p[:2] / p[2]) + K[:2, 2]


def floor_polygon_pixels(x1, x2, y1, y2):
    corners = [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]
    return np.round([floor_to_pixel(c) for c in corners]).astype(np.int32)


def fill(mask, polygon):
    cv2.fillPoly(mask, [polygon], 255)


def face_polygon_pixels(y1, y2):
    """Pixels of a stretch of the front face, from y1 to y2."""
    corners = [(FRONT_X, y1, 0.0), (FRONT_X, y2, 0.0),
               (FRONT_X, y2, TRAY_HEIGHT), (FRONT_X, y1, TRAY_HEIGHT)]
    return np.round([floor_to_pixel(c) for c in corners]).astype(np.int32)


def tray_masks(order=('blue', 'green', 'red'), missing=()):
    """Masks of a tray whose parts, left to right, have the colors order."""
    masks = {c: np.zeros(SHAPE, np.uint8) for c in ('blue', 'green', 'red')}
    for color, slot in zip(order, ('blue', 'green', 'red')):
        if color in missing:
            continue
        y, width = PARTS[slot]
        fill(masks[color], face_polygon_pixels(
            y - width / 2 + 0.003, y + width / 2 - 0.003))
    return masks


def tray_silhouette():
    """Pixels of the outline of the whole tray (a 3D box)."""
    half = TRAY_WIDTH / 2
    corners = [(x, y, z) for x in (FRONT_X, FRONT_X + TRAY_DEPTH)
               for y in (-half, half) for z in (0.0, TRAY_HEIGHT)]
    pts = np.round([floor_to_pixel(c) for c in corners]).astype(np.int32)
    return cv2.convexHull(pts)


def tray_box(confidence=0.9):
    """Return the box YOLO gives: the whole tray, front face and top."""
    x, y, w, h = cv2.boundingRect(tray_silhouette())
    return YoloBox(BOX, '', confidence, (x, y, x + w, y + h))


def by_color(detections):
    return {d.color: d for d in detections}


def test_caja_is_a_tray_without_color():
    (box,) = boxes_from_records(
        [{'name': 'caja', 'conf': 0.8, 'xyxy': [1, 2, 3, 4]}])
    assert box.kind == BOX and box.color == ''


def test_tray_and_its_three_parts():
    found = by_color(box_from_yolo(tray_box(), tray_masks(), CAMERA, SHAPE))
    assert set(found) == {'', 'blue', 'green', 'red'}
    assert all(d.kind == BOX for d in found.values())
    tray = found['']
    assert tray.position[:2] == pytest.approx((TRAY_X, TRAY_Y), abs=0.02)
    assert len(tray.polygon) == 2 and not tray.partial
    for color, y in PART_Y.items():
        assert found[color].position[:2] == pytest.approx(
            (TRAY_X, y), abs=0.02)
    # blue on the left (+y), red on the right
    assert found['blue'].position[1] > found['green'].position[1] \
        > found['red'].position[1]
    assert found['blue'].confidence == pytest.approx(0.9)


def test_a_missing_color_leaves_the_others():
    found = by_color(box_from_yolo(
        tray_box(), tray_masks(missing=('green',)), CAMERA, SHAPE))
    assert set(found) == {'', 'blue', 'red'}


def test_parts_in_the_wrong_order_lower_the_confidence():
    found = box_from_yolo(
        tray_box(), tray_masks(order=('red', 'green', 'blue')), CAMERA, SHAPE)
    assert len(found) == 4
    for d in found:
        assert d.confidence == pytest.approx(0.9 * BOX_WRONG_ORDER_FACTOR)
    # The colors are still where they were measured: red now on the left
    assert by_color(found)['red'].position[1] > 0.05


def test_box_above_the_horizon_gives_nothing():
    level = view_from_mount(K, CameraMount(pitch_deg=0.0), 90.0)
    box = YoloBox(BOX, '', 0.9, (300, 50, 340, 100))
    assert box_from_yolo(box, tray_masks(), level, SHAPE) == []


def test_two_boxes_on_one_tray_become_one():
    a, b = tray_box(0.9), tray_box(0.6)
    b.box = tuple(v + 2 for v in b.box)
    assert len(merge_same_object([a, b], tray_masks())) == 1


@pytest.mark.parametrize('zone_color', ['green', 'blue'])
def test_zone_around_the_tray_stays_a_zone(zone_color):
    """Find the zone around the tray, and the tray's part of its color apart.

    The tray stands at the start, in the green zone (blue also tried): the
    zone is still found, and the tray's part of the same color is neither
    taken for the zone nor moved by the floor around it.
    """
    masks = tray_masks()
    half = 0.30   # zone 60 x 60 cm around the tray
    zone = np.zeros(SHAPE, np.uint8)
    fill(zone, floor_polygon_pixels(TRAY_X - half, TRAY_X + half,
                                    TRAY_Y - half, TRAY_Y + half))
    # The tray (with a rim) covers the middle of the zone
    rim_x, rim_y = TRAY_DEPTH / 2 + 0.02, TRAY_WIDTH / 2 + 0.02
    cv2.fillPoly(zone, [floor_polygon_pixels(
        TRAY_X - rim_x, TRAY_X + rim_x, TRAY_Y - rim_y, TRAY_Y + rim_y)], 0)
    # The tray stands up and hides the floor behind it
    cv2.fillPoly(zone, [tray_silhouette()], 0)
    masks[zone_color] = cv2.bitwise_or(masks[zone_color], zone)
    box = tray_box()
    config = DetectorConfig(min_area_zone=500, zone=ZoneConfig(size=0.60))

    zones = detect_zones(zone_color, masks[zone_color], CAMERA, config, [box])
    assert len(zones) == 1 and zones[0].kind == ZONE

    found = by_color(box_from_yolo(box, masks, CAMERA, SHAPE))
    for color, y in PART_Y.items():
        assert found[color].position[:2] == pytest.approx(
            (TRAY_X, y), abs=0.02)


def test_only_the_surest_tray_is_kept():
    """There is a single tray: a second 'caja' elsewhere is a YOLO mistake."""
    sure, unsure = tray_box(0.9), tray_box(0.5)
    unsure.box = (10, 10, 60, 60)
    arrow = YoloBox(ARROW, 'red', 0.4, (400, 100, 450, 150))
    kept = one_tray([unsure, arrow, sure])
    assert [b.confidence for b in kept if b.kind == BOX] == [0.9]
    assert arrow in kept


def test_a_part_alone_is_not_a_zone():
    """A part of the tray big enough to pass as a zone is skipped."""
    masks = tray_masks()
    config = DetectorConfig(min_area_zone=50, zone=ZoneConfig(size=0.10))
    assert detect_zones('green', masks['green'], CAMERA, config,
                        [tray_box()]) == []
