"""Deposit tray found in the color masks alone (tray.find_tray)."""
import cv2
from huggin_vision.camera_model import CameraMount, view_from_mount
from huggin_vision.detections import BOX
from huggin_vision.tray import (
    blank_box, expected_height, find_tray, THREE_COLORS_CONFIDENCE,
    TrayConfig, TWO_COLORS_CONFIDENCE)
from huggin_vision.yolo_detect import box_from_yolo
import numpy as np
import pytest

K = np.array([[500.0, 0, 320], [0, 500.0, 240], [0, 0, 1]])
SHAPE = (480, 640)
MOUNT = CameraMount(x=0.1, y=0.0, height=0.25, pitch_deg=30.0)
CAMERA = view_from_mount(K, MOUNT, 90.0)
COLORS = ('blue', 'green', 'red')
# The real tray: 34 cm wide, 9.3 deep, colors on its 9.5 cm tall front
# face, at FRONT_X (x forward, y to the left). Panels from left (+y) to
# right (-y): (center y, width)
FRONT_X, WIDTH, DEPTH, HEIGHT = 0.55, 0.34, 0.093, 0.095
SLOTS = ((0.1125, 0.115), (0.0, 0.11), (-0.1125, 0.115))


def to_pixel(point):
    p = CAMERA.rotation.T @ (np.asarray(point, float) - CAMERA.translation)
    return K[:2, :2] @ (p[:2] / p[2]) + K[:2, 2]


def empty_masks():
    return {c: np.zeros(SHAPE, np.uint8) for c in COLORS}


def panel(mask, x, y_center, width, height):
    """Draw a vertical panel facing the camera, standing on the floor."""
    half = width / 2
    corners = [(x, y_center + half, 0.0), (x, y_center - half, 0.0),
               (x, y_center - half, height), (x, y_center + half, height)]
    pts = np.round([to_pixel(c) for c in corners]).astype(np.int32)
    cv2.fillPoly(mask, [pts], 255)


def tray(order=COLORS, missing=(), x=FRONT_X, gap=0.005, masks=None):
    masks = masks if masks is not None else empty_masks()
    for color, (y, width) in zip(order, SLOTS):
        if color not in missing:
            panel(masks[color], x, y, width - gap, HEIGHT)
    return masks


def cube(masks, color, x, y, size=0.02):
    panel(masks[color], x, y, size, size)
    return masks


def test_front_tray_is_found():
    box = find_tray(tray(), CAMERA)
    assert box is not None and box.kind == BOX and box.color == ''
    assert box.confidence == THREE_COLORS_CONFIDENCE
    # The box spans the three panels
    left = min(to_pixel((FRONT_X, WIDTH / 2, z))[0] for z in (0.0, HEIGHT))
    right = max(to_pixel((FRONT_X, -WIDTH / 2, z))[0]
                for z in (0.0, HEIGHT))
    assert box.box[0] == pytest.approx(left, abs=4)
    assert box.box[2] == pytest.approx(right, abs=4)


def test_found_tray_is_measured_like_a_yolo_one():
    masks = tray()
    found = {d.color: d for d in box_from_yolo(
        find_tray(masks, CAMERA), masks, CAMERA, SHAPE)}
    assert set(found) == {'', 'blue', 'green', 'red'}
    # Whole tray and each part: half the depth behind the front face, where
    # the cube is dropped
    assert found[''].position[:2] == pytest.approx(
        (FRONT_X + DEPTH / 2, 0.0), abs=0.02)
    for color, (y, _) in zip(COLORS, SLOTS):
        assert found[color].position[:2] == pytest.approx(
            (FRONT_X + DEPTH / 2, y), abs=0.02)


def test_two_colors_seen_from_a_side_give_less_confidence():
    box = find_tray(tray(missing=('red',)), CAMERA)
    assert box is not None and box.confidence == TWO_COLORS_CONFIDENCE
    box = find_tray(tray(missing=('blue',)), CAMERA)
    assert box is not None and box.confidence == TWO_COLORS_CONFIDENCE


def test_blue_and_red_alone_are_not_a_tray():
    # Not neighbours: the green between them is missing, so they are apart
    assert find_tray(tray(missing=('green',)), CAMERA) is None


def test_one_color_is_not_a_tray():
    assert find_tray(tray(missing=('green', 'red')), CAMERA) is None


def test_wrong_order_is_not_a_tray():
    assert find_tray(tray(order=('red', 'green', 'blue')), CAMERA) is None


def test_panels_far_apart_are_not_a_tray():
    assert find_tray(tray(gap=0.06), CAMERA) is None


def test_a_row_of_cubes_is_not_a_tray():
    # Three cubes side by side in the tray order, near the camera, big
    # enough in pixels, but much shorter than the tray
    masks = empty_masks()
    for color, y in zip(COLORS, (0.022, 0.0, -0.022)):
        cube(masks, color, 0.30, y)
    assert find_tray(masks, CAMERA, TrayConfig(min_area=50)) is None


def test_loose_cube_next_to_the_tray_is_left_out():
    masks = cube(tray(), 'red', 0.40, 0.20)
    box = find_tray(masks, CAMERA)
    assert box is not None
    cube_u = to_pixel((0.40, 0.20, 0.0))[0]
    assert not box.box[0] <= cube_u <= box.box[2]


def test_tray_far_away_is_still_found():
    assert find_tray(tray(x=1.2), CAMERA, TrayConfig(min_area=50)) \
        is not None


def test_nothing_in_view():
    assert find_tray(empty_masks(), CAMERA) is None


def test_expected_height_matches_the_drawing():
    bottom = to_pixel((FRONT_X, 0.0, 0.0))
    top = to_pixel((FRONT_X, 0.0, HEIGHT))
    assert expected_height(CAMERA, *bottom, HEIGHT) == pytest.approx(
        bottom[1] - top[1], abs=0.5)


def test_expected_height_above_the_horizon_is_none():
    level = view_from_mount(K, CameraMount(pitch_deg=0.0), 90.0)
    assert expected_height(level, 320, 100, HEIGHT) is None


def test_blank_box_erases_only_the_box():
    masks = cube(tray(), 'red', 0.40, 0.20)
    box = find_tray(masks, CAMERA)
    blanked = blank_box(masks, box.box)
    x1, y1, x2, y2 = (int(round(v)) for v in box.box)
    for color in COLORS:
        assert not blanked[color][y1:y2, x1:x2].any()
    # The loose cube is still there, and the input was not changed
    assert blanked['red'].sum() > 0
    assert masks['blue'].sum() > 0
