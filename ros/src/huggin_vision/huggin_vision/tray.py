"""Find the deposit tray in the color masks, without YOLO.

The tray (one in the field, at the start) seen from the front is three
colored panels side by side: blue on the left, green in the middle, red on
the right (BOX_ORDER), all as tall as the tray and standing on the floor.
Nothing else in the maze looks like that: cubes are small and loose, arrows
are apart and arrow-shaped.

find_tray looks for those panels:
1. The blobs of each color bigger than min_area are candidates.
2. Neighbours in BOX_ORDER, left to right, with no big gap between them,
   of similar height and with their bottom edges level (on the floor).
3. Their height must match a tray this tall (TrayConfig.height) at the
   distance where their bottom touches the floor: this rejects a row of
   cubes, which are much shorter, even near the camera. The height and not
   the width is used, because from a side the width looks shorter.
Three colors give the full confidence; two (a side view) less; one is not
enough, it could be a cube.

The result is a YoloBox like the one YOLO gives for the class 'caja', so
yolo_detect.box_from_yolo measures it the same way in both modes.
No ROS here, so it can be tested with plain images.
"""
from dataclasses import dataclass

import cv2
from huggin_vision.detections import BOX
from huggin_vision.yolo_detect import (
    BOX_DEPTH, BOX_HEIGHT, BOX_ORDER, expected_height, YoloBox)

# Confidence of a tray seen with its three colors, and with only two
THREE_COLORS_CONFIDENCE = 0.9
TWO_COLORS_CONFIDENCE = 0.6


@dataclass
class TrayConfig:
    """Size of the tray and how strict the search is."""

    depth: float = BOX_DEPTH  # m, front to back (where the cube is dropped)
    height: float = BOX_HEIGHT  # m, of the front face
    min_area: int = 300  # pixels, smaller blobs are not panels
    # Gap allowed between two panels, as a fraction of the panel height
    max_gap: float = 0.3
    # Bottom edges this far apart (fraction of the height) are not level
    max_bottom_step: float = 0.3
    # Taller panel / shorter panel at most this
    max_height_ratio: float = 1.6
    # Measured height / expected height between 1 / this and this
    size_tolerance: float = 2.0


def _panels(mask, min_area):
    """Bounding rectangles (x1, y1, x2, y2) of the big blobs of a mask."""
    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    rects = []
    for contour in contours:
        if cv2.contourArea(contour) < min_area:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        rects.append((x, y, x + w, y + h))
    return rects


def _neighbours(left, right, config):
    """Whether panel right stands just to the right of panel left."""
    h_left, h_right = left[3] - left[1], right[3] - right[1]
    shorter, taller = sorted((h_left, h_right))
    if shorter <= 0 or taller / shorter > config.max_height_ratio:
        return False
    if abs(left[3] - right[3]) > config.max_bottom_step * taller:
        return False
    gap = right[0] - left[2]
    # A little overlap is fine (blurred edges); a big one is not side by side
    return -config.max_gap * taller <= gap <= config.max_gap * taller


def _right_size(group, camera, config):
    """Whether the panels are as tall as the tray where they stand."""
    for x1, y1, x2, y2 in group:
        expected = expected_height(camera, (x1 + x2) / 2, y2, config.height)
        if expected is None or expected <= 0:
            return False
        ratio = (y2 - y1) / expected
        if not 1 / config.size_tolerance <= ratio <= config.size_tolerance:
            return False
    return True


def _chains(panels, config):
    """Every row of neighbouring panels in BOX_ORDER, two or three long.

    panels is {color: [rect, ...]}; each chain is a list of rects, left to
    right, of consecutive colors of BOX_ORDER.
    """
    chains = []
    for start in range(len(BOX_ORDER) - 1):
        partial = [[r] for r in panels.get(BOX_ORDER[start], [])]
        for color in BOX_ORDER[start + 1:]:
            partial = [c + [r] for c in partial
                       for r in panels.get(color, [])
                       if _neighbours(c[-1], r, config)]
            chains += partial
    return chains


def find_tray(masks, camera, config=TrayConfig()):
    """Return the YoloBox of the tray seen in the masks, or None.

    masks is {color: binary mask}. Of all the rows of panels found, three
    colors beat two, then the bigger one wins (there is one tray).
    """
    panels = {color: _panels(masks[color], config.min_area)
              for color in BOX_ORDER if color in masks}
    chains = [c for c in _chains(panels, config)
              if _right_size(c, camera, config)]
    if not chains:
        return None

    def rank(chain):
        area = sum((x2 - x1) * (y2 - y1) for x1, y1, x2, y2 in chain)
        return len(chain), area

    best = max(chains, key=rank)
    box = (min(r[0] for r in best), min(r[1] for r in best),
           max(r[2] for r in best), max(r[3] for r in best))
    confidence = THREE_COLORS_CONFIDENCE if len(best) == len(BOX_ORDER) \
        else TWO_COLORS_CONFIDENCE
    return YoloBox(BOX, '', confidence, tuple(float(v) for v in box))


def blank_box(masks, box):
    """Copy of masks with the box erased.

    So the panels of the tray are not taken for zones or cubes afterwards.
    """
    x1, y1, x2, y2 = (int(round(v)) for v in box)
    out = {}
    for color, mask in masks.items():
        mask = mask.copy()
        mask[max(y1, 0):max(y2, 0), max(x1, 0):max(x2, 0)] = 0
        out[color] = mask
    return out
