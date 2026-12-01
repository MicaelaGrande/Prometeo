
"""PROMETEO: Association between YOLO and OpenCV contours."""

import cv2
import numpy as np

from huggin_vision.segmentation import (
    in_range,
    clean_mask,
)


# YOLO class -> PROMETEO kind and color

CLASS_MAP = {
    'azul': ('arrow', 'blue'),
    'roja': ('arrow', 'red'),
    'verde': ('arrow', 'green'),
    'cubo_azul': ('cube', 'blue'),
    'cubo_rojo': ('cube', 'red'),
    'cubo_verde': ('cube', 'green'),
}


def bbox_iou(box_a, box_b):
    """Intersection over union between two bounding boxes."""

    ax1, ay1, ax2, ay2 = box_a
    bx1, by1, bx2, by2 = box_b

    x1 = max(ax1, bx1)
    y1 = max(ay1, by1)
    x2 = min(ax2, bx2)
    y2 = min(ay2, by2)

    intersection = (
        max(0.0, x2 - x1)
        * max(0.0, y2 - y1)
    )

    area_a = (
        max(0.0, ax2 - ax1)
        * max(0.0, ay2 - ay1)
    )

    area_b = (
        max(0.0, bx2 - bx1)
        * max(0.0, by2 - by1)
    )

    union = area_a + area_b - intersection

    return intersection / union if union > 0 else 0.0


def contour_bbox(contour):
    """Return contour bounding box in xyxy format."""

    x, y, w, h = cv2.boundingRect(contour)

    return (x, y, x + w, y + h)


def extract_yolo(result):
    """Extract detections from the trained YOLO model."""

    detections = []

    if result.boxes is None:
        return detections

    boxes = result.boxes.xyxy.cpu().tolist()
    classes = result.boxes.cls.cpu().tolist()
    scores = result.boxes.conf.cpu().tolist()

    for i, box in enumerate(boxes):

        class_id = int(classes[i])
        class_name = result.names[class_id]

        if class_name not in CLASS_MAP:
            continue

        kind, color = CLASS_MAP[class_name]

        detections.append({
            'kind': kind,
            'color': color,
            'class_name': class_name,
            'confidence': float(scores[i]),
            'bbox': box,
        })

    return detections


def extract_contours(masks):
    """Extract contours from the original full-frame masks."""

    candidates = []

    for color, mask in masks.items():

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_NONE
        )

        for contour in contours:

            candidates.append({
                'color': color,
                'contour': contour,
                'bbox': contour_bbox(contour),
                'area': cv2.contourArea(contour),
            })

    return candidates


def associate(
    yolo_detections,
    contours,
    min_iou=0.30
):
    """Associate YOLO detections with OpenCV contours."""

    possible_matches = []

    for yi, yolo in enumerate(yolo_detections):

        for ci, candidate in enumerate(contours):

            # YOLO determines the object color.

            if yolo['color'] != candidate['color']:
                continue

            iou = bbox_iou(
                yolo['bbox'],
                candidate['bbox']
            )

            if iou < min_iou:
                continue

            score = iou * yolo['confidence']

            possible_matches.append(
                (score, yi, ci, iou)
            )

    possible_matches.sort(reverse=True)

    used_yolo = set()
    used_contours = set()

    matches = []

    for score, yi, ci, iou in possible_matches:

        if yi in used_yolo:
            continue

        if ci in used_contours:
            continue

        matches.append({
            'yolo': yolo_detections[yi],
            'candidate': contours[ci],
            'iou': float(iou),
            'method': 'global_hsv',
        })

        used_yolo.add(yi)
        used_contours.add(ci)

    unmatched_yolo = [
        detection
        for i, detection in enumerate(yolo_detections)
        if i not in used_yolo
    ]

    return matches, unmatched_yolo


def recover_local_contour(
    yolo,
    hsv,
    ranges,
    min_iou=0.30,
    padding=0.20
):
    """
    Recover a missing contour inside a region
    previously detected by YOLO.

    This function does not detect new objects.
    It only recovers geometric information.
    """

    color = yolo['color']

    if color not in ranges:
        return None

    height, width = hsv.shape[:2]

    x1, y1, x2, y2 = yolo['bbox']

    # Expand the YOLO bounding box.

    pad_x = (x2 - x1) * padding
    pad_y = (y2 - y1) * padding

    left = max(
        0,
        int(np.floor(x1 - pad_x))
    )

    top = max(
        0,
        int(np.floor(y1 - pad_y))
    )

    right = min(
        width,
        int(np.ceil(x2 + pad_x))
    )

    bottom = min(
        height,
        int(np.ceil(y2 + pad_y))
    )

    if right <= left or bottom <= top:
        return None

    # Extract the ROI without resizing it.

    roi = hsv[top:bottom, left:right]

    lower, upper = ranges[color]

    # Use the original HSV limits without
    # global automatic saturation adaptation.

    mask = clean_mask(
        in_range(
            roi,
            lower,
            upper
        )
    )

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_NONE
    )

    best_match = None
    best_iou = 0.0

    for contour in contours:

        x, y, w, h = cv2.boundingRect(contour)

        # Reject incomplete contours touching
        # the artificial ROI boundaries.

        if (
            x <= 0
            or y <= 0
            or x + w >= mask.shape[1]
            or y + h >= mask.shape[0]
        ):
            continue

        # Recover the original image coordinates.

        contour = contour.copy()

        contour[:, :, 0] += left
        contour[:, :, 1] += top

        box = contour_bbox(contour)

        iou = bbox_iou(
            yolo['bbox'],
            box
        )

        if iou < min_iou:
            continue

        if iou > best_iou:

            best_iou = iou

            best_match = {
                'yolo': yolo,
                'candidate': {
                    'color': color,
                    'contour': contour,
                    'bbox': box,
                    'area': cv2.contourArea(contour),
                },
                'iou': float(iou),
                'method': 'local_hsv',
            }

    return best_match
