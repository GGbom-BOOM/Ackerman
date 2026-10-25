"""Small, dependency-light geometry helpers used by the detector."""

import numpy as np


def letterbox(image, new_size, color=(114, 114, 114)):
    """Resize with unchanged aspect ratio and pad to new_size (w, h)."""
    import cv2

    height, width = image.shape[:2]
    new_w, new_h = int(new_size[0]), int(new_size[1])
    ratio = min(float(new_w) / width, float(new_h) / height)
    resized_w = int(round(width * ratio))
    resized_h = int(round(height * ratio))
    resized = cv2.resize(image, (resized_w, resized_h), interpolation=cv2.INTER_LINEAR)

    pad_w = new_w - resized_w
    pad_h = new_h - resized_h
    left = int(round(pad_w / 2.0 - 0.1))
    right = int(round(pad_w / 2.0 + 0.1))
    top = int(round(pad_h / 2.0 - 0.1))
    bottom = int(round(pad_h / 2.0 + 0.1))
    padded = cv2.copyMakeBorder(
        resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color
    )
    return padded, ratio, (left, top)


def box_xywh_to_xyxy(boxes):
    """Convert an Nx4 array from centre/width/height to x1/y1/x2/y2."""
    boxes = np.asarray(boxes, dtype=np.float32).copy()
    cx, cy, width, height = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    return np.stack(
        (cx - width / 2.0, cy - height / 2.0, cx + width / 2.0, cy + height / 2.0),
        axis=1,
    )


def scale_boxes(boxes, ratio, pad, original_shape):
    """Map boxes from letterboxed input coordinates back to the source image."""
    boxes = np.asarray(boxes, dtype=np.float32).copy()
    boxes[:, [0, 2]] -= float(pad[0])
    boxes[:, [1, 3]] -= float(pad[1])
    boxes /= float(ratio)
    height, width = original_shape[:2]
    boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]], 0, width - 1)
    boxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]], 0, height - 1)
    return boxes


def nms(boxes, scores, iou_threshold):
    """Greedy non-maximum suppression for one class."""
    if len(boxes) == 0:
        return np.empty((0,), dtype=np.int32)

    x1 = boxes[:, 0]
    y1 = boxes[:, 1]
    x2 = boxes[:, 2]
    y2 = boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]
    keep = []

    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        union = areas[i] + areas[order[1:]] - inter
        iou = inter / np.maximum(union, 1e-9)
        order = order[1:][iou <= float(iou_threshold)]

    return np.asarray(keep, dtype=np.int32)
