"""Person tracking and calibrated safe-distance reference-box gating.

The calibration image defines one person box captured while the target is at
the desired stopping distance. At runtime a detected person is considered
inside the early-stop zone when its box is at least as large (vertical size),
at least as low in the image, and within the configured horizontal band.

No camera height, pitch, focal length, LiDAR or traffic-light state is used.
"""

import math


class ReferenceBoxGate(object):
    def __init__(
        self,
        safe_box=None,
        configured=False,
        height_scale=1.0,
        bottom_tolerance=0.04,
        center_band=0.35,
    ):
        self.safe_box = self._normalise_box(safe_box)
        self.configured = bool(configured) and self.safe_box is not None
        self.height_scale = max(0.1, float(height_scale))
        self.bottom_tolerance = max(0.0, float(bottom_tolerance))
        self.center_band = min(1.0, max(0.01, float(center_band)))

    @staticmethod
    def _normalise_box(box):
        if box is None or len(box) != 4:
            return None
        values = [float(v) for v in box]
        x, y, width, height = values
        if width <= 0.0 or height <= 0.0:
            return None
        if not all(math.isfinite(v) for v in values):
            return None
        return (x, y, width, height)

    @property
    def safe_height_ratio(self):
        return 0.0 if self.safe_box is None else float(self.safe_box[3])

    @property
    def safe_bottom_ratio(self):
        if self.safe_box is None:
            return 0.0
        return float(self.safe_box[1] + self.safe_box[3])

    @property
    def safe_center_x_ratio(self):
        if self.safe_box is None:
            return 0.5
        return float(self.safe_box[0] + self.safe_box[2] / 2.0)

    def metrics(self, detection, image_width, image_height):
        width = max(1.0, float(image_width))
        height = max(1.0, float(image_height))
        x1 = float(detection["x1"])
        y1 = float(detection["y1"])
        x2 = float(detection["x2"])
        y2 = float(detection["y2"])
        return {
            "box_height_ratio": max(0.0, y2 - y1) / height,
            "box_bottom_ratio": max(0.0, min(1.0, y2 / height)),
            "box_center_x_ratio": max(
                0.0, min(1.0, (x1 + x2) / (2.0 * width))),
        }

    def evaluate(self, detection, image_width, image_height):
        metrics = self.metrics(detection, image_width, image_height)
        if not self.configured:
            metrics.update(
                {
                    "in_safe_zone": False,
                    "height_ok": False,
                    "bottom_ok": False,
                    "center_ok": False,
                }
            )
            return metrics

        height_ok = metrics["box_height_ratio"] >= (
            self.safe_height_ratio * self.height_scale)
        bottom_ok = metrics["box_bottom_ratio"] >= (
            self.safe_bottom_ratio - self.bottom_tolerance)
        center_ok = abs(
            metrics["box_center_x_ratio"] - self.safe_center_x_ratio
        ) <= self.center_band
        metrics.update(
            {
                "in_safe_zone": bool(height_ok and bottom_ok and center_ok),
                "height_ok": bool(height_ok),
                "bottom_ok": bool(bottom_ok),
                "center_ok": bool(center_ok),
            }
        )
        return metrics


def any_person_in_safe_zone(
    persons,
    min_confidence,
    min_area_ratio,
):
    """Return True when a confirmed person is inside the calibrated zone."""
    for person in persons:
        if (
            bool(person.in_safe_zone)
            and float(person.confidence) >= float(min_confidence)
            and float(person.area_ratio) >= float(min_area_ratio)
        ):
            return True
    return False


def merge_person_detections(detections, min_intersection_ratio=0.25):
    """Merge overlapping person boxes that describe the same target.

    The compact detector occasionally splits a close person into an upper-body
    and a leg box. Their union is a better reference for size-based stopping.
    """
    items = list(detections)
    if len(items) <= 1:
        return items

    def box(item):
        return (
            float(item["x1"]), float(item["y1"]),
            float(item["x2"]), float(item["y2"]),
        )

    def overlap_ratio(left, right):
        x1 = max(left[0], right[0])
        y1 = max(left[1], right[1])
        x2 = min(left[2], right[2])
        y2 = min(left[3], right[3])
        intersection = max(0.0, x2 - x1) * max(0.0, y2 - y1)
        left_area = max(0.0, left[2] - left[0]) * max(
            0.0, left[3] - left[1])
        right_area = max(0.0, right[2] - right[0]) * max(
            0.0, right[3] - right[1])
        smaller = max(min(left_area, right_area), 1e-9)
        union = max(left_area + right_area - intersection, 1e-9)
        return intersection / smaller, intersection / union

    parent = list(range(len(items)))

    def find(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    def union(left, right):
        left_root = find(left)
        right_root = find(right)
        if left_root != right_root:
            parent[right_root] = left_root

    boxes = [box(item) for item in items]
    for left in range(len(items)):
        for right in range(left + 1, len(items)):
            min_ratio, iou = overlap_ratio(boxes[left], boxes[right])
            if min_ratio >= float(min_intersection_ratio) or iou >= 0.05:
                union(left, right)

    groups = {}
    for index, item in enumerate(items):
        groups.setdefault(find(index), []).append(item)

    merged = []
    for group in groups.values():
        group_boxes = [box(item) for item in group]
        x1 = min(item[0] for item in group_boxes)
        y1 = min(item[1] for item in group_boxes)
        x2 = max(item[2] for item in group_boxes)
        y2 = max(item[3] for item in group_boxes)
        best = max(group, key=lambda item: float(item["confidence"]))
        result = dict(best)
        result.update(
            {
                "x1": float(x1),
                "y1": float(y1),
                "x2": float(x2),
                "y2": float(y2),
                "width": max(0.0, x2 - x1),
                "height": max(0.0, y2 - y1),
                "confidence": max(
                    float(item["confidence"]) for item in group),
            }
        )
        merged.append(result)
    merged.sort(
        key=lambda item: item["width"] * item["height"],
        reverse=True,
    )
    return merged


def _box_iou(left, right):
    x1 = max(left[0], right[0])
    y1 = max(left[1], right[1])
    x2 = min(left[2], right[2])
    y2 = min(left[3], right[3])
    intersection = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    left_area = max(0.0, left[2] - left[0]) * max(
        0.0, left[3] - left[1])
    right_area = max(0.0, right[2] - right[0]) * max(
        0.0, right[3] - right[1])
    return intersection / max(left_area + right_area - intersection, 1e-9)


class _Track(object):
    def __init__(self, track_id, detection, now):
        self.track_id = int(track_id)
        self.box = self._box(detection)
        self.last_seen = float(now)

    @staticmethod
    def _box(detection):
        return (
            float(detection["x1"]), float(detection["y1"]),
            float(detection["x2"]), float(detection["y2"]),
        )


class ReferencePersonTracker(object):
    """Short-term association so each detection keeps a stable display ID."""

    def __init__(
        self,
        gate,
        min_iou=0.05,
        max_center_distance=0.30,
        max_age_sec=0.8,
    ):
        self.gate = gate
        self.min_iou = min(1.0, max(0.0, float(min_iou)))
        self.max_center_distance = max(
            0.0, float(max_center_distance))
        self.max_age_sec = max(0.1, float(max_age_sec))
        self.tracks = {}
        self.next_id = 1

    def _score(self, track, detection, width, height):
        box = _Track._box(detection)
        iou = _box_iou(track.box, box)
        left_cx = (track.box[0] + track.box[2]) / 2.0
        left_cy = (track.box[1] + track.box[3]) / 2.0
        right_cx = (box[0] + box[2]) / 2.0
        right_cy = (box[1] + box[3]) / 2.0
        centre_distance = math.hypot(
            (left_cx - right_cx) / max(1.0, width),
            (left_cy - right_cy) / max(1.0, height),
        )
        if iou < self.min_iou and centre_distance > self.max_center_distance:
            return None
        return iou + 0.30 * (1.0 - min(1.0, centre_distance))

    def _new_track(self, detection, now):
        track = _Track(self.next_id, detection, now)
        self.next_id += 1
        self.tracks[track.track_id] = track
        return track

    def update(self, detections, width, height, now):
        width = float(width)
        height = float(height)
        now = float(now)
        candidates = []
        for track_id, track in self.tracks.items():
            for index, detection in enumerate(detections):
                score = self._score(track, detection, width, height)
                if score is not None:
                    candidates.append((score, track_id, index))
        candidates.sort(reverse=True)

        used_tracks = set()
        used_detections = set()
        matches = {}
        for _score, track_id, index in candidates:
            if track_id in used_tracks or index in used_detections:
                continue
            used_tracks.add(track_id)
            used_detections.add(index)
            matches[index] = self.tracks[track_id]

        assigned = {}
        for index, detection in enumerate(detections):
            track = matches.get(index)
            if track is None:
                track = self._new_track(detection, now)
            track.box = _Track._box(detection)
            track.last_seen = now
            assigned[index] = track

        stale = [
            track_id for track_id, track in self.tracks.items()
            if now - track.last_seen > self.max_age_sec
        ]
        for track_id in stale:
            del self.tracks[track_id]

        results = []
        for index, detection in enumerate(detections):
            gate_metrics = self.gate.evaluate(
                detection, width, height)
            result = dict(detection)
            result.update(gate_metrics)
            result["track_id"] = int(assigned[index].track_id)
            results.append(result)
        return results
