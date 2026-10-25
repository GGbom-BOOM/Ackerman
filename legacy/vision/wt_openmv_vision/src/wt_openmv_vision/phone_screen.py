"""Detect a bright portrait phone screen used as the calibrated target."""

import cv2


class PhoneScreenDetector(object):
    def __init__(
        self,
        roi=(0.15, 0.25, 0.70, 0.70),
        min_area_ratio=0.012,
        min_aspect=1.25,
        max_aspect=3.5,
        min_brightness=90,
        thresholds=None,
    ):
        self.roi = tuple(float(v) for v in roi)
        self.min_area_ratio = max(0.0, float(min_area_ratio))
        self.min_aspect = max(0.1, float(min_aspect))
        self.max_aspect = max(self.min_aspect, float(max_aspect))
        self.min_brightness = max(0.0, float(min_brightness))
        self.thresholds = tuple(
            int(v) for v in (thresholds or [80, 100, 120, 140, 160, 180, 200])
        )

    @staticmethod
    def _iou(left, right):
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

    def detect(self, frame_bgr):
        if frame_bgr is None:
            return []
        image_height, image_width = frame_bgr.shape[:2]
        rx, ry, rw, rh = self.roi
        x0 = max(0, min(image_width - 1, int(round(rx * image_width))))
        y0 = max(0, min(image_height - 1, int(round(ry * image_height))))
        x1 = max(x0 + 1, min(image_width, int(round((rx + rw) * image_width))))
        y1 = max(y0 + 1, min(image_height, int(round((ry + rh) * image_height))))
        crop = frame_bgr[y0:y1, x0:x1]
        if crop.size == 0:
            return []

        gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (3, 3), 0)
        crop_height, crop_width = gray.shape[:2]
        image_area = float(image_width * image_height)
        candidates = []
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))

        for threshold in self.thresholds:
            _ret, mask = cv2.threshold(
                blurred, threshold, 255, cv2.THRESH_BINARY)
            mask = cv2.morphologyEx(
                mask, cv2.MORPH_CLOSE, kernel, iterations=2)
            mask = cv2.morphologyEx(
                mask, cv2.MORPH_OPEN, kernel, iterations=1)
            contours, _hierarchy = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                x, y, width, height = cv2.boundingRect(contour)
                if width < 12 or height < 24:
                    continue
                contour_area = float(cv2.contourArea(contour))
                box_area = float(width * height)
                area_ratio = box_area / image_area
                aspect = float(height) / max(1.0, float(width))
                if area_ratio < self.min_area_ratio:
                    continue
                if aspect < self.min_aspect or aspect > self.max_aspect:
                    continue
                if width > crop_width * 0.92 or height > crop_height * 0.96:
                    continue
                mean_brightness = float(
                    gray[y:y + height, x:x + width].mean())
                if mean_brightness < self.min_brightness:
                    continue
                fill_ratio = contour_area / max(box_area, 1.0)
                if fill_ratio < 0.25:
                    continue
                score = box_area * mean_brightness * min(1.0, fill_ratio * 2.0)
                confidence = min(
                    0.99,
                    0.55 + 0.44 * min(1.0, area_ratio / 0.08),
                )
                candidates.append(
                    {
                        "score": score,
                        "confidence": confidence,
                        "x1": float(x + x0),
                        "y1": float(y + y0),
                        "x2": float(x + x0 + width),
                        "y2": float(y + y0 + height),
                    }
                )

        candidates.sort(key=lambda item: item["score"], reverse=True)
        kept = []
        kept_scores = []
        for candidate in candidates:
            box = (
                candidate["x1"], candidate["y1"],
                candidate["x2"], candidate["y2"],
            )
            if any(self._iou(box, existing) > 0.35 for existing in kept):
                continue
            kept.append(box)
            kept_scores.append(float(candidate["confidence"]))
            if len(kept) >= 3:
                break

        results = []
        for box, confidence in zip(kept, kept_scores):
            results.append(
                {
                    "class_id": -2,
                    "class_name": "phone_screen",
                    "target_type": "phone_screen",
                    "confidence": float(confidence),
                    "x1": float(box[0]),
                    "y1": float(box[1]),
                    "x2": float(box[2]),
                    "y2": float(box[3]),
                    "width": float(box[2] - box[0]),
                    "height": float(box[3] - box[1]),
                }
            )
        return results
