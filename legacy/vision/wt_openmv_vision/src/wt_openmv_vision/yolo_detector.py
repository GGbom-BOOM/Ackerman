"""YOLOv8 ONNX detector with only NumPy/OpenCV/onnxruntime dependencies."""

import ast
import os

import numpy as np

from .geometry import box_xywh_to_xyxy, letterbox, nms, scale_boxes


class YoloDetector:
    """A small YOLOv8 detect-only wrapper.

    The exported graph used here outputs [1, 4 + num_classes, anchors].
    Both the above layout and its transpose are accepted.
    """

    def __init__(
        self,
        model_path,
        input_size=320,
        conf_threshold=0.35,
        iou_threshold=0.45,
        threads=4,
        providers=None,
    ):
        if not os.path.isfile(model_path):
            raise FileNotFoundError("ONNX model not found: %s" % model_path)

        import onnxruntime as ort

        options = ort.SessionOptions()
        options.intra_op_num_threads = max(1, int(threads))
        options.inter_op_num_threads = 1
        options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        options.log_severity_level = 3

        self.providers = providers or ["CPUExecutionProvider"]
        self.session = ort.InferenceSession(
            model_path, sess_options=options, providers=self.providers
        )
        self.input_name = self.session.get_inputs()[0].name
        self.output_name = self.session.get_outputs()[0].name
        self.conf_threshold = float(conf_threshold)
        self.iou_threshold = float(iou_threshold)

        shape = self.session.get_inputs()[0].shape
        if len(shape) == 4 and isinstance(shape[2], int) and shape[2] > 0:
            self.input_size = int(shape[2])
        else:
            self.input_size = int(input_size)
        self.class_names = self._read_class_names()

    def _read_class_names(self):
        metadata = self.session.get_modelmeta().custom_metadata_map or {}
        raw = metadata.get("names")
        if raw:
            try:
                names = ast.literal_eval(raw)
                return {int(k): str(v) for k, v in names.items()}
            except (ValueError, SyntaxError):
                pass
        return {}

    def detect(self, image_bgr, class_ids, class_thresholds=None):
        """Return detections for requested class ids.

        ``class_thresholds`` may override the global confidence threshold per
        class, which lets full-frame person detection use a different threshold
        from the optional lower-frame crop detector.

        Each detection is a dict with class_id, class_name, confidence and
        x1/y1/x2/y2 in source-image pixels.
        """
        requested = [int(c) for c in class_ids if int(c) >= 0]
        thresholds = {
            int(key): float(value)
            for key, value in (class_thresholds or {}).items()
        }
        if not requested or image_bgr is None:
            return []

        padded, ratio, pad = letterbox(image_bgr, (self.input_size, self.input_size))
        rgb = padded[:, :, ::-1]
        tensor = np.ascontiguousarray(rgb.transpose(2, 0, 1)[None], dtype=np.float32)
        tensor /= 255.0

        output = self.session.run([self.output_name], {self.input_name: tensor})[0]
        array = np.asarray(output)
        if array.ndim != 3:
            raise ValueError("Unexpected YOLO output shape: %s" % (array.shape,))
        array = array[0]
        if array.shape[0] < array.shape[1]:
            array = array.T  # [anchors, 4 + classes]

        class_count = array.shape[1] - 4
        detections = []
        for class_id in requested:
            if class_id >= class_count:
                continue
            scores = array[:, 4 + class_id]
            threshold = thresholds.get(class_id, self.conf_threshold)
            mask = scores >= threshold
            if not np.any(mask):
                continue

            boxes = box_xywh_to_xyxy(array[mask, :4])
            class_scores = scores[mask]
            keep = nms(boxes, class_scores, self.iou_threshold)
            boxes = scale_boxes(boxes[keep], ratio, pad, image_bgr.shape)
            class_scores = class_scores[keep]

            for box, score in zip(boxes, class_scores):
                x1, y1, x2, y2 = [float(v) for v in box]
                detections.append(
                    {
                        "class_id": int(class_id),
                        "class_name": self.class_names.get(class_id, str(class_id)),
                        "confidence": float(score),
                        "x1": x1,
                        "y1": y1,
                        "x2": x2,
                        "y2": y2,
                        "width": max(0.0, x2 - x1),
                        "height": max(0.0, y2 - y1),
                    }
                )

        detections.sort(key=lambda d: d["confidence"], reverse=True)
        return detections
