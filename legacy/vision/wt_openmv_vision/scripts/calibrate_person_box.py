#!/usr/bin/env python3
"""Create the safe-distance reference box from one calibration image."""

import argparse
import os

import cv2

from wt_openmv_vision.person_gate import merge_person_detections
from wt_openmv_vision.phone_screen import PhoneScreenDetector
from wt_openmv_vision.yolo_detector import YoloDetector


def resolve_model_path(path):
    if os.path.isabs(path) and os.path.isfile(path):
        return path
    try:
        import rospkg

        return os.path.join(
            rospkg.RosPack().get_path("wt_openmv_vision"), path)
    except Exception:
        return path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--image", required=True)
    parser.add_argument("--output-image", default="")
    parser.add_argument("--model", default="models/yolov8n_320.onnx")
    parser.add_argument("--conf", type=float, default=0.28)
    parser.add_argument("--input-size", type=int, default=320)
    parser.add_argument(
        "--detector",
        choices=("phone_screen", "yolo"),
        default="phone_screen",
    )
    parser.add_argument(
        "--phone-roi",
        default="0.15,0.25,0.70,0.70",
        help="phone-screen ROI x,y,w,h as normalised values",
    )
    parser.add_argument(
        "--box-pixels",
        default="",
        help="manual x1,y1,x2,y2 box; skips automatic detection",
    )
    args = parser.parse_args()

    image = cv2.imread(args.image)
    if image is None:
        raise RuntimeError("cannot read image: %s" % args.image)
    height, width = image.shape[:2]
    if args.box_pixels:
        values = [float(value) for value in args.box_pixels.split(",")]
        if len(values) != 4:
            raise RuntimeError("--box-pixels must be x1,y1,x2,y2")
        x1, y1, x2, y2 = values
        best = {
            "confidence": 1.0,
            "x1": max(0.0, min(x1, x2)),
            "y1": max(0.0, min(y1, y2)),
            "x2": min(float(width), max(x1, x2)),
            "y2": min(float(height), max(y1, y2)),
        }
        best["width"] = best["x2"] - best["x1"]
        best["height"] = best["y2"] - best["y1"]
    elif args.detector == "phone_screen":
        roi_values = [float(value) for value in args.phone_roi.split(",")]
        if len(roi_values) != 4:
            raise RuntimeError("--phone-roi must be x,y,w,h")
        detector = PhoneScreenDetector(roi=roi_values)
        detections = detector.detect(image)
        if not detections:
            raise RuntimeError(
                "no phone screen detected; adjust lighting or use "
                "--box-pixels with a verified box")
        best = max(
            detections,
            key=lambda item: item["width"] * item["height"])
    else:
        detector = YoloDetector(
            resolve_model_path(args.model),
            input_size=args.input_size,
            conf_threshold=args.conf,
            iou_threshold=0.45,
            threads=2,
        )
        detections = merge_person_detections(
            detector.detect(image, [0], {0: args.conf}))
        if not detections:
            raise RuntimeError(
                "no person detected; capture again with the target fully visible")
        best = max(
            detections,
            key=lambda item: item["width"] * item["height"])
    x = max(0.0, best["x1"] / width)
    y = max(0.0, best["y1"] / height)
    w = min(1.0 - x, best["width"] / width)
    h = min(1.0 - y, best["height"] / height)

    canvas = image.copy()
    p1 = (int(round(x * width)), int(round(y * height)))
    p2 = (int(round((x + w) * width)), int(round((y + h) * height)))
    cv2.rectangle(canvas, p1, p2, (0, 215, 255), 2)
    cv2.putText(
        canvas,
        "SAFE DISTANCE BOX",
        (p1[0], max(15, p1[1] - 6)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (0, 215, 255),
        1,
        cv2.LINE_AA,
    )
    output = args.output_image or (
        os.path.splitext(args.image)[0] + "_safe_box.jpg")
    cv2.imwrite(output, canvas)

    print("confidence: %.4f" % float(best["confidence"]))
    print("pixels: x=%d y=%d w=%d h=%d image=%dx%d" % (
        best["x1"], best["y1"], best["width"], best["height"],
        width, height))
    print("person_gate_configured: true")
    print("person_safe_box: [%.6f, %.6f, %.6f, %.6f]" % (
        x, y, w, h))
    print("preview_image: %s" % os.path.abspath(output))


if __name__ == "__main__":
    main()
