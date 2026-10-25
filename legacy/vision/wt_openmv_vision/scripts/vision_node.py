#!/usr/bin/env python3
"""ROS1 Noetic node: MV-H7 JPEG -> YOLO person -> calibrated safe box."""

import os
import time

import cv2
import rospy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Header

from wt_openmv_vision.msg import Person, PersonArray, VisionStatus
from wt_openmv_vision.person_gate import (
    ReferenceBoxGate,
    ReferencePersonTracker,
    merge_person_detections,
)
from wt_openmv_vision.phone_screen import PhoneScreenDetector
from wt_openmv_vision.serial_camera import CameraError, OpenMVCamera
from wt_openmv_vision.yolo_detector import YoloDetector


def resolve_model_path(path):
    if os.path.isabs(path) and os.path.isfile(path):
        return path
    try:
        import rospkg

        package_root = rospkg.RosPack().get_path("wt_openmv_vision")
        candidate = os.path.join(package_root, path)
        if os.path.isfile(candidate):
            return candidate
    except Exception:
        pass
    return path


class VisionNode(object):
    def __init__(self):
        self.frame_id = rospy.get_param("~frame_id", "openmv_link")
        self.person_class_id = int(rospy.get_param("~person_class_id", 0))
        self.conf_threshold = float(rospy.get_param("~conf_threshold", 0.35))
        self.person_conf_threshold = float(
            rospy.get_param("~person_conf_threshold", 0.28)
        )
        self.iou_threshold = float(rospy.get_param("~iou_threshold", 0.45))
        self.onnx_threads = int(rospy.get_param("~onnx_threads", 4))
        self.reconnect_delay = float(rospy.get_param("~reconnect_delay", 1.0))
        self.publish_debug = bool(rospy.get_param("~publish_debug", True))
        self.debug_quality = int(rospy.get_param("~debug_jpeg_quality", 70))
        self.status_period = float(rospy.get_param("~status_period", 1.0))

        self.person_crop_fallback = bool(
            rospy.get_param("~person_crop_fallback", False)
        )
        self.person_crop_conf_threshold = float(
            rospy.get_param("~person_crop_conf_threshold", 0.24)
        )
        crop_param = rospy.get_param(
            "~person_crop_roi", [0.0, 0.25, 1.0, 0.75]
        )
        self.person_crop_roi = tuple(float(v) for v in crop_param)

        self.use_phone_screen_detector = bool(
            rospy.get_param("~use_phone_screen_detector", True)
        )
        self.detect_yolo_person = bool(
            rospy.get_param("~detect_yolo_person", False)
        )
        phone_roi = rospy.get_param(
            "~phone_screen_roi", [0.15, 0.25, 0.70, 0.70]
        )
        phone_thresholds = rospy.get_param(
            "~phone_screen_thresholds", [80, 100, 120, 140, 160, 180, 200]
        )
        self.phone_screen_detector = PhoneScreenDetector(
            roi=phone_roi,
            min_area_ratio=float(
                rospy.get_param("~phone_screen_min_area_ratio", 0.012)
            ),
            min_aspect=float(
                rospy.get_param("~phone_screen_min_aspect", 1.25)
            ),
            max_aspect=float(
                rospy.get_param("~phone_screen_max_aspect", 3.5)
            ),
            min_brightness=float(
                rospy.get_param("~phone_screen_min_brightness", 90)
            ),
            thresholds=phone_thresholds,
        )

        safe_box = rospy.get_param(
            "~person_safe_box", [0.0, 0.0, 0.0, 0.0]
        )
        self.gate = ReferenceBoxGate(
            safe_box=safe_box,
            configured=bool(
                rospy.get_param("~person_gate_configured", False)
            ),
            height_scale=float(
                rospy.get_param("~person_safe_height_scale", 1.0)
            ),
            bottom_tolerance=float(
                rospy.get_param("~person_safe_bottom_tolerance", 0.04)
            ),
            center_band=float(
                rospy.get_param("~person_gate_center_band", 0.35)
            ),
        )
        self.person_tracker = ReferencePersonTracker(
            self.gate,
            min_iou=float(
                rospy.get_param("~person_track_min_iou", 0.05)
            ),
            max_center_distance=float(
                rospy.get_param("~person_track_max_center_distance", 0.30)
            ),
            max_age_sec=float(
                rospy.get_param("~person_track_max_age_sec", 0.80)
            ),
        )

        self.detector = None
        self.model_loaded = False
        if self.detect_yolo_person:
            model_path = resolve_model_path(
                rospy.get_param("~model_path", "models/yolov8n_320.onnx")
            )
            try:
                self.detector = YoloDetector(
                    model_path,
                    input_size=int(rospy.get_param("~input_size", 320)),
                    conf_threshold=self.conf_threshold,
                    iou_threshold=self.iou_threshold,
                    threads=self.onnx_threads,
                )
                self.model_loaded = True
                rospy.loginfo("Loaded YOLO person model: %s", model_path)
            except Exception as exc:
                rospy.logerr("YOLO model unavailable: %s", exc)

        self.camera = OpenMVCamera(
            port=rospy.get_param("~serial_port", "/dev/ttyACM0"),
            baudrate=int(rospy.get_param("~baudrate", 115200)),
            timeout=float(rospy.get_param("~serial_timeout", 2.0)),
            dtr=bool(rospy.get_param("~serial_dtr", False)),
            startup_delay=float(
                rospy.get_param("~serial_startup_delay", 0.2)
            ),
            bootstrap_main=bool(
                rospy.get_param("~camera_bootstrap", True)
            ),
            bootstrap_delay=float(
                rospy.get_param("~camera_bootstrap_delay", 6.0)
            ),
        )

        self.person_pub = rospy.Publisher(
            "vision/persons", PersonArray, queue_size=5
        )
        self.status_pub = rospy.Publisher(
            "vision/status", VisionStatus, queue_size=5
        )
        self.debug_pub = None
        if self.publish_debug:
            self.debug_pub = rospy.Publisher(
                "vision/debug/compressed", CompressedImage, queue_size=2
            )

        self.camera_connected = False
        self.fps = 0.0
        self.last_status_time = 0.0
        self.person_tracks = 0
        if self.use_phone_screen_detector and self.detect_yolo_person:
            self.mode = "phone_screen+yolo_person_gate"
        elif self.use_phone_screen_detector:
            self.mode = "phone_screen_gate"
        elif self.detect_yolo_person and self.model_loaded:
            self.mode = "yolo_person_gate"
        else:
            self.mode = "reference_gate_no_detector"

        rospy.on_shutdown(self.camera.close)
        rospy.loginfo(
            "MV-H7 person gate started: port=%s mode=%s debug=%s",
            self.camera.port, self.mode, self.publish_debug,
        )
        rospy.loginfo(
            "Safe reference box: configured=%s box=%s height=%.3f "
            "bottom=%.3f center_x=%.3f",
            self.gate.configured,
            self.gate.safe_box,
            self.gate.safe_height_ratio,
            self.gate.safe_bottom_ratio,
            self.gate.safe_center_x_ratio,
        )
        if not self.gate.configured:
            rospy.logwarn(
                "Safe reference box is NOT configured. "
                "The safety interlock will keep the car stopped."
            )

    def _header(self):
        return Header(stamp=rospy.Time.now(), frame_id=self.frame_id)

    def _detect(self, frame):
        persons = []
        if self.use_phone_screen_detector:
            persons.extend(self.phone_screen_detector.detect(frame))
        if self.detect_yolo_person and self.detector is not None:
            detections = self.detector.detect(
                frame,
                [self.person_class_id],
                {self.person_class_id: self.person_conf_threshold},
            )
            yolo_persons = [
                d for d in detections
                if d["class_id"] == self.person_class_id
            ]
            if self.person_crop_fallback and not yolo_persons:
                yolo_persons = self._detect_person_crop(frame)
            persons.extend(merge_person_detections(yolo_persons))
        return persons

    def _detect_person_crop(self, frame):
        height, width = frame.shape[:2]
        x, y, w, h = self.person_crop_roi
        x0 = max(0, min(width - 1, int(round(x * width))))
        y0 = max(0, min(height - 1, int(round(y * height))))
        x1 = max(x0 + 1, min(width, int(round((x + w) * width))))
        y1 = max(y0 + 1, min(height, int(round((y + h) * height))))
        crop = frame[y0:y1, x0:x1]
        if crop.size == 0:
            return []
        detections = self.detector.detect(
            crop,
            [self.person_class_id],
            {self.person_class_id: self.person_crop_conf_threshold},
        )
        persons = []
        for detection in detections:
            if detection["class_id"] != self.person_class_id:
                continue
            item = dict(detection)
            item["x1"] += x0
            item["x2"] += x0
            item["y1"] += y0
            item["y2"] += y0
            persons.append(item)
        return persons

    @staticmethod
    def _person_message(det, frame_shape):
        height, width = frame_shape[:2]
        cx = (det["x1"] + det["x2"]) / 2.0
        cy = (det["y1"] + det["y2"]) / 2.0
        area_ratio = (det["width"] * det["height"]) / float(
            max(1, width * height)
        )
        return Person(
            confidence=float(det["confidence"]),
            track_id=int(det.get("track_id", 0)),
            target_type=str(det.get("target_type", "person")),
            x=int(round(det["x1"])),
            y=int(round(det["y1"])),
            width=int(round(det["width"])),
            height=int(round(det["height"])),
            center_x=float(cx / max(1, width)),
            center_y=float(cy / max(1, height)),
            area_ratio=float(area_ratio),
            box_height_ratio=float(
                det.get("box_height_ratio", 0.0)
            ),
            box_bottom_ratio=float(
                det.get("box_bottom_ratio", 0.0)
            ),
            box_center_x_ratio=float(
                det.get("box_center_x_ratio", 0.0)
            ),
            in_safe_zone=bool(det.get("in_safe_zone", False)),
        )

    def _publish_debug(self, frame, persons, header):
        if self.debug_pub is None:
            return
        canvas = frame.copy()
        height, width = canvas.shape[:2]

        if self.gate.configured:
            x, y, w, h = self.gate.safe_box
            p1 = (
                max(0, min(width - 1, int(round(x * width)))),
                max(0, min(height - 1, int(round(y * height)))),
            )
            p2 = (
                max(0, min(width - 1, int(round((x + w) * width)))),
                max(0, min(height - 1, int(round((y + h) * height)))),
            )
            cv2.rectangle(canvas, p1, p2, (0, 215, 255), 2)
            cv2.putText(
                canvas,
                "SAFE STOP BOX",
                (p1[0], max(12, p1[1] - 4)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.42,
                (0, 215, 255),
                1,
                cv2.LINE_AA,
            )

        for det in persons:
            p1 = (int(det["x1"]), int(det["y1"]))
            p2 = (int(det["x2"]), int(det["y2"]))
            stop = bool(det.get("in_safe_zone", False))
            color = (0, 0, 255) if stop else (0, 255, 0)
            cv2.rectangle(canvas, p1, p2, color, 2)
            label = "%s P%d %.2f H%.2f %s" % (
                str(det.get("target_type", "person")).upper(),
                int(det.get("track_id", 0)),
                float(det["confidence"]),
                float(det.get("box_height_ratio", 0.0)),
                "STOP" if stop else "track",
            )
            cv2.putText(
                canvas,
                label,
                (p1[0], max(12, p1[1] - 4)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                color,
                1,
                cv2.LINE_AA,
            )

        ok, encoded = cv2.imencode(
            ".jpg", canvas,
            [int(cv2.IMWRITE_JPEG_QUALITY), self.debug_quality],
        )
        if not ok:
            return
        msg = CompressedImage()
        msg.header = header
        msg.format = "jpeg"
        msg.data = encoded.tobytes()
        self.debug_pub.publish(msg)

    def _publish_status(self, inference_ms, header):
        now = time.time()
        if now - self.last_status_time < self.status_period:
            return
        self.last_status_time = now
        msg = VisionStatus()
        msg.header = header
        msg.fps = float(self.fps)
        msg.inference_ms = float(inference_ms)
        msg.camera_connected = bool(self.camera_connected)
        msg.model_loaded = bool(self.model_loaded)
        msg.mode = self.mode
        msg.reference_configured = bool(self.gate.configured)
        msg.safe_height_ratio = float(self.gate.safe_height_ratio)
        msg.person_tracks = int(self.person_tracks)
        self.status_pub.publish(msg)

    def loop(self):
        last_loop = time.time()
        while not rospy.is_shutdown():
            try:
                frame, _stamp = self.camera.capture()
                self.camera_connected = True
            except CameraError as exc:
                self.camera_connected = False
                rospy.logwarn_throttle(
                    5.0, "MV-H7 camera unavailable: %s; retrying", exc
                )
                self._publish_status(0.0, self._header())
                time.sleep(self.reconnect_delay)
                continue

            started = time.time()
            try:
                raw_persons = self._detect(frame)
                persons = self.person_tracker.update(
                    raw_persons,
                    frame.shape[1],
                    frame.shape[0],
                    time.monotonic(),
                )
            except Exception as exc:
                rospy.logerr_throttle(5.0, "Inference error: %s", exc)
                persons = []

            inference_ms = (time.time() - started) * 1000.0
            loop_dt = max(1e-6, time.time() - last_loop)
            last_loop = time.time()
            instant_fps = 1.0 / loop_dt
            self.fps = (
                instant_fps if self.fps <= 0.0
                else 0.85 * self.fps + 0.15 * instant_fps
            )

            header = self._header()
            msg = PersonArray(header=header)
            msg.reference_configured = bool(self.gate.configured)
            msg.persons = [
                self._person_message(det, frame.shape)
                for det in persons
            ]
            msg.count = len(msg.persons)
            self.person_tracks = msg.count
            self.person_pub.publish(msg)
            self._publish_debug(frame, persons, header)
            self._publish_status(inference_ms, header)


def main():
    rospy.init_node("wt_openmv_vision")
    node = VisionNode()
    try:
        node.loop()
    except rospy.ROSInterruptException:
        pass
    finally:
        node.camera.close()


if __name__ == "__main__":
    main()
