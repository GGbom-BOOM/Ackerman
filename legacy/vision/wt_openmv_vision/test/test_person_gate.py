import unittest

from wt_openmv_vision.person_gate import (
    ReferenceBoxGate,
    ReferencePersonTracker,
    merge_person_detections,
)


class ReferenceBoxGateTest(unittest.TestCase):
    def setUp(self):
        self.gate = ReferenceBoxGate(
            safe_box=[0.30, 0.20, 0.40, 0.60],
            configured=True,
            height_scale=1.0,
            bottom_tolerance=0.03,
            center_band=0.35,
        )

    def test_same_box_is_inside(self):
        detection = {
            "x1": 72, "y1": 64, "x2": 168, "y2": 256,
        }
        result = self.gate.evaluate(detection, 240, 320)
        self.assertTrue(result["in_safe_zone"])

    def test_too_small_box_is_outside(self):
        detection = {
            "x1": 90, "y1": 110, "x2": 150, "y2": 250,
        }
        result = self.gate.evaluate(detection, 240, 320)
        self.assertFalse(result["in_safe_zone"])
        self.assertFalse(result["height_ok"])

    def test_side_box_is_outside_horizontal_band(self):
        detection = {
            "x1": 0, "y1": 64, "x2": 50, "y2": 256,
        }
        result = self.gate.evaluate(detection, 240, 320)
        self.assertFalse(result["center_ok"])
        self.assertFalse(result["in_safe_zone"])

    def test_unconfigured_gate_never_triggers(self):
        gate = ReferenceBoxGate(configured=False)
        result = gate.evaluate(
            {"x1": 72, "y1": 64, "x2": 168, "y2": 256},
            240,
            320,
        )
        self.assertFalse(result["in_safe_zone"])

    def test_overlapping_upper_and_lower_boxes_are_merged(self):
        merged = merge_person_detections([
            {"confidence": 0.80, "x1": 136, "y1": 112,
             "x2": 222, "y2": 203},
            {"confidence": 0.55, "x1": 145, "y1": 144,
             "x2": 239, "y2": 268},
        ])
        self.assertEqual(len(merged), 1)
        self.assertAlmostEqual(merged[0]["x1"], 136.0)
        self.assertAlmostEqual(merged[0]["y1"], 112.0)
        self.assertAlmostEqual(merged[0]["x2"], 239.0)
        self.assertAlmostEqual(merged[0]["y2"], 268.0)

    def test_tracker_keeps_id_for_small_motion(self):
        tracker = ReferencePersonTracker(self.gate)
        first = tracker.update(
            [{"confidence": 0.9, "x1": 72, "y1": 64,
              "x2": 168, "y2": 256}],
            240, 320, 10.0,
        )
        second = tracker.update(
            [{"confidence": 0.9, "x1": 74, "y1": 65,
              "x2": 170, "y2": 257}],
            240, 320, 10.25,
        )
        self.assertEqual(first[0]["track_id"], second[0]["track_id"])
        self.assertTrue(second[0]["in_safe_zone"])


if __name__ == "__main__":
    unittest.main()
