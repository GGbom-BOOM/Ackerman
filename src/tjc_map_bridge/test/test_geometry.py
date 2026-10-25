import math
import unittest

from tjc_map_bridge.geometry import MapTransform


class MapTransformTest(unittest.TestCase):
    def setUp(self):
        self.transform = MapTransform(
            origin_x=-1.5,
            origin_y=-1.5,
            size_m=3.0,
            screen_left=0,
            screen_top=0,
            screen_size=240,
        )

    def test_map_corners(self):
        self.assertEqual(self.transform.world_to_screen(-1.5, -1.5), (0, 239))
        self.assertEqual(self.transform.world_to_screen(1.5, 1.5), (239, 0))
        self.assertEqual(self.transform.world_to_screen(0.0, 0.0), (120, 120))

    def test_points_outside_map_are_clamped(self):
        self.assertEqual(self.transform.world_to_screen(-10.0, 10.0), (0, 0))

    def test_arrow_points_right_at_zero_yaw(self):
        tip_to_left, left_to_right, right_to_tip = self.transform.arrow_segments(
            0.0, 0.0, 0.0
        )
        self.assertLess(tip_to_left[2], tip_to_left[0])
        self.assertNotEqual(left_to_right[1], left_to_right[3])
        self.assertLess(right_to_tip[0], right_to_tip[2])

    def test_arrow_rotates_counter_clockwise(self):
        tip_to_left, _, _ = self.transform.arrow_segments(
            0.0, 0.0, math.pi / 2.0
        )
        self.assertLess(tip_to_left[1], tip_to_left[3])


if __name__ == "__main__":
    unittest.main()

