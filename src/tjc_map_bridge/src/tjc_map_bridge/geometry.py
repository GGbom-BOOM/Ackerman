"""Geometry used to place a ROS pose on the TJC screen."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple


Point = Tuple[int, int]
Segment = Tuple[int, int, int, int]


@dataclass(frozen=True)
class MapTransform:
    """Convert world metres to pixels for a square map displayed on screen.

    ROS conventions are used: X points right, Y points up, and yaw is positive
    counter-clockwise. The screen Y axis points down.
    """

    origin_x: float = -1.5
    origin_y: float = -1.5
    size_m: float = 3.0
    screen_left: int = 0
    screen_top: int = 0
    screen_size: int = 240

    def __post_init__(self) -> None:
        if not math.isfinite(self.origin_x) or not math.isfinite(self.origin_y):
            raise ValueError("map origin must be finite")
        if not math.isfinite(self.size_m) or self.size_m <= 0.0:
            raise ValueError("map size must be a positive finite value")
        if self.screen_size < 2:
            raise ValueError("screen size must be at least 2 pixels")

    def world_to_screen(self, x: float, y: float) -> Point:
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("world coordinates must be finite")

        pixel_span = self.screen_size - 1
        sx = self.screen_left + (x - self.origin_x) / self.size_m * pixel_span
        sy = (
            self.screen_top
            + (self.origin_y + self.size_m - y) / self.size_m * pixel_span
        )

        sx = min(max(sx, self.screen_left), self.screen_left + pixel_span)
        sy = min(max(sy, self.screen_top), self.screen_top + pixel_span)
        return int(round(sx)), int(round(sy))

    def arrow_segments(
        self,
        x: float,
        y: float,
        yaw: float,
        tip_px: float = 9.0,
        rear_px: float = 6.0,
        half_width_px: float = 6.0,
    ) -> Tuple[Segment, Segment, Segment]:
        if not math.isfinite(yaw):
            raise ValueError("yaw must be finite")
        if min(tip_px, rear_px, half_width_px) < 0.0:
            raise ValueError("arrow dimensions cannot be negative")

        pixels_per_metre = (self.screen_size - 1) / self.size_m
        forward_x = math.cos(yaw)
        forward_y = math.sin(yaw)
        right_x = -forward_y
        right_y = forward_x

        def point(forward: float, right: float) -> Point:
            wx = x + forward / pixels_per_metre * forward_x
            wy = y + forward / pixels_per_metre * forward_y
            wx += right / pixels_per_metre * right_x
            wy += right / pixels_per_metre * right_y
            return self.world_to_screen(wx, wy)

        tip = point(tip_px, 0.0)
        left = point(-rear_px, half_width_px)
        right = point(-rear_px, -half_width_px)
        return (
            (tip[0], tip[1], left[0], left[1]),
            (left[0], left[1], right[0], right[1]),
            (right[0], right[1], tip[0], tip[1]),
        )


def arrow_segments(
    transform: MapTransform,
    x: float,
    y: float,
    yaw: float,
    tip_px: float = 9.0,
    rear_px: float = 6.0,
    half_width_px: float = 6.0,
) -> Tuple[Segment, Segment, Segment]:
    """Compatibility wrapper for callers that do not keep a transform object."""

    return transform.arrow_segments(
        x=x,
        y=y,
        yaw=yaw,
        tip_px=tip_px,
        rear_px=rear_px,
        half_width_px=half_width_px,
    )

