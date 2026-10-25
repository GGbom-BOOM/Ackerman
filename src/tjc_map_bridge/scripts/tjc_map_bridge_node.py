#!/usr/bin/env python3
"""Publish the localized map pose as a triangular car marker on a TJC screen."""

from __future__ import print_function

import math
import time

import rospy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped

from tjc_map_bridge.geometry import MapTransform
from tjc_map_bridge.serial_link import TjcSerialLink


YELLOW_RGB565 = 65504


def yaw_from_quaternion(orientation):
    x = orientation.x
    y = orientation.y
    z = orientation.z
    w = orientation.w
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class TjcMapBridge:
    def __init__(self):
        self.port = rospy.get_param("~port", "/dev/ttyUSB0")
        self.baudrate = int(rospy.get_param("~baudrate", 9600))
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.target_frame = rospy.get_param(
            "~target_frame", "base_footprint")
        self.tf_timeout = max(
            0.01, float(rospy.get_param("~tf_timeout", 0.08)))
        self.amcl_pose_topic = rospy.get_param(
            "~amcl_pose_topic", "/amcl_pose")
        self.amcl_timeout = max(
            0.1, float(rospy.get_param("~amcl_timeout", 1.0)))
        self.map_picture_id = int(rospy.get_param("~map_picture_id", 0))
        self.map_picture_x = int(rospy.get_param("~map_picture_x", 0))
        self.map_picture_y = int(rospy.get_param("~map_picture_y", 0))
        self.update_rate = max(
            1.0, float(rospy.get_param("~update_rate", 8.0)))
        self.min_pixel_change = float(
            rospy.get_param("~min_pixel_change", 0.5))
        self.max_serial_failures = int(
            rospy.get_param("~max_serial_failures", 5))
        self.heading_offset = float(
            rospy.get_param("~heading_offset_rad", 0.0)
        )
        self.marker_offset_x = float(
            rospy.get_param("~marker_offset_x", 0.0)
        )
        self.marker_offset_y = float(
            rospy.get_param("~marker_offset_y", 0.0)
        )
        self.map_rotation = float(
            rospy.get_param("~map_rotation_rad", 0.0)
        )
        self.map_rotation_anchor_x = float(
            rospy.get_param("~map_rotation_anchor_x", 0.0)
        )
        self.map_rotation_anchor_y = float(
            rospy.get_param("~map_rotation_anchor_y", 0.0)
        )
        self.arrow_color = int(
            rospy.get_param("~arrow_color", YELLOW_RGB565))

        self.transform = MapTransform(
            origin_x=float(rospy.get_param("~map_origin_x", -1.0)),
            origin_y=float(rospy.get_param("~map_origin_y", -2.0)),
            size_m=float(rospy.get_param("~map_size_m", 3.0)),
            screen_left=int(rospy.get_param("~screen_left", 0)),
            screen_top=int(rospy.get_param("~screen_top", 0)),
            screen_size=int(rospy.get_param("~screen_size", 240)),
        )
        self.link = TjcSerialLink(self.port, self.baudrate)

        self.last_draw_time = 0.0
        self.last_pose_px = None
        self.last_yaw = None
        self.last_source = None
        self.serial_failures = 0
        self.connected = False
        self.amcl_pose = None
        self.amcl_pose_time = None

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(2.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        rospy.Subscriber(
            self.amcl_pose_topic,
            PoseWithCovarianceStamped,
            self.amcl_pose_callback,
            queue_size=1,
        )

        self.connect(initial=True)
        self.draw_background()
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.update_rate), self._tick)
        rospy.on_shutdown(self.shutdown)

        rospy.loginfo(
            "TJC map bridge: %s at %d baud; pose %s -> %s "
            "(fallback %s), picture %d",
            self.port,
            self.baudrate,
            self.map_frame,
            self.target_frame,
            self.amcl_pose_topic,
            self.map_picture_id,
        )

    def connect(self, initial=False):
        last_error = None
        for attempt in range(1, self.max_serial_failures + 1):
            try:
                self.link.open()
                self.connected = True
                self.serial_failures = 0
                if not initial:
                    rospy.loginfo("Reconnected to TJC display on %s", self.port)
                return True
            except Exception as exc:
                last_error = exc
                if attempt < self.max_serial_failures:
                    time.sleep(0.4)

        self.connected = False
        if initial:
            raise RuntimeError(
                "Cannot open {} at {} baud: {}".format(
                    self.port, self.baudrate, last_error
                )
            )
        rospy.logerr_throttle(
            2.0, "Cannot reconnect to TJC display: %s", last_error)
        return False

    def draw_background(self):
        if not self.connected and not self.connect():
            return
        try:
            self.link.send_all([
                "pic {},{},{}".format(
                    self.map_picture_x,
                    self.map_picture_y,
                    self.map_picture_id,
                )
            ])
        except Exception as exc:
            rospy.logwarn_throttle(
                2.0, "TJC map background write failed: %s", exc
            )
            self.link.close()
            self.connected = False

    def _map_point(self, x, y):
        if abs(self.map_rotation) < 1e-12:
            return float(x), float(y)
        dx = float(x) - self.map_rotation_anchor_x
        dy = float(y) - self.map_rotation_anchor_y
        cosine = math.cos(self.map_rotation)
        sine = math.sin(self.map_rotation)
        return (
            self.map_rotation_anchor_x + cosine * dx - sine * dy,
            self.map_rotation_anchor_y + sine * dx + cosine * dy,
        )

    def draw(self, x, y, yaw):
        offset = yaw + self.heading_offset
        map_x, map_y = self._map_point(x, y)
        px, py = self.transform.world_to_screen(map_x, map_y)
        px += self.marker_offset_x
        py += self.marker_offset_y
        segments = self.transform.arrow_segments(map_x, map_y, offset)
        segments = [
            (
                x1 + self.marker_offset_x,
                y1 + self.marker_offset_y,
                x2 + self.marker_offset_x,
                y2 + self.marker_offset_y,
            )
            for x1, y1, x2, y2 in segments
        ]
        commands = [
            "pic {},{},{}".format(
                self.map_picture_x,
                self.map_picture_y,
                self.map_picture_id,
            )
        ]
        commands.extend(
            "line {},{},{},{},{}".format(
                int(round(x1)),
                int(round(y1)),
                int(round(x2)),
                int(round(y2)),
                self.arrow_color,
            )
            for x1, y1, x2, y2 in segments
        )

        if not self.connected and not self.connect():
            return

        try:
            self.link.send_all(commands)
            self.serial_failures = 0
        except Exception as exc:
            self.serial_failures += 1
            rospy.logwarn_throttle(
                2.0, "TJC serial write failed (%d): %s",
                self.serial_failures, exc
            )
            self.link.close()
            self.connected = False
            if self.serial_failures >= self.max_serial_failures:
                self.connect()
            return

        self.last_draw_time = time.monotonic()
        self.last_pose_px = (px, py)
        self.last_yaw = yaw

    def amcl_pose_callback(self, msg):
        self.amcl_pose = msg
        self.amcl_pose_time = time.monotonic()

    def _pose_from_tf(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.target_frame,
                rospy.Time(0),
                rospy.Duration(self.tf_timeout),
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
            tf2_ros.TransformException,
            rospy.ROSException,
        ):
            return None

        translation = transform.transform.translation
        orientation = transform.transform.rotation
        return (
            float(translation.x),
            float(translation.y),
            yaw_from_quaternion(orientation),
            "tf:{}->{}".format(self.map_frame, self.target_frame),
        )

    def _pose_from_amcl(self):
        if self.amcl_pose is None or self.amcl_pose_time is None:
            return None
        if time.monotonic() - self.amcl_pose_time > self.amcl_timeout:
            return None
        frame = self.amcl_pose.header.frame_id
        if frame and frame != self.map_frame:
            return None
        pose = self.amcl_pose.pose.pose
        return (
            float(pose.position.x),
            float(pose.position.y),
            yaw_from_quaternion(pose.orientation),
            "amcl_pose",
        )

    def _tick(self, _event):
        pose = self._pose_from_tf()
        if pose is None:
            pose = self._pose_from_amcl()
        if pose is None:
            rospy.logwarn_throttle(
                5.0,
                "Waiting for pose: TF %s->%s unavailable and %s is stale",
                self.map_frame,
                self.target_frame,
                self.amcl_pose_topic,
            )
            return

        x, y, yaw, source = pose
        now = time.monotonic()
        map_x, map_y = self._map_point(x, y)
        px, py = self.transform.world_to_screen(map_x, map_y)
        px += self.marker_offset_x
        py += self.marker_offset_y
        if self.last_pose_px is not None and self.last_yaw is not None:
            old_px, old_py = self.last_pose_px
            pixel_delta = math.hypot(px - old_px, py - old_py)
            yaw_delta = abs(math.atan2(
                math.sin(yaw - self.last_yaw),
                math.cos(yaw - self.last_yaw),
            ))
            if (
                pixel_delta < self.min_pixel_change
                and yaw_delta < 0.025
                and now - self.last_draw_time < 1.0
            ):
                return

        if source != self.last_source:
            rospy.loginfo(
                "TJC pose source: %s; map=(%.3f, %.3f, %.3f) -> pixel=(%d, %d)",
                source,
                x,
                y,
                yaw,
                px,
                py,
            )
            self.last_source = source

        self.draw(x, y, yaw)

    def shutdown(self):
        self.link.close()


def main():
    rospy.init_node("tjc_map_bridge")
    TjcMapBridge()
    rospy.spin()


if __name__ == "__main__":
    main()
