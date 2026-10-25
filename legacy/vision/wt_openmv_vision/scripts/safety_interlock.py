#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Vision-only person reference-box interlock for ROS1 Noetic.

Navigation publishes Twist on /nav_cmd_vel. This node is the only publisher of
/cmd_vel. It forwards navigation commands only when vision data is fresh, the
safe reference box is configured, and no person is inside that box.

There is deliberately no LiDAR threshold, no release hold time, and no timed
automatic bypass. Motion resumes as soon as the calibrated box is clear.
"""

import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from wt_openmv_vision.msg import PersonArray
from wt_openmv_vision.person_gate import any_person_in_safe_zone


class SafetyInterlock(object):
    def __init__(self):
        self.person_topic = rospy.get_param(
            '~person_topic', '/vision/persons')
        self.nav_cmd_topic = rospy.get_param(
            '~nav_cmd_topic', '/nav_cmd_vel')
        self.cmd_vel_topic = rospy.get_param(
            '~cmd_vel_topic', '/cmd_vel')
        self.allow_topic = rospy.get_param(
            '~allow_topic', '/vision/allow_drive')

        self.person_min_confidence = float(
            rospy.get_param('~person_min_confidence', 0.28))
        self.person_min_area_ratio = float(
            rospy.get_param('~person_min_area_ratio', 0.0015))
        self.vision_timeout = float(
            rospy.get_param('~vision_timeout', 0.60))
        self.nav_timeout = float(
            rospy.get_param('~nav_timeout', 0.50))
        self.publish_rate = max(
            1.0, float(rospy.get_param('~publish_rate', 20.0)))

        self.person_msg = None
        self.person_time = None
        self.nav_msg = None
        self.nav_time = None
        self.last_reason = None

        self.cmd_pub = rospy.Publisher(
            self.cmd_vel_topic, Twist, queue_size=1, tcp_nodelay=True)
        self.allow_pub = rospy.Publisher(
            self.allow_topic, Bool, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber(
            self.person_topic, PersonArray, self._person_cb, queue_size=1)
        rospy.Subscriber(
            self.nav_cmd_topic, Twist, self._nav_cmd_cb, queue_size=1)
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.publish_rate), self._tick)
        rospy.on_shutdown(self._stop)
        rospy.loginfo(
            'Vision reference interlock: person=%s nav=%s -> cmd=%s',
            self.person_topic, self.nav_cmd_topic, self.cmd_vel_topic)

    def _person_cb(self, msg):
        self.person_msg = msg
        self.person_time = time.monotonic()

    def _nav_cmd_cb(self, msg):
        self.nav_msg = msg
        self.nav_time = time.monotonic()

    @staticmethod
    def _fresh(stamp, timeout, now):
        return stamp is not None and (now - stamp) <= timeout

    def _tick(self, _event):
        now = time.monotonic()
        vision_fresh = self._fresh(
            self.person_time, self.vision_timeout, now)
        nav_fresh = self._fresh(
            self.nav_time, self.nav_timeout, now)
        reference_ready = bool(
            vision_fresh and self.person_msg is not None
            and self.person_msg.reference_configured)
        blocked = bool(
            reference_ready
            and any_person_in_safe_zone(
                self.person_msg.persons,
                self.person_min_confidence,
                self.person_min_area_ratio,
            )
        )
        allow = bool(
            vision_fresh and nav_fresh and reference_ready and not blocked)

        if allow and self.nav_msg is not None:
            self.cmd_pub.publish(self.nav_msg)
        else:
            self.cmd_pub.publish(Twist())
        self.allow_pub.publish(Bool(data=allow))

        if not vision_fresh:
            reason = 'stale_vision'
        elif not reference_ready:
            reason = 'reference_not_configured'
        elif blocked:
            reason = 'person_in_safe_box'
        elif not nav_fresh:
            reason = 'stale_nav'
        else:
            reason = 'go'

        if reason != self.last_reason:
            rospy.loginfo(
                'Safety: allow=%s reason=%s reference=%s blocked=%s',
                allow, reason, reference_ready, blocked)
            self.last_reason = reason

    def _stop(self):
        try:
            self.cmd_pub.publish(Twist())
            self.allow_pub.publish(Bool(data=False))
        except Exception:
            pass


def main():
    rospy.init_node('wt_openmv_safety_interlock')
    try:
        SafetyInterlock()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()
