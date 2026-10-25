#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""多航点定点导航：按配置顺序依次导航到 YAML 里配置的航点，可在指定航点停留。

每个航点通过 move_base 的 action 接口发送（与 RViz 的 2D Nav Goal 走同一条
链路：GlobalPlanner + TEB），到达后按 dwell 字段原地停住指定秒数。

航点坐标在 tarkbot_navigation/config/waypoints.yaml 里设置，列表顺序就是
行驶顺序。运行前先启动导航栈：

    roslaunch tarkbot_navigation sim_nav.launch
    roslaunch tarkbot_navigation waypoint_nav.launch

只跑本节点（导航栈已由其它方式启动）：
    rosrun tarkbot_navigation waypoint_nav.py \
        _waypoints:="$(rosparam dump ...)"   # 建议还是用 launch 加载 YAML
"""

import math
import sys
import time

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal

# 终态：到达这些状态后本次目标不再变化
TERMINAL_STATES = (
    GoalStatus.SUCCEEDED,
    GoalStatus.ABORTED,
    GoalStatus.REJECTED,
    GoalStatus.PREEMPTED,
    GoalStatus.RECALLED,
    GoalStatus.LOST,
)


class WaypointNavigator(object):
    def __init__(self):
        # 目标位姿所在的坐标系，与 move_base 的 global costmap 一致
        self.frame_id = rospy.get_param('~frame_id', 'map')
        # 单个航点的最长等待时间（秒），<=0 表示不设上限
        self.goal_timeout = float(rospy.get_param('~goal_timeout', 180.0))
        # 目标失败后的重试次数与重试前等待时间
        self.max_retries = max(0, int(rospy.get_param('~max_retries', 1)))
        self.retry_delay = max(0.0, float(rospy.get_param('~retry_delay', 2.0)))
        # 某个航点最终失败时：True 跳过它继续，False 中止整个任务
        self.continue_on_failure = bool(
            rospy.get_param('~continue_on_failure', False))
        # 停留时持续发布的零速度话题
        cmd_vel_topic = rospy.get_param('~cmd_vel_topic', '/cmd_vel')

        self.waypoints = self._parse_waypoints(
            rospy.get_param('~waypoints', []))
        self.cmd_pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=10)
        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self._last_feedback = None

    @staticmethod
    def _parse_waypoints(raw):
        """校验并规范化 YAML 里的航点列表。"""
        if not raw:
            raise ValueError(
                '参数 ~waypoints 为空，请通过 waypoint_nav.launch 加载 '
                'config/waypoints.yaml')

        waypoints = []
        for i, item in enumerate(raw):
            if not isinstance(item, dict) or 'x' not in item or 'y' not in item:
                raise ValueError('第 %d 个航点缺少 x/y：%r' % (i + 1, item))
            waypoints.append({
                'name': str(item.get('name', 'P%d' % (i + 1))),
                'x': float(item['x']),
                'y': float(item['y']),
                'yaw': float(item.get('yaw', 0.0)),
                'dwell': max(0.0, float(item.get('dwell', 0.0))),
            })
        return waypoints

    def wait_for_server(self):
        rospy.loginfo('等待 move_base action server ...')
        while not rospy.is_shutdown():
            if self.client.wait_for_server(rospy.Duration(5.0)):
                rospy.loginfo('move_base 已连接')
                return True
            rospy.loginfo('move_base 尚未就绪，继续等待 ...')
        return False

    def _feedback_cb(self, feedback):
        # 回调在 actionlib 的内部线程里执行，这里只保存最新一帧
        self._last_feedback = feedback

    def _make_goal(self, wp):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.frame_id
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = wp['x']
        goal.target_pose.pose.position.y = wp['y']
        # 绕 z 轴 yaw 的四元数：z = sin(yaw/2), w = cos(yaw/2)
        goal.target_pose.pose.orientation.z = math.sin(wp['yaw'] / 2.0)
        goal.target_pose.pose.orientation.w = math.cos(wp['yaw'] / 2.0)
        return goal

    @staticmethod
    def _state_name(state):
        if state is None:
            return 'TIMEOUT'
        names = {
            GoalStatus.PENDING: 'PENDING',
            GoalStatus.ACTIVE: 'ACTIVE',
            GoalStatus.PREEMPTED: 'PREEMPTED',
            GoalStatus.SUCCEEDED: 'SUCCEEDED',
            GoalStatus.ABORTED: 'ABORTED',
            GoalStatus.REJECTED: 'REJECTED',
            GoalStatus.RECALLED: 'RECALLED',
            GoalStatus.LOST: 'LOST',
        }
        return names.get(state, 'UNKNOWN(%s)' % state)

    def _wait_for_goal(self, wp):
        """阻塞到目标进入终态或超时；超时返回 None。"""
        deadline = None
        if self.goal_timeout > 0.0:
            deadline = time.monotonic() + self.goal_timeout

        rate = rospy.Rate(10.0)
        last_log = time.monotonic()
        while not rospy.is_shutdown():
            state = self.client.get_state()
            if state in TERMINAL_STATES:
                return state

            now = time.monotonic()
            if deadline is not None and now >= deadline:
                rospy.logwarn('航点 %s 超时（%.0f s），取消当前目标',
                              wp['name'], self.goal_timeout)
                self.client.cancel_goal()
                return None

            # 每 2 s 打一次剩余距离，方便观察进度
            if self._last_feedback is not None and now - last_log >= 2.0:
                pos = self._last_feedback.base_position.pose.position
                dist = math.hypot(wp['x'] - pos.x, wp['y'] - pos.y)
                rospy.loginfo('  前往 %s：剩余 %.2f m', wp['name'], dist)
                last_log = now

            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                return None
        return None

    def _hold(self, seconds):
        """原地停住 seconds 秒。

        move_base 到达目标后就不再发 cmd_vel，底盘会保持最后一条指令或
        依赖自身超时。这里持续发零速度，保证停留期间确实静止。
        """
        if seconds <= 0.0:
            return
        zero = Twist()
        rate = rospy.Rate(10.0)
        end = time.monotonic() + seconds
        while not rospy.is_shutdown() and time.monotonic() < end:
            self.cmd_pub.publish(zero)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                return

    def navigate_to(self, wp):
        """前往单个航点，成功返回 True。"""
        for attempt in range(self.max_retries + 1):
            if rospy.is_shutdown():
                return False

            suffix = ''
            if wp['dwell'] > 0.0:
                suffix = '，到达后停留 %.1f s' % wp['dwell']
            rospy.loginfo('前往 %s：x=%.2f, y=%.2f, yaw=%.2f%s',
                          wp['name'], wp['x'], wp['y'], wp['yaw'], suffix)

            self._last_feedback = None
            self.client.send_goal(self._make_goal(wp),
                                  feedback_cb=self._feedback_cb)
            state = self._wait_for_goal(wp)

            if rospy.is_shutdown():
                return False
            if state == GoalStatus.SUCCEEDED:
                rospy.loginfo('已到达 %s', wp['name'])
                return True

            text = self.client.get_goal_status_text() or ''
            rospy.logwarn('未能到达 %s：状态 %s %s',
                          wp['name'], self._state_name(state), text)

            if attempt < self.max_retries:
                rospy.loginfo('%.1f s 后重试 %s ...',
                              self.retry_delay, wp['name'])
                self._hold(self.retry_delay)

        return False

    def run(self):
        rospy.loginfo('共 %d 个航点，目标坐标系：%s',
                      len(self.waypoints), self.frame_id)
        for i, wp in enumerate(self.waypoints):
            rospy.loginfo('  %d/%d %s：(%.2f, %.2f), yaw=%.2f, dwell=%.1f s',
                          i + 1, len(self.waypoints), wp['name'],
                          wp['x'], wp['y'], wp['yaw'], wp['dwell'])

        if not self.wait_for_server():
            return False

        for wp in self.waypoints:
            if not self.navigate_to(wp):
                if not self.continue_on_failure:
                    rospy.logerr('航点 %s 失败，任务中止', wp['name'])
                    return False
                rospy.logwarn('航点 %s 失败，按配置跳过并继续', wp['name'])
                continue

            if wp['dwell'] > 0.0:
                rospy.loginfo('%s 停留 %.1f s', wp['name'], wp['dwell'])
                self._hold(wp['dwell'])

        rospy.loginfo('全部 %d 个航点执行完成', len(self.waypoints))
        return True

    def stop(self):
        """取消未完成的目标并停车。"""
        try:
            self.client.cancel_goal()
        except Exception:
            pass
        try:
            self.cmd_pub.publish(Twist())
        except Exception:
            pass


def main():
    rospy.init_node('waypoint_nav')
    try:
        navigator = WaypointNavigator()
    except (ValueError, TypeError, KeyError) as exc:
        rospy.logfatal('航点参数有误：%s', exc)
        return 1

    ok = False
    try:
        ok = navigator.run()
    except rospy.ROSInterruptException:
        rospy.logwarn('收到 Ctrl-C，停止定点导航')
    finally:
        navigator.stop()

    if ok:
        rospy.loginfo('定点导航任务结束')
        return 0
    rospy.logwarn('定点导航任务未完成')
    return 1


if __name__ == '__main__':
    sys.exit(main())
