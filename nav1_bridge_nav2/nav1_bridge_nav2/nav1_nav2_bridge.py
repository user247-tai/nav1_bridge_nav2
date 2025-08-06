#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from builtin_interfaces.msg import Time
from std_msgs.msg import Header
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus as R2Status

from ros1_nav_compat_msgs.msg import (
    MoveBaseActionGoal, MoveBaseActionFeedback, MoveBaseActionResult,
    MoveBaseFeedback, MoveBaseResult, MoveBaseGoal,
    GoalID, GoalStatus, GoalStatusArray
)

import uuid
from datetime import datetime

def now_header(node: Node, frame_id: str = "") -> Header:
    h = Header()
    t = node.get_clock().now().to_msg()
    h.stamp = t
    h.frame_id = frame_id
    return h

def gen_goal_id() -> str:
    return uuid.uuid4().hex

def r2_to_r1_status(r2_status: int) -> int:
    # Map ROS2 action status -> ROS1 actionlib status
    if r2_status == R2Status.STATUS_UNKNOWN:
        return GoalStatus.LOST
    elif r2_status == R2Status.STATUS_ACCEPTED:
        return GoalStatus.PENDING
    elif r2_status == R2Status.STATUS_EXECUTING:
        return GoalStatus.ACTIVE
    elif r2_status == R2Status.STATUS_CANCELING:
        return GoalStatus.PREEMPTING
    elif r2_status == R2Status.STATUS_SUCCEEDED:
        return GoalStatus.SUCCEEDED
    elif r2_status == R2Status.STATUS_CANCELED:
        return GoalStatus.PREEMPTED
    elif r2_status == R2Status.STATUS_ABORTED:
        return GoalStatus.ABORTED
    return GoalStatus.LOST

class Nav1ToNav2Bridge(Node):
    def __init__(self):
        super().__init__('nav1_to_nav2_bridge')

        self.declare_parameter('nav2_action_name', 'navigate_to_pose')
        self.nav2_action_name = self.get_parameter('nav2_action_name').get_parameter_value().string_value

        # ROS1-compat topics
        self.goal_sub = self.create_subscription(
            MoveBaseActionGoal, '/move_base/goal', self.goal_cb, 10)
        self.cancel_sub = self.create_subscription(
            GoalID, '/move_base/cancel', self.cancel_cb, 10)
        self.fb_pub = self.create_publisher(
            MoveBaseActionFeedback, '/move_base/feedback', 10)
        self.status_pub = self.create_publisher(
            GoalStatusArray, '/move_base/status', 10)
        self.result_pub = self.create_publisher(
            MoveBaseActionResult, '/move_base/result', 10)

        # Nav2 action client
        self.ac = ActionClient(self, NavigateToPose, self.nav2_action_name)

        self.active_goal_handle = None
        self.active_goal_id = None
        self.active_status = GoalStatus.PENDING

        # publish status at 5 Hz
        self.status_timer = self.create_timer(0.2, self.publish_status)

        self.get_logger().info(f'Waiting for Nav2 action server: {self.nav2_action_name}')
        self.ac.wait_for_server()
        self.get_logger().info('Nav2 action server available')

    # ---- Incoming ROS1 /move_base goal
    def goal_cb(self, msg: MoveBaseActionGoal):
        # Preempt current
        if self.active_goal_handle is not None:
            self.get_logger().info('Preempting existing goal')
            self.active_goal_handle.cancel_goal_async()

        if not msg.goal_id.id:
            msg.goal_id.id = gen_goal_id()

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = msg.goal.target_pose
        goal_msg.behavior_tree = ''  # or set a BT file if you use custom ones

        send_future = self.ac.send_goal_async(goal_msg, feedback_callback=self.nav2_feedback_cb)
        send_future.add_done_callback(lambda fut, gid=msg.goal_id: self.goal_response_cb(fut, gid))

    def goal_response_cb(self, fut, ros1_goal_id: GoalID):
        goal_handle = fut.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Nav2 goal rejected')
            self.active_goal_handle = None
            self.active_goal_id = None
            self.active_status = GoalStatus.REJECTED
            self.publish_status()
            self.publish_result(GoalStatus.REJECTED)
            return

        self.active_goal_handle = goal_handle
        self.active_goal_id = ros1_goal_id.id
        self.active_status = GoalStatus.ACTIVE
        self.publish_status()

        # wait for result
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.result_cb)

    # ---- Cancel from ROS1
    def cancel_cb(self, msg: GoalID):
        if self.active_goal_handle is None:
            return
        if (not msg.id) or (msg.id == self.active_goal_id):
            self.get_logger().info('Cancel requested')
            self.active_status = GoalStatus.PREEMPTING
            self.publish_status()
            self.active_goal_handle.cancel_goal_async()

    # ---- Nav2 feedback -> ROS1 feedback
    def nav2_feedback_cb(self, fb):
        fb_msg = MoveBaseActionFeedback()
        fb_msg.header = now_header(self)
        st = GoalStatus()
        st.goal_id = GoalID(stamp=fb_msg.header.stamp, id=self.active_goal_id or "")
        st.status = GoalStatus.ACTIVE
        st.text = 'executing'
        fb_msg.status = st

        mb_fb = MoveBaseFeedback()
        mb_fb.base_position = fb.feedback.current_pose
        fb_msg.feedback = mb_fb
        self.fb_pub.publish(fb_msg)

        self.active_status = GoalStatus.ACTIVE
        self.publish_status()

    # ---- Nav2 result -> ROS1 result
    def result_cb(self, fut):
        res = fut.result()  # NavigateToPose.GetResult.Response
        # Prefer action status; fall back to error_code if needed
        r1_status = r2_to_r1_status(res.status)
        if r1_status == GoalStatus.SUCCEEDED and hasattr(res.result, 'error_code') and res.result.error_code != 0:
            # Nav2 reported success status but non-zero error_code (rare); treat as aborted
            r1_status = GoalStatus.ABORTED

        self.publish_result(r1_status)

        self.active_goal_handle = None
        self.active_goal_id = None
        self.active_status = GoalStatus.PENDING
        self.publish_status()

    def publish_result(self, r1_status: int):
        msg = MoveBaseActionResult()
        msg.header = now_header(self)
        st = GoalStatus()
        st.goal_id = GoalID(stamp=msg.header.stamp, id=self.active_goal_id or "")
        st.status = r1_status
        st.text = 'done' if r1_status == GoalStatus.SUCCEEDED else 'failed'
        msg.status = st
        msg.result = MoveBaseResult()  # empty
        self.result_pub.publish(msg)

    def publish_status(self):
        arr = GoalStatusArray()
        arr.header = now_header(self)
        if self.active_goal_id:
            st = GoalStatus()
            st.goal_id = GoalID(stamp=arr.header.stamp, id=self.active_goal_id)
            st.status = self.active_status
            st.text = ''
            arr.status_list = [st]
        else:
            arr.status_list = []
        self.status_pub.publish(arr)

def main():
    rclpy.init()
    node = Nav1ToNav2Bridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
