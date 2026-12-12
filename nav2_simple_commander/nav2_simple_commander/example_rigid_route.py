#! /usr/bin/env python3
# Copyright (c) 2026 Hello Robot Inc. (Ola Ghattas)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import math

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputeAndTrackRoute
from nav2_msgs.msg import RouteEdge
from nav2_msgs.srv import DynamicEdges
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav2_simple_commander.utils import euler_to_quaternion
import rclpy
from rclpy.client import Client
from rclpy.task import Future
from std_srvs.srv import Trigger

"""
Basic navigation demo to follow a route rigidly, one edge at a time.

With reroute enabled, it closes an edge ahead of the robot mid-drive and asks the
route server to reroute.
"""

# Edges within this heading change are driven as one straight line
# (should match edge_alignment_threshold)
STRAIGHT_ANGLE = 0.1


def makePose(navigator: BasicNavigator, x: float, y: float, yaw: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation = euler_to_quaternion(0.0, 0.0, yaw)
    return pose


def edgeHeading(edge: RouteEdge) -> float:
    return math.atan2(edge.end.y - edge.start.y, edge.end.x - edge.start.x)


def isStraight(a: RouteEdge, b: RouteEdge) -> bool:
    diff = edgeHeading(b) - edgeHeading(a)
    return abs(math.atan2(math.sin(diff), math.cos(diff))) <= STRAIGHT_ANGLE


class RerouteDemo:
    """
    Reroute the robot mid-drive.

    Close an edge further along the straight path the robot is driving on, then trigger a reroute.
    """

    def __init__(self, navigator: BasicNavigator) -> None:
        self.navigator = navigator
        self.done = False
        self.close_client: Client = navigator.create_client(
            DynamicEdges, 'route_server/DynamicEdgesScorer/adjust_edges')
        self.reroute_client: Client = navigator.create_client(
            Trigger, 'route_server/ReroutingService/reroute')
        # The route server's tracking feedback, as seen by the behavior tree
        self.feedback_sub = navigator.create_subscription(
            ComputeAndTrackRoute.Impl.FeedbackMessage,
            'compute_and_track_route/_action/feedback', self.feedbackCallback, 10)

    def feedbackCallback(self, msg: ComputeAndTrackRoute.Impl.FeedbackMessage) -> None:
        if self.done:
            return
        edges = msg.feedback.route.edges
        ids = [edge.edgeid for edge in edges]
        if msg.feedback.current_edge_id not in ids:
            return
        idx = ids.index(msg.feedback.current_edge_id)

        # Wait until the robot is driving at least 3 edges in a straight line, then close
        # the third one, so the new route has to turn off that line
        if idx + 2 >= len(edges) or idx == 0:
            return
        if not (isStraight(edges[idx], edges[idx + 1]) and
                isStraight(edges[idx + 1], edges[idx + 2])):
            return

        self.done = True
        closed = edges[idx + 2]
        self.navigator.info(
            f'Closing edge {closed.edgeid} from ({closed.start.x:.1f}, {closed.start.y:.1f}) '
            f'to ({closed.end.x:.1f}, {closed.end.y:.1f}) and rerouting')
        request = DynamicEdges.Request()
        request.closed_edges = [closed.edgeid]
        self.close_client.call_async(request).add_done_callback(self.closedCallback)

    def closedCallback(self, future: Future) -> None:
        if not future.result() or not future.result().success:
            self.navigator.error('Failed to close the edge')
            return
        self.reroute_client.call_async(Trigger.Request())


def main() -> None:
    rclpy.init()

    node = rclpy.create_node('rigid_route_example')
    for name in ('start_pose', 'goal_pose'):
        for field in ('x', 'y', 'yaw'):
            node.declare_parameter(f'{name}.{field}', 0.0)
    node.declare_parameter('behavior_tree', '')
    node.declare_parameter('reroute', False)
    start = [node.get_parameter(f'start_pose.{f}').value for f in ('x', 'y', 'yaw')]
    goal = [node.get_parameter(f'goal_pose.{f}').value for f in ('x', 'y', 'yaw')]
    behavior_tree = node.get_parameter('behavior_tree').value
    reroute = node.get_parameter('reroute').value
    node.destroy_node()

    navigator = BasicNavigator()

    # Set our demo's initial pose
    navigator.setInitialPose(makePose(navigator, *start))
    navigator.waitUntilNav2Active()

    if reroute:
        reroute_demo = RerouteDemo(navigator)  # noqa: F841

    # Go to the goal with the rigid route behavior tree
    navigator.info(f'Driving the route rigidly to ({goal[0]:.2f}, {goal[1]:.2f})')
    task = navigator.goToPose(makePose(navigator, *goal), behavior_tree=behavior_tree)
    if task is None:
        navigator.error('NavigateToPose goal was rejected!')
        navigator.destroy_node()
        rclpy.shutdown()
        exit(1)

    i = 0
    while not navigator.isTaskComplete(task=task):
        i += 1
        feedback = navigator.getFeedback(task=task)
        if feedback and i % 20 == 0:
            navigator.info(f'Distance remaining: {feedback.distance_remaining:.2f} m, '
                           f'recoveries: {feedback.number_of_recoveries}')

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        navigator.info('Goal succeeded!')
    elif result == TaskResult.CANCELED:
        navigator.warn('Goal was canceled!')
    elif result == TaskResult.FAILED:
        code, msg = navigator.getTaskError()
        navigator.error(f'Goal failed! error code: {code}, error msg: {msg}')
    else:
        navigator.error('Goal has an invalid return status!')

    navigator.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
