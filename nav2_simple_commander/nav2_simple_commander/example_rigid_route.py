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

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav2_simple_commander.utils import euler_to_quaternion
import rclpy

"""
Basic navigation demo to follow a route rigidly, one edge at a time.
"""


def makePose(navigator: BasicNavigator, x: float, y: float, yaw: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation = euler_to_quaternion(0.0, 0.0, yaw)
    return pose


def main() -> None:
    rclpy.init()

    node = rclpy.create_node('rigid_route_example')
    for name in ('start_pose', 'goal_pose'):
        for field in ('x', 'y', 'yaw'):
            node.declare_parameter(f'{name}.{field}', 0.0)
    node.declare_parameter('behavior_tree', '')
    start = [node.get_parameter(f'start_pose.{f}').value for f in ('x', 'y', 'yaw')]
    goal = [node.get_parameter(f'goal_pose.{f}').value for f in ('x', 'y', 'yaw')]
    behavior_tree = node.get_parameter('behavior_tree').value
    node.destroy_node()

    navigator = BasicNavigator()

    # Set our demo's initial pose
    navigator.setInitialPose(makePose(navigator, *start))
    navigator.waitUntilNav2Active()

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
