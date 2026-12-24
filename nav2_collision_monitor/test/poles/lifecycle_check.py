# Copyright 2026 Navigation2 Contributors
# SPDX-License-Identifier: Apache-2.0
"""Check the lifecycle and output of the installed monitor with the simulated pole bag."""

from collections import Counter
from contextlib import closing
import math
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import sys
from tempfile import NamedTemporaryFile
from time import monotonic, sleep

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.msg import CollisionMonitorState
import rclpy
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
import yaml


def read_frames(folder):
    """Read the four topics in the bag created by bag_check.py."""
    path, = folder.glob('*.db3')
    types = {'/tf': TFMessage, '/pole_test/scan': LaserScan,
             '/pole_test/cmd_vel_in': TwistStamped, '/pole_test/reference': TwistStamped}
    with closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True)) as db:
        query = ('SELECT name, data FROM messages JOIN topics ON messages.topic_id=topics.id '
                 'ORDER BY messages.timestamp, messages.id')
        frame = {}
        for topic, data in db.execute(query):
            if topic in frame:
                raise ValueError(f'Duplicate topic in frame: {topic}')
            frame[topic] = deserialize_message(data, types[topic])
            if len(frame) == len(types):
                yield tuple(frame[name] for name in types)
                frame.clear()
        if frame:
            raise ValueError('Incomplete final frame')


def verify(node, frames):
    """Drive the lifecycle through its services and check all published commands."""
    change = node.create_client(ChangeState, 'collision_monitor/change_state')
    state = node.create_client(GetState, 'collision_monitor/get_state')
    clock = node.create_publisher(Clock, 'pole_test/clock', 1)
    tf = node.create_publisher(TFMessage, 'pole_test/tf', 10)
    scans = node.create_publisher(LaserScan, 'pole_test/scan', 1)
    commands = node.create_publisher(TwistStamped, 'pole_test/cmd_vel_in', 1)
    outputs, actions = [], []
    sub = node.create_subscription(TwistStamped, 'pole_test/cmd_vel_out', outputs.append, 10)
    state_sub = node.create_subscription(
        CollisionMonitorState, 'pole_test/state', actions.append, 10)

    def wait(predicate, reason, timeout=5.0):
        end = monotonic() + timeout
        while not predicate():
            if monotonic() >= end:
                raise TimeoutError(reason)
            rclpy.spin_once(node, timeout_sec=.01)

    def call(client, request):
        if not client.wait_for_service(timeout_sec=8.0):
            raise TimeoutError(client.srv_name)
        result = client.call_async(request)
        wait(result.done, client.srv_name)
        return result.result()

    def transition(expected, event=None):
        if event is not None:
            request = ChangeState.Request(transition=Transition(id=event))
            if not call(change, request).success:
                raise RuntimeError(f'Transition {event} failed')
        current = call(state, GetState.Request()).current_state.label
        print('Lifecycle', current, flush=True)
        if current != expected:
            raise RuntimeError(f'Expected state {expected}, got {current}')

    def configure():
        transition('inactive', Transition.TRANSITION_CONFIGURE)
        wait(lambda: all(p.get_subscription_count() for p in (clock, tf, scans, commands))
             and sub.get_publisher_count() and state_sub.get_publisher_count(),
             'Waiting for topic discovery')

    def check_inactive():
        commands.publish(frames[0][2])
        end = monotonic() + 0.25
        while monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.01)
        if outputs:
            raise RuntimeError('Inactive monitor published a command')

    def send(transforms, scan, request):
        clock.publish(Clock(clock=scan.header.stamp))
        tf.publish(transforms)
        scans.publish(scan)
        # Give the separate TF and clock listeners time before the command callback.
        sleep(scan.scan_time / 2)
        commands.publish(request)
        wait(lambda: outputs, f'No command at {scan.header.stamp}', 2.)
        actual, = outputs
        outputs.clear()
        return actual

    transition('unconfigured')
    configure()
    check_inactive()
    transition('active', Transition.TRANSITION_ACTIVATE)
    worst = 0.
    counts = Counter()
    for i, (transforms, scan, request, expected) in enumerate(frames):
        actual = send(transforms, scan, request)
        stamp = scan.header.stamp
        out = actual.twist.linear.x
        ref = expected.twist.linear.x
        if (actual.header != expected.header or actual.header.stamp != stamp
                or actual.twist.angular != expected.twist.angular
                or actual.twist.linear.y != 0. or actual.twist.linear.z != 0.
                or not math.isclose(out, ref, abs_tol=1e-5)
                or (out == 0) != (ref == 0)):
            raise AssertionError(f'Scan {i} at {stamp}, expected {ref}, got {actual}')
        worst = max(worst, abs(out - ref))
        if out == 0:
            counts['stop'] += 1
        elif out < request.twist.linear.x:
            counts['slow'] += 1
        else:
            counts['clear'] += 1
    wait(lambda: len(actions) >= 8, 'Missing action transitions')
    check = [(a.polygon_name, a.action_type) for a in actions]
    print('Commands', dict(counts), 'worst error', worst, 'm/s')
    print('Actions', check)
    if counts != {'clear': 352, 'slow': 891, 'stop': 10}:
        raise AssertionError('Unexpected command counts')
    slow = ('Stop', CollisionMonitorState.SLOWDOWN)
    clear = ('', CollisionMonitorState.DO_NOTHING)
    stop = ('Stop', CollisionMonitorState.STOP)
    if check != [slow, clear] * 3 + [slow, stop]:
        raise AssertionError('Unexpected action sequence')

    # Advance only one scan period per restart, so max_gap cannot clear the history.
    # The last pole-only scan must cause a stop until a new distant acquisition.
    transforms, scan, request, _ = frames[-counts['stop'] - 1]
    now = Time.from_msg(frames[-1][1].header.stamp)
    for cleanup in (False, True):
        transition('inactive', Transition.TRANSITION_DEACTIVATE)
        check_inactive()
        if cleanup:
            transition('unconfigured', Transition.TRANSITION_CLEANUP)
            wait(lambda: not sub.get_publisher_count(), 'Output publisher survived cleanup')
            configure()
        actions.clear()
        transition('active', Transition.TRANSITION_ACTIVATE)
        now += Duration(seconds=scan.scan_time)
        for msg in [scan, request, *transforms.transforms]:
            msg.header.stamp = now.to_msg()
        result = send(transforms, scan, request)
        wait(lambda: actions, 'Missing action on reactivation')
        if (result.header != request.header or result.twist != TwistStamped().twist
                or (actions[-1].polygon_name, actions[-1].action_type) != stop):
            raise AssertionError('Expected a fresh stop on the unconfirmed pole')
        print('Stopped for the unconfirmed pole after', 'cleanup' if cleanup else 'reactivation')
    transition('inactive', Transition.TRANSITION_DEACTIVATE)
    transition('unconfigured', Transition.TRANSITION_CLEANUP)
    transition('finalized', Transition.TRANSITION_UNCONFIGURED_SHUTDOWN)


def main(bag, feature_file=None):
    """Launch with the example YAML and isolate all replay topics in a private namespace."""
    package = 'nav2_collision_monitor'
    exe = Path(get_package_prefix(package)) / 'lib' / package / 'collision_monitor'
    namespace = f'/pole_check_{os.getpid()}'
    config = yaml.safe_load(Path(__file__).with_name('pole_monitor.yaml').read_text())
    if feature_file is not None:
        features = config['collision_monitor']['ros__parameters']['scan']['static_features']
        features.pop('poles')
        features['file'] = str(Path(feature_file).resolve(strict=True))
    frames = list(read_frames(bag))
    if len(frames) != 1253:
        raise ValueError('Expected the pass and crossing bag from bag_check.py')
    with NamedTemporaryFile(mode='w', suffix='.yaml') as params:
        yaml.safe_dump({namespace: config}, params)
        params.flush()
        args = [str(exe), '--ros-args', '--params-file', params.name, '-p', 'use_sim_time:=true',
                '-r', f'__ns:={namespace}', '-r', '/tf:=pole_test/tf',
                '-r', '/tf_static:=pole_test/tf_static', '-r', '/clock:=pole_test/clock']
        rclpy.init()
        node = rclpy.create_node('pole_lifecycle_test', namespace=namespace)
        try:
            with subprocess.Popen(args) as process:
                try:
                    verify(node, frames)
                finally:
                    if process.poll() is None:
                        process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        raise
                if process.returncode != 0:
                    raise RuntimeError(f'Monitor exited with status {process.returncode}')
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    print('Lifecycle replay passed')


if __name__ == '__main__':
    main(Path(sys.argv[1]), *sys.argv[2:])
