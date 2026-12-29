# Copyright 2026 Navigation2 Contributors
# SPDX-License-Identifier: Apache-2.0
"""Round-trip Gazebo scans and commands through a ROS 2 SQLite bag, without a live robot."""

import csv
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from geometry_msgs.msg import TransformStamped, TwistStamped
import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.time import Time
from replay import load_adapter
import rosbag2_py as bag
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


TOPICS = {
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/pole_test/scan': 'sensor_msgs/msg/LaserScan',
    '/pole_test/cmd_vel_in': 'geometry_msgs/msg/TwistStamped',
    '/pole_test/reference': 'geometry_msgs/msg/TwistStamped',
}


def write(folder, uri):
    """Record the pass and crossing scenarios with distinct time intervals."""
    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=str(uri), storage_id='sqlite3'),
                bag.ConverterOptions('', ''))
    for index, (topic, typ) in enumerate(TOPICS.items()):
        kwargs = {'name': topic, 'type': typ, 'serialization_format': 'cdr'}
        try:
            metadata = bag.TopicMetadata(id=index+1, **kwargs)
        except TypeError:  # Humble has no topic ID in the Python constructor.
            metadata = bag.TopicMetadata(**kwargs)
        writer.create_topic(metadata)
    ranges = np.memmap(folder / 'scans.bin', dtype='float32', mode='r').reshape(-1, 1440)
    with (folder / 'trace.csv').open() as stream:
        for index, row in enumerate(csv.DictReader(stream)):
            case = row['scenario']
            if case not in ('pass', 'crossing'):
                continue
            offset = 1 if case == 'pass' else 50
            t = round((offset + float(row['time_s']))*1e9)
            stamp = Time(nanoseconds=t).to_msg()
            transforms = []
            for parent, child in [('map', 'odom'), ('odom', 'base_link')]:
                tf = TransformStamped()
                tf.header.stamp = stamp
                tf.header.frame_id = parent
                tf.child_frame_id = child
                tf.transform.rotation.w = 1.0
                if child == 'base_link':
                    tf.transform.translation.x = float(row['base_x'])
                    tf.transform.translation.y = float(row['base_y'])
                transforms.append(tf)
            writer.write('/tf', serialize_message(TFMessage(transforms=transforms)), t)
            scan = LaserScan()
            scan.header.frame_id = 'base_link'
            scan.header.stamp = stamp
            scan.angle_increment = float(2*np.pi/1440)
            scan.angle_max = 1439 * scan.angle_increment
            scan.range_min, scan.range_max, scan.scan_time = 0.05, 10.0, 0.04
            scan.ranges = ranges[index].tolist()
            writer.write('/pole_test/scan', serialize_message(scan), t)
            for topic, key in [('cmd_vel_in', 'requested_mps'), ('reference', 'output_mps')]:
                cmd = TwistStamped()
                cmd.header.stamp = stamp
                cmd.header.frame_id = 'base_link'
                cmd.twist.linear.x = float(row[key])
                writer.write('/pole_test/' + topic, serialize_message(cmd), t)
    del writer


def check(folder, uri):
    """Recompute the command from deserialized beams, TF and the input twist."""
    adapter = load_adapter(folder / 'replay.so')
    poles = np.array([[4., 0.72, 0.1], [7., -0.72, 0.1], [10., 0.72, 0.1]])
    if not adapter.configure(poles, len(poles)):
        raise ValueError('Bad pole configuration')
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(uri), storage_id='sqlite3'),
                bag.ConverterOptions('', ''))
    types = {topic: get_message(name) for topic, name in TOPICS.items()}
    results = []
    frame = {}
    while reader.has_next():
        topic, buf, t = reader.read_next()
        frame[topic] = deserialize_message(buf, types[topic])
        if len(frame) != len(TOPICS):
            continue
        trans = frame['/tf'].transforms[-1].transform.translation
        scan = frame['/pole_test/scan']
        request = frame['/pole_test/cmd_vel_in'].twist.linear.x
        expected = frame['/pole_test/reference'].twist.linear.x
        radii = np.asarray(scan.ranges, dtype=np.float64)
        valid = np.isfinite(radii)
        angle = np.flatnonzero(valid)*scan.angle_increment
        x, y = radii[valid]*np.cos(angle), radii[valid]*np.sin(angle)
        inside = ((x >= -0.4) & (x <= 1.5) & (np.abs(y) <= 0.8)).astype(np.float64)
        points = np.ascontiguousarray(np.c_[x, y, x+trans.x, y+trans.y])
        out = adapter.process(t, trans.x, trans.y, points, len(x), np.zeros(3), 3,
                              np.ones(len(x)), inside, np.empty(1), request)
        if not np.isclose(out, expected, atol=1e-5) or (expected == 0) != (out == 0):
            raise ValueError(f'Command mismatch at {t} ns, expected {expected}, got {out}')
        results.append(out)
        frame.clear()
    if frame or 0 not in results or not any(0 < v < 0.5 for v in results):
        raise ValueError('Incomplete positive control')
    print(f'ROS 2 bag round trip verified {len(results)} commands, including slowdown and stop')


if __name__ == '__main__':
    directory = Path(sys.argv[1]).resolve()
    with TemporaryDirectory() as tmp:
        output = Path(sys.argv[2]).resolve() if len(sys.argv) > 2 else Path(tmp) / 'poles'
        write(directory, output)
        check(directory, output)
