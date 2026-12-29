# Copyright 2026 Navigation2 Contributors
# SPDX-License-Identifier: Apache-2.0
"""Display Gazebo pole test results on isolated RViz topics."""

import csv
from pathlib import Path
import sys
from time import monotonic, sleep

from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


def pole_map():
    """Add a costmap-style background for orientation only."""
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = 0.025
    msg.info.width, msg.info.height = 480, 240
    msg.info.origin.position.y = -3.
    msg.info.origin.orientation.w = 1.
    y, x = np.indices((240, 480))
    cost = np.zeros_like(x)
    for cx, cy in ((4., .72), (7., -.72), (10., .72)):
        r = np.hypot((x+.5)*.025-cx, (y+.5)*.025-3-cy) - .1
        cost[r <= .6] = np.clip(98*np.exp(-4*(r[r <= .6]-.24)), 1, 99)
        cost[r <= 0.] = 100
    msg.data = cost.ravel().tolist()
    return msg


def scene(row, ranges):
    """Draw the measured pose, velocity, active rectangle and lidar returns in map."""
    x, y = float(row['base_x']), float(row['base_y'])
    speed = float(row['output_mps'])
    result = MarkerArray()
    green, amber, red = (0.1, 1., 0.35), (1., .87, .07), (1., .12, .08)
    color = red if int(row['stop']) else amber if speed < float(row['requested_mps']) else green

    def marker(kind, size, rgb, pos=(x, y, .3), alpha=1.):
        m = Marker(type=kind, id=len(result.markers), ns='pole_test')
        m.header.frame_id = 'map'
        m.pose.position = Point(x=pos[0], y=pos[1], z=pos[2])
        m.pose.orientation.w = 1.
        m.scale.x, m.scale.y, m.scale.z = size
        m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=alpha)
        result.markers.append(m)
        return m

    zone = marker(Marker.LINE_STRIP, (.018, .01, .01), color)
    zone.points = [Point(x=a, y=b) for a, b in
                   [(-.4, -.8), (1.5, -.8), (1.5, .8), (-.4, .8), (-.4, -.8)]]
    arc = marker(Marker.LINE_LIST, (.01, .01, .01), (1., 1., 1.), (x, y, .23), .8)
    radius = float(row['keep_distance'])
    for a in np.arange(-2.3, 2.3, .16):
        for t in (a, a+.09):
            arc.points.append(Point(x=radius*np.cos(t), y=radius*np.sin(t)))
    marker(Marker.CUBE, (.62, .46, .14), (.55, .66, .75), (x, y, .08), .88)
    for side in (-1, 1):
        marker(Marker.CUBE, (.27, .075, .10), (.15, .15, .15), (x, y+side*.215, .18))
    arrow = marker(Marker.ARROW, (.07, .22, .19), (1., 1., 1.))
    arrow.points = [Point(x=-.2), Point(x=.25)]
    label = marker(Marker.TEXT_VIEW_FACING, (.1, .1, .155), (1., 1., 1.), (x, y-.365, .5))
    label.text = f'{speed:.2f} m/s'
    cy = float(row['crossing_y'])
    marker(Marker.CYLINDER, (.24, .24, .2), (1., .38, .04), (3.7, cy, .2))
    rays = marker(Marker.POINTS, (.034, .034, .034), (1., 1., 1.), (x, y, .6))
    valid = np.isfinite(ranges)
    theta = np.flatnonzero(valid) * (2*np.pi/len(ranges))
    r = ranges[valid]
    # In these clips the pole is already confirmed. Use the Gazebo cylinder position
    # only to color returns, then check their count against the recorded C++ decision.
    for dx, dy in zip(r*np.cos(theta), r*np.sin(theta)):
        rays.points.append(Point(x=dx, y=dy))
        hit = abs(dy) <= .8 and -.4 <= dx <= 1.5 and (
            np.hypot(dx, dy) <= radius or
            np.hypot(x+dx-3.7, y+dy-cy) < .13)
        rays.colors.append(ColorRGBA(r=1., g=0. if hit else 1., b=0. if hit else 1., a=1.))
    if sum(c.g == 0. for c in rays.colors) != int(row['kept']):
        raise ValueError(f"Point count mismatch in {row['scenario']} at {row['time_s']} s")
    return result


def frames(folder):
    """Keep the first pole in view for each of the three approaches."""
    scans = np.memmap(folder / 'scans.bin', mode='r', dtype='float32').reshape(-1, 1440)
    with (folder / 'trace.csv').open() as stream:
        for i, row in enumerate(csv.DictReader(stream)):
            if row['scenario'] not in ('pass', 'crossing', 'close'):
                continue
            if 4.08 <= float(row['time_s']) <= 16.48:
                yield row, scene(row, scans[i])


def main(folder):
    """Play prerecorded observations and decisions without publishing robot commands."""
    rclpy.init()
    node = rclpy.create_node('pole_test_display')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    grid = node.create_publisher(OccupancyGrid, '/pole_test/markers_map', qos)
    markers = node.create_publisher(MarkerArray, '/pole_test/markers', 1)
    grid.publish(pole_map())
    print('Waiting for the MarkerArray display in poles.rviz')
    while rclpy.ok() and not markers.get_subscription_count():
        rclpy.spin_once(node, timeout_sec=.1)
    previous = None
    start = monotonic()
    for row, msg in frames(folder):
        if not rclpy.ok():
            break
        stamp = float(row['time_s'])
        if previous != row['scenario']:
            start = monotonic() - stamp + (1.0 if previous else 0.0)
            previous = row['scenario']
        sleep(max(0., start + stamp - monotonic()))
        markers.publish(msg)
    sleep(1.)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main(Path(sys.argv[1]))
