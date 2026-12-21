# Copyright 2026 Navigation2 Contributors
# SPDX-License-Identifier: Apache-2.0
"""Read-only, planar replay for bags with a base-aligned lidar and map -> odom -> base_link."""
import ctypes as ct
from pathlib import Path
import sqlite3
import sys

import cv2
from matplotlib.path import Path as Polygon
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial import cKDTree


def time_ns(m):
    t = m.header.stamp
    return t.sec * 10**9 + t.nanosec


def replay(folder, lib):
    bag = next(folder.glob('*.db3'))
    db = sqlite3.connect(bag.as_uri() + '?mode=ro', uri=True)

    def messages(topic):
        i, name = db.execute('SELECT id,type FROM topics WHERE name=?', (topic,)).fetchone()
        typ = get_message(name)
        query = 'SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp'
        for row in db.execute(query, (i,)):
            yield deserialize_message(row[0], typ)

    lidar = next(t for msg in messages('/tf_static') for t in msg.transforms
                 if t.child_frame_id == 'lidar')
    assert lidar.header.frame_id == 'base_link'
    assert lidar.transform.translation.x == lidar.transform.translation.y == 0
    assert abs(lidar.transform.rotation.w) == 1
    transforms = {('map', 'odom'): [], ('odom', 'base_link'): []}
    for msg in messages('/tf'):
        for t in msg.transforms:
            a, q = t.transform.translation, t.transform.rotation
            transforms[t.header.frame_id, t.child_frame_id].append(
                (time_ns(t), a.x, a.y, 2 * np.arctan2(q.z, q.w)))
    scans = sorted(messages('/scan_cart_filtered'), key=time_ns)
    times = np.array([time_ns(m) for m in scans])
    valid = np.ones(len(times), dtype=bool)

    def interpolate(rows):
        t, x, y, a = np.array(sorted(rows)).T
        index = np.clip(np.searchsorted(t, times), 1, len(t)-1)
        valid[:] &= (times >= t[0]) & (times <= t[-1]) & (t[index]-t[index-1] <= 250e6)
        xy = np.interp(times, t, x+1j*y)
        return xy, np.exp(1j*np.interp(times, t, np.unwrap(a)))

    mo, mr = interpolate(transforms['map', 'odom'])
    ob, br = interpolate(transforms['odom', 'base_link'])
    poses, rotations = mo + mr*ob, mr*br
    grid = next(messages('/map'))
    info = grid.info
    assert grid.header.frame_id == 'map' and abs(info.origin.orientation.w) == 1
    image = np.array(grid.data).reshape(info.height, -1)
    _, _, stats, centers = cv2.connectedComponentsWithStats((image >= 65).astype('uint8'))
    w, h, area = stats[:, 2:].T
    xy = (centers + 0.5)*info.resolution + [info.origin.position.x, info.origin.position.y]
    distance = cKDTree(np.c_[poses.real[valid], poses.imag[valid]]).query(xy)[0]
    # Compact, approximately round map islands close to the trajectory are hypotheses only.
    select = ((distance < 6.0) & (np.minimum(w, h) >= 3) & (np.maximum(w, h) <= 12)
              & (np.minimum(w, h) >= 0.65*np.maximum(w, h)) & (area >= 0.45*w*h))
    poles = np.ascontiguousarray(np.c_[xy, (w+h)*info.resolution/4][select])
    print(folder.name, len(scans), 'scans,', valid.sum(), 'with TF,', len(poles), 'candidates')
    if not len(poles):
        return
    if not lib.configure(poles, len(poles)):
        raise ValueError('Invalid candidate geometry')
    polygons = sorted(messages('/collision_polygons/stop'), key=time_ns)
    assert all(m.header.frame_id == 'base_link' for m in polygons)
    shapes = [Polygon([(p.x, p.y) for p in m.polygon.points])
              if len(m.polygon.points) >= 3 else None for m in polygons]
    indices = np.searchsorted([time_ns(m) for m in polygons], times, side='right') - 1
    scores = np.zeros((len(times), len(poles)))
    results = []
    for i, scan in enumerate(scans):
        if not valid[i]:
            lib.reset_history()
            continue
        assert scan.header.frame_id == 'lidar'
        r = np.asarray(scan.ranges)
        angles = scan.angle_min + np.arange(len(r))*scan.angle_increment
        ok = np.isfinite(r) & (r >= scan.range_min) & (r <= min(10., scan.range_max))
        local = r[ok]*np.exp(1j*angles[ok])
        fixed = poses[i] + rotations[i]*local
        points = np.ascontiguousarray(np.c_[local.real, local.imag, fixed.real, fixed.imag])
        keep = np.ones(len(points))
        shape = shapes[indices[i]] if indices[i] >= 0 else None
        inside = (shape.contains_points(points[:, :2]) if shape is not None
                  else np.zeros(len(points), dtype=bool))
        nearest = np.empty(1)
        ratio = lib.process(int(times[i]), poses[i].real, poses[i].imag, points, len(points),
                            scores[i], len(poles), keep, inside.astype(np.float64), nearest, 0.0)
        if shape is None:
            continue
        results.append(((times[i]-times[0])*1e-9, inside.sum(), keep[inside].sum(),
                        scores[i].max(), (keep == 0).sum(), nearest[0], ratio))
    rows = np.array(results).reshape(-1, 7)
    print('progressive slowdown frames', np.count_nonzero((rows[:, 6] > 0) & (rows[:, 6] < 1)))
    print('polygon frames, raw >=3, kept >=3, changed, confirmed candidates, excluded in zone',
          len(rows), sum(rows[:, 1] >= 3), sum(rows[:, 2] >= 3),
          sum((rows[:, 1] >= 3) & (rows[:, 2] < 3)), sum(scores.max(axis=0) >= 1),
          int(sum(rows[:, 1]-rows[:, 2])))
    np.savetxt(folder.name + '_candidates.csv',
               np.c_[poles, scores.max(axis=0), (scores >= 1).sum(axis=0)], delimiter=',',
               header='map_x,map_y,radius,max_score,confirmed_scans', fmt='%.5f')
    np.savetxt(folder.name + '_frames.csv', rows, delimiter=',', fmt='%.5f',
               header='seconds,raw_inside,kept_inside,max_score,excluded_all_ranges,'
                      'static_distance,speed_ratio')
    db.close()


def load_adapter(path):
    """Load the C++ implementation used by both replay checks."""
    adapter = ct.CDLL(str(path))
    array = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
    adapter.configure.argtypes = [array, ct.c_int]
    adapter.configure.restype = ct.c_bool
    adapter.process.argtypes = [ct.c_int64, ct.c_double, ct.c_double, array, ct.c_int,
                                array, ct.c_int, array, array, array, ct.c_double]
    adapter.process.restype = ct.c_double
    adapter.reset_history.argtypes = []
    adapter.reset_history.restype = None
    return adapter


if __name__ == '__main__':
    adapter = load_adapter(sys.argv[1])
    for path in sys.argv[2:]:
        replay(Path(path).resolve(), adapter)
