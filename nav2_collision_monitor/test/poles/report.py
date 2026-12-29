# Copyright 2026 Navigation2 Contributors
# SPDX-License-Identifier: Apache-2.0
"""Check each simulated command and render the headless test trace as standalone HTML."""
import csv
import json
from math import isclose
from pathlib import Path
import sys


def verify(rows):
    """Recalculate from recorded distances, independently of the C++ decision."""
    previous = None
    for row in rows:
        (t, x, _, raw, kept, moving, _, _, _, stop, distance, request,
         output, inner, outer, measured, recovery, _) = row
        target = request
        if 0 <= distance < outer:
            target *= 1 - 0.8 * min(1, (outer - distance) / (outer - inner))
        if kept >= 3:
            target = 0
        expected = target
        if previous is not None:
            pt, px, speed, velocity = previous
            expected = min(target, speed + 0.5 * (t - pt))
            # Independent semi-implicit integration at the world's 100 Hz physics rate.
            for _ in range(4):
                velocity += max(-0.01, min(0.005, speed - velocity))
                px += velocity * 0.01
            if not isclose(x, px, abs_tol=1e-7) or not isclose(measured, velocity, abs_tol=1e-7):
                raise ValueError(f'Incorrect vehicle dynamics at {t} s')
        limited = expected < target - 1e-7
        if (not 0 <= moving <= kept <= raw or stop != (kept >= 3) or limited != bool(recovery)
                or not isclose(expected, output, abs_tol=1e-7)):
            raise ValueError(f'Unexpected decision at {t} s, expected {expected}, got {row}')
        previous = t, x, output, measured
    if rows[-1][9] and abs(rows[-1][15]) > 1e-6:
        raise ValueError('Vehicle has not stopped')


trace = Path(sys.argv[1])
data = {}
with trace.open() as stream:
    rows = csv.reader(stream)
    next(rows)
    for name, *row in rows:
        data.setdefault(name, []).append(list(map(float, row)))
for scenario in data.values():
    verify(scenario)
print('Verified simulated commands and poses for', sum(map(len, data.values())), 'frames')

page = Path(__file__).with_name('trace.html.in').read_text()
trace.with_suffix('.html').write_text(page.replace('DATASET', json.dumps(data)))
