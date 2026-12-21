# Mapped pole regression tests

These tests use Gazebo Classic 11 without a GUI. They run the C++ tracker, distance rule
and recovery limiter from Collision Monitor in a standalone harness. The harness supplies
the geometry and speed ranges shown in the ROS example. The [lifecycle replay](#lifecycle-replay)
feeds the resulting scans to the installed Collision Monitor using [pole_monitor.yaml](pole_monitor.yaml).

## Reproduce the simulation

From the repository root on Ubuntu 22.04 with Gazebo Classic 11, its development headers,
GCC with C++17 support and Python 3, run the following command.

```bash
nav2_collision_monitor/test/poles/run.sh
```

Set `GAZEBO_INSTALL_PREFIX` for a non-system installation. Set `POLE_TEST_PORT` to choose
a different loopback port. The server uses local geometry and needs no model downloads.
The script writes to `pole-results` by default. Set `OUTPUT_DIR` to change that directory.
Reruns replace the generated traces and executables.

- Open `trace.html` to inspect commands, measured speed, distance and confidence by scan.
- `trace.csv` contains one row per scan. A static distance of −1 means there was no
  confirmed return in the zone. The `recovery` column marks an acceleration-limited command.
- `scans.bin` contains 1,440 native float32 ranges per row, in scan order.
  Infinity marks a beam with no hit.
- `report.py` checks each command and independently integrates vehicle speed and position.
  A failed scenario or inconsistent trace returns a nonzero exit code.

## RViz replay

The [README animation](../../README.md#mapped-pole-simulation) shows the first pole in
three of the Gazebo runs. To replay them, run the simulation above, then open two
terminals with ROS 2 sourced. Run both commands from the repository root.

In the first terminal, open the RViz configuration.

```bash
rviz2 -d nav2_collision_monitor/test/poles/poles.rviz
```

In the second terminal, run the replay script with Python 3 and NumPy.

```bash
python3 nav2_collision_monitor/test/poles/rviz_demo.py pole-results
```

The script publishes only an occupancy grid on `/pole_test/markers_map` and a marker
array on `/pole_test/markers`. The grid shows the surveyed pole locations with a
costmap color scheme. It is independent of the collision calculation. The script reads
the commanded speed from the trace and checks the number of red returns against the
recorded stop count on every frame.

The clips start at 4.08 s, after the tracker has confirmed the pole. The RViz view
covers the first pass, the crossing and the closer approach. A one-second pause
separates the runs. The [MP4](../../doc/mapped_poles.mp4) includes all 524 scans in
these intervals. The GIF samples the same frames and includes each first stop.

## Model and expected outcomes

The sensor casts 1,440 horizontal rays at 25 Hz with a 10 m range. The stop zone extends
from −0.4 to 1.5 m along X and −0.8 to 0.8 m along Y. Three retained returns trigger
a zero command. The Gazebo ODE model applies longitudinal force to an 80 kg rigid body
at 100 Hz. Drive acceleration is limited to 0.5 m/s² and braking to 1.0 m/s².
This straight-line model omits tire slip, sensing and actuator delays, terrain and wheel dynamics.

The three 0.10 m radius poles have centers at (4, 0.72), (7, −0.72) and (10, 0.72) m.
The moving cylinder has radius 0.12 m. Confirmation requires acquisition at 3 m or farther,
2 s of observations, at least 10 distinct scans and a 2 cm surface tolerance.
At 0.5 m/s the inner and outer distances are 0.55 and 1.75 m.
At 0.8 m/s they are 0.70 and 1.90 m. The minimum moving fraction is 0.20.

| Scenario | Expected and observed behavior |
|---|---|
| Three marked poles | Slows to 0.123 m/s and recovers to 0.50 m/s after each pass. No stop. |
| Moving object beside pole | Commands zero at 5.84 s. All 19 moving points count. All 33 pole points are excluded from the stop count. |
| Load obscuring pole | Commands zero on all 54 load points. Pole confidence drops to zero. |
| Path 0.20 m closer to pole | Commands zero at 10.28 s with seven returns within 0.55 m. |
| Higher speed | Commands zero at 6.76 s with ten returns within 0.70 m. |
| Unmarked pole | Stops on 15 returns without progressive slowing. |
| Start near pole | The first scan triggers a stop without acquiring a track. |

In the crossing case the simulated chassis travels 0.059 m after the zero command and
reaches rest at 6.20 s. These are model results. They do not establish a stopping
distance for a physical robot.

## ROS 2 bag checks

With ROS 2 sourced, `rosbag2_py`, NumPy, SciPy, OpenCV and Matplotlib installed,
run a positive control using the simulated scans.

```bash
CHECK_BAG=1 nav2_collision_monitor/test/poles/run.sh
python3 nav2_collision_monitor/test/poles/bag_check.py pole-results pole-results/simulated_bag
```

The first command uses a temporary SQLite bag. The second saves a new bag at the specified
unused path. The check writes and reads TF, LaserScan and TwistStamped messages for
the pass and crossing cases. It recomputes each command from the deserialized data using
the C++ adapter and compares all 1,253 samples with the simulation. This test is offline.
The bag contains synthetic TF and test commands. Keep it isolated from live navigation.

Optional recorded-data analysis accepts absolute paths to folders containing one SQLite
bag file. The example adapter expects `/scan_cart_filtered` in a base-aligned `lidar` frame,
`/map`, `/tf_static`, planar `map → odom → base_link` transforms on `/tf` and
`/collision_polygons/stop` in `base_link`.

```bash
nav2_collision_monitor/test/poles/run.sh /absolute/path/to/recording
```

The adapter opens the database read-only. It interpolates transforms at scan time,
skips unbracketed timestamps and gaps over 0.25 s, and treats an empty polygon as inactive.
Compact occupied components near the path are **candidate** poles, which can include
unrelated structures. No candidate is written back to operational parameters. The adapter
reports the geometric speed fraction for a unit command, without recovery or measured
vehicle dynamics, because the recording format does not require a requested velocity.

## Package tests

From the root of a Nav2 development workspace, build Collision Monitor, the RViz
editor and the lifecycle manager used by the moving-obstacle launch test. That test needs
`ros2bag`, MCAP storage and Zstandard compression support. Set
`AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS` to include the checks ament skips with Cppcheck 2.x.

```bash
colcon build --packages-up-to nav2_collision_monitor nav2_rviz_plugins nav2_lifecycle_manager \
  --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 colcon test --packages-select \
  nav2_collision_monitor nav2_rviz_plugins \
  --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --verbose
```

## Lifecycle replay

Use the SQLite bag saved by [bag_check.py](#ros-2-bag-checks) and the installed
monitor from the [package build](#package-tests). The bag can be copied between
workspaces. The replay needs ROS 2 Python bindings and PyYAML. Gazebo and RViz can
stay closed. From the repository root, with the install space sourced, run

```bash
python3 nav2_collision_monitor/test/poles/lifecycle_check.py pole-results/simulated_bag
```

To repeat the check through the file loader, pass the example survey as the second
argument. You can also use a file saved by the [RViz editor](../../README.md#mark-features-in-rviz)
with the same pole coordinates, radii and frame. The script replaces the inline poles
in the test configuration before starting the node.

```bash
python3 nav2_collision_monitor/test/poles/lifecycle_check.py pole-results/simulated_bag \
  nav2_collision_monitor/test/poles/static_features.yaml
```

The script starts the installed executable in a private ROS namespace, remaps TF and
the simulation clock, and calls the lifecycle services. It checks that the inactive node
publishes no commands. While active, it compares every stamped output with the bag
reference to within 0.00001 m/s. The pass and crossing contain 352 commands at the
requested speed, 891 reduced commands and 10 stops. The crossing must change the
action from `SLOWDOWN` to `STOP` on the same polygon.

The script then replays the last pole-only scan once after reactivation and again
after cleanup and reconfiguration. Only 40 ms of simulation time pass at each restart,
less than the 250 ms tracking gap. Both scans must trigger a stop. The script checks
the final `finalized` state before terminating the process.
