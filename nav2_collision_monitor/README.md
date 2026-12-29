# Nav2 Collision Monitor

## Collision Monitor

The Collision Monitor is a node providing an additional level of robot safety.
It performs several collision avoidance related tasks using incoming data from the sensors, bypassing the costmap and trajectory planners, to monitor for and prevent potential collisions at the emergency-stop level.

This is analogous to safety sensor and hardware features; take in laser scans from a real-time certified safety scanner, detect if there is to be an imminent collision in a configurable bounding box, and either emergency-stop the certified robot controller or slow the robot to avoid such collision.
However, this node is done at the CPU level with any form of sensor.
As such, this does not provide hard real-time safety certifications, but uses the same types of techniques with the same types of data for users that do not have safety-rated laser sensors, safety-rated controllers, or wish to use any type of data input (e.g. pointclouds from depth or stereo or range sensors).

This is a useful and integral part of large heavy industrial robots, or robots moving with high velocities, around people or other dynamic agents (e.g. other robots) as a safety mechanism for high-response emergency stopping.
The costmaps / trajectory planners will handle most situations, but this is to handle obstacles that virtually appear out of no where (from the robot's perspective) or approach the robot at such high speed it needs to immediately stop to prevent collision.

![polygons.png](doc/polygons.png)

Demonstration of Collision Monitor abilities presented at 6th ROS Developers Day 2023, could be found below:

[![cm-ros-devday.png](doc/cm_ros_devday.png)](https://www.youtube.com/watch?v=bWliK0PC5Ms)

### Features

The Collision Monitor uses polygons relative the robot's base frame origin to define "zones".
Data that fall into these zones trigger an operation depending on the model being used.
A given instance of the Collision Monitor can have many zones with different models at the same time.
When multiple zones trigger at once, the most aggressive one is used (e.g. stop > slow 50% > slow 10%).

The following models of safety behaviors are employed by Collision Monitor:

* **Stop model**: Define a zone and a point threshold. If more that `N` obstacle points appear inside this area, stop the robot until the obstacles will disappear.
* **Slowdown model**: Define a zone around the robot and slow the maximum speed for a `%S` percent, if more than `N` points will appear inside the area.
* **Approach model**: Using the current robot speed, estimate the time to collision to sensor data. If the time is less than `M` seconds (0.5, 2, 5, etc...), the robot will slow such that it is now at least `M` seconds to collision. The effect here would be to keep the robot always `M` seconds from any collision.

The zones around the robot can take the following shapes:

* Arbitrary user-defined polygon relative to the robot base frame, which can be static in a configuration file or dynamically changing via a topic interface.
* Robot footprint polygon, which is used in the approach behavior model only. Will use the static user-defined polygon or the footprint topic to allow it to be dynamically adjusted over time.
* Circle: is made for the best performance and could be used in the cases where the zone or robot footprint could be approximated by round shape.
* VelocityPolygon: allow switching of polygons based on the command velocity. When the velocity is covered by multiple sub polygons, the first sub polygon in the `velocity_polygons` list will be used. This is useful for robots to set different safety zones based on their velocity (e.g. a robot that has a larger safety zone when moving at 1.0 m/s than when moving at 0.5 m/s).


The data may be obtained from different data sources:

* Laser scanners (`sensor_msgs::msg::LaserScan` messages)
* PointClouds (`sensor_msgs::msg::PointCloud2` messages)
* IR/Sonars (`sensor_msgs::msg::Range` messages)
* Costmap (`nav2_msgs::msg::Costmap` messages)

> **⚠️ when using CostmapSource**
> Collision Monitor normally **bypasses the costmap** to minimize reaction latency using fresh sensor data.
> Use at your own caution or when using external costmap sources from derived sources.


#### Exclusion Zones

Any data source can optionally define one or more **exclusion zones**. An exclusion zone is a region that **removes (masks out) that source's points which fall inside it**, before the action/detection polygons are evaluated. Unlike the polygons above, an exclusion zone does **not** trigger a behavior. It is a per-source pre-filter, and works for both the Collision Monitor and the Collision Detector.

A typical use case is ignoring known structure the robot deliberately approaches, such as a charging dock or a conveyor: the returns from that structure would otherwise trip the stop/slowdown zones.
Another common use case is self-filtering: masking out returns from parts of the robot itself (e.g. arms, mast, bumpers, or trailers) that fall within a sensor's field of view, which would otherwise be mistaken for obstacles. Anchoring the zone to the relevant robot frame keeps the mask aligned with that structure as it moves.

A zone can be a polygon or a circle anchored to an arbitrary `frame_id` (e.g. `dock_link`), so it tracks that frame as the robot moves, with an optional height band for 3D sources. Two safety-relevant behaviors are worth noting: the filter is **fail-safe** (if the zone transform is unavailable, no points are removed, so protection is never silently lost), and each zone **inherits its source's `base_shift_correction` policy** so the mask and the points are always transformed under the same assumptions.


#### Slow down near mapped features

A laser scan can contain returns from a known pole and a passing obstacle in the
same stop polygon. With [mapped features](#configure-the-scan-source-and-stop-polygon)
enabled, the monitor can slow down for the pole and still stop for the other obstacle.
See the [RViz example](#mapped-pole-simulation) or [mark features on your map](#mark-features-in-rviz).

### Design

The Collision Monitor is designed to operate below Nav2 as an independent safety node.
This acts as a filter on the `cmd_vel` topic coming out of the Controller Server. If no such zone is triggered, then the Controller's `cmd_vel` is used. Else, it is scaled or set to stop as appropriate.

The following diagram is showing the high-level design of Collision Monitor module. All shapes (`Polygon`, `Circle` and `VelocityPolygon`) are derived from base `Polygon` class, so without loss of generality we can call them as polygons. Subscribed footprint is also having the same properties as other polygons, but it is being obtained a footprint topic for the Approach Model.
![HLD.png](doc/HLD.png)

`VelocityPolygon` switches between configured sub-polygons as the requested velocity changes.

![Velocity polygon changing shape as the robot moves](doc/dexory_velocity_polygon.gif)

#### Mapped feature tracking

[`Scan`](src/scan.cpp) transforms lidar returns into the configured fixed frame at the
scan timestamp. [`PoleTracker`](include/nav2_collision_monitor/pole_tracker.hpp) matches
the visible surface of a surveyed pole. [`StaticFeatures`](include/nav2_collision_monitor/static_features.hpp)
tracks individual patches along surveyed line segments. Each match sets
`Point::confirmed_static` once it has enough observations.

![Mapped feature tracking in Collision Monitor](doc/mapped_features.svg)

[`Polygon::isTriggered`](src/polygon.cpp) counts unconfirmed points and confirmed points
within `static_keep_distance`. A confirmed point farther away can still slow the robot.
One confirmed return inside a stop polygon is enough to slow down. The nearest
such return determines the speed ratio. Distance is measured in the XY plane
from the base frame origin to the lidar return.

[`VelocityPolygon`](src/velocity_polygon.cpp) selects the shape and its distance limits
from the incoming velocity. Each range inherits the parent settings. Setting
`static_keep_distance` to zero in a range restores the normal point count and disables
inherited slowdown for that range.

#### Mapped pole simulation

In the first pass the robot slows from 0.50 to 0.12 m/s beside the pole. In the second,
the orange cylinder enters the same polygon. Its 19 returns trigger a stop while the
33 pole returns stay outside the dashed 0.55 m limit. In the last pass the robot travels
0.20 m closer to the pole and stops for the pole itself.

[![RViz replay of a pole pass, a crossing obstacle and a close approach](doc/mapped_poles.gif)](doc/mapped_poles.mp4)

The rectangle is green at the requested speed, yellow during slowdown and red at a stop.
The speed under the robot is the commanded velocity. The colored grid around the pole
is for visualization only.

[Watch the MP4](doc/mapped_poles.mp4), [replay the Gazebo scans in RViz](test/poles/README.md#rviz-replay)
or [check the same pass and crossing with the lifecycle node](test/poles/README.md#lifecycle-replay).

### Configuration

Detailed configuration parameters, their description and how to setup a Collision Monitor could be found at its [Configuration Guide](https://docs.nav2.org/configuration/packages/configuring-collision-monitor.html) and [Using Collision Monitor tutorial](https://docs.nav2.org/tutorials/docs/using_collision_monitor.html) pages.


For `stop`, `slowdown`, and `limit` polygons, temporal debounce can be tuned with:
- `trigger_consecutive_points`: number of consecutive cycles required to trigger.
- `release_consecutive_points`: number of consecutive cycles required to release.

A value of `1/1` behaves like the historical behavior (single-cycle trigger/release). In practice, values larger than `1` are recommended to reduce sensor noise flicker while keeping response times reasonable.

#### Mark features in RViz

[Build and source both packages](test/poles/README.md#package-tests). With the map server
publishing `map`, open the [editor configuration](../nav2_rviz_plugins/rviz/static_features.rviz).

```bash
rviz2 -d "$(ros2 pkg prefix --share nav2_rviz_plugins)/rviz/static_features.rviz"
```

![Three surveyed poles and a wall in the RViz Static Features panel](doc/static_feature_editor.png)

1. Check the RViz fixed frame and the map. Select **Pole**, set the radius in meters
   and click each center. The panel draws the poles in orange.
2. Select **Wall** and click two endpoints for each line. A completed wall appears
   in cyan. Switch to **View only** to cancel an unfinished line.
3. Double-click a row to correct the coordinates or radius using surveyed measurements.
   Use **Remove selected** to delete a feature. A pole's radius must exceed the scan
   source's matching tolerance.
4. Choose **Save as…** and save `static_features.yaml` alongside the map.
   **Open…** reloads the survey for editing. The panel leaves the map image and
   map server YAML unchanged.

For an existing RViz layout, add the **nav2_rviz_plugins/Static Features** panel.
Use the **Publish Point** tool on `clicked_point` with **Single click** off and a
**MarkerArray** display on `static_feature_preview` with transient local durability.

The panel saves a separate [survey file](test/poles/static_features.yaml) in the
RViz fixed frame. Only the features you mark can be confirmed. The monitor does
not infer poles or walls from occupied map cells.

#### Configure the scan source and stop polygon

By default, all returns count as usual. To change that behavior, give a laser
scan source a survey and set a positive `static_keep_distance` on the polygon.
Set `static_slowdown_distance` on a stop polygon to reduce speed progressively.

This example uses the simulation's topics and a fixed rectangle. Replace the file
path with the absolute path to your survey.

```yaml
collision_monitor:
  ros__parameters:
    base_frame_id: base_link
    odom_frame_id: odom
    cmd_vel_in_topic: pole_test/cmd_vel_in
    cmd_vel_out_topic: pole_test/cmd_vel_out
    state_topic: pole_test/state
    observation_sources: ["scan"]
    scan:
      type: scan
      topic: pole_test/scan
      static_features:
        frame_id: map
        file: /absolute/path/to/static_features.yaml
        tolerance: 0.02
        confirmation_time: 2.0
        max_gap: 0.25
        pole_acquire_distance: 3.0
        pole_min_scans: 10
    polygons: ["Stop"]
    Stop:
      type: polygon
      points: "[[-0.4, -0.8], [1.5, -0.8], [1.5, 0.8], [-0.4, 0.8]]"
      action_type: stop
      min_points: 3
      static_keep_distance: 0.55
      static_slowdown_distance: 1.75
      static_min_speed_ratio: 0.20
```

For inline coordinates, replace `file` under `scan.static_features` with one or
both of these arrays. The coordinates below are for the simulation.

```yaml
poles: [4.0, 0.72, 0.10, 7.0, -0.72, 0.10]  # x, y, radius per pole
segments: [3.0, 2.0, 11.0, 2.0]            # x1, y1, x2, y2 per segment
```

The monitor reads the survey during configuration. After editing the file, restart
the node or deactivate, clean up, configure and activate it. Unreadable files,
invalid geometry, a frame mismatch or mixing a file with inline coordinates fail
configuration. Check the survey when switching maps, even if both use the frame
name `map`.

In the [velocity polygon example](test/poles/pole_monitor.yaml), a straight
0.60 m/s request selects `forward` and keeps points within 0.55 m. At 0.80 m/s,
`fast` increases this distance to 0.70 m and begins slowing at 1.90 m if a
confirmed return is inside the polygon. The first matching range wins at shared
boundaries. The `fallback` range counts every point.

For a pole, confirmation requires both the elapsed time and the minimum number of
distinct scans. Reusing a scan for another command adds no evidence. A missed
observation clears the affected track. Missing fixed-frame TF, stale scans,
time reversal, disabling the scan source, toggling the monitor or deactivating
the node clear tracking history. A pole first seen closer than
`pole_acquire_distance` counts normally until tracking can start from farther away.

Settings are read at configuration. All distance parameters use meters.

| Scope | Parameter | Default | Meaning |
|---|---|---|---|
| Scan source | `static_features.frame_id` | `map` | Fixed frame for all marked features on this source. |
| Scan source | `static_features.file` | empty | Path to a survey YAML containing `frame_id` and at least one pole or segment. |
| Scan source | `static_features.poles` | empty | Flat array of center X, center Y and radius triples. Radius must exceed tolerance. |
| Scan source | `static_features.segments` | empty | Flat array of endpoint groups. Tracking is off when the file path and both arrays are empty. |
| Scan source | `static_features.tolerance` | 0.02 | Radial error for poles. For lines, perpendicular error, patch length and maximum displacement from the first return. |
| Scan source | `static_features.confirmation_time` | 2.0 s | Required span of matching processed scans. |
| Scan source | `static_features.max_gap` | 0.25 s | Maximum age and gap between processed scan timestamps for matching. |
| Scan source | `static_features.pole_acquire_distance` | 3.0 | Minimum sensor-to-center distance to start tracking a pole. |
| Scan source | `static_features.pole_min_scans` | 10 | Required consecutive distinct scans for a pole, at least two. |
| Polygon | `static_keep_distance` | 0.0 | Zero counts all returns. A positive value excludes confirmed returns beyond this distance from the normal trigger count. Must be zero for `approach`. |
| Stop polygon | `static_slowdown_distance` | 0.0 | Zero disables progressive slowing. A positive value must exceed a positive `static_keep_distance`. |
| Stop polygon | `static_min_speed_ratio` | 0.20 | Minimum moving fraction of the command during progressive slowing, strictly between 0 and 1. |
| Monitor | `static_recovery_acceleration` | 0.5 m/s² | Positive bound on increases in linear speed after a static slowdown. |
| Monitor | `static_recovery_angular_acceleration` | 1.0 rad/s² | Positive bound on increases in angular speed during recovery. |

For a 0.50 m/s command, the example above scales speed linearly with the nearest
confirmed return inside the polygon. These values assume no other limit is active.

| Distance to return | Speed command | Counts toward the stop threshold |
|---|---|---|
| 1.15 m | 0.30 m/s | No |
| 0.70 m | 0.15 m/s | No |
| 0.55 m or closer | 0.10 m/s with fewer than three counted points | Yes |
| Any distance with three counted points in the polygon | 0 m/s | Stop triggered |

An unconfirmed return always counts, even beside a confirmed pole. A triggered
or held stop takes priority over slowdown.

After a static slowdown, [`StaticRecovery`](include/nav2_collision_monitor/static_slowdown.hpp)
limits increases in linear and angular speed across velocity ranges. It scales the
command components together and caps elapsed time at 0.1 s per update. A lower
command or stop takes effect immediately. Disabling or deactivating the monitor
resets recovery.

A new surface within the matching tolerance can look like the mapped feature.
Localization error and motion during a scan can also affect matching. Allow for
the footprint and braking distance when choosing limits. Keep a separate unfiltered
stop zone. Source exclusion zones remove points before the polygon checks.

### Metrics

Designed to be used in wide variety of robots (incl. moving fast) and have a high level of reliability, Collision Monitor node should operate at fast rates.
Typical one frame processing time is ~4-5ms for laser scanner (with 360 points) and ~4-20ms for PointClouds (having 24K points).
The table below represents the details of operating times for different behavior models and shapes:

| | Stop/Slowdown/Limit model, Polygon area | Stop/Slowdown/Limit model, Circle area | Approach model, Polygon footprint | Approach model, Circle footprint |
|-|-----------------------------------|----------------------------------|-----------------------------------|----------------------------------|
| LaserScan (360 points) processing time, ms  | 4.45 | 4.45 | 4.93  | 4.86  |
| PointCloud (24K points) processing time, ms | 4.94 | 4.06 | 20.67 | 10.87 |

The following notes could be made:

 * Due to sheer speed, circle shapes are preferred for the approach behavior models if you can approximately model your robot as circular.
 * More points mean lower performance. Pointclouds could be culled or filtered before the Collision Monitor to improve performance.


## Collision Detector

In some cases, the user may want to be informed about the detected obstacles without affecting the robot's velocity and instead take a different action within an external node. For example, the user may want to blink LEDs or sound an alarm when the robot is close to an obstacle. Another use case could be to detect data points in particular regions (e.g extremely close to the sensor) and warn of malfunctioning sensors. For this purpose, the Collision Detector node was introduced.

It works similarly to the Collision Monitor, but does not affect the robot's velocity. It will only inform that data from the configured sources has been detected within the configured polygons via message to the `collision_detector_state` topic.

### Features

Similarly to the Collision Monitor, the Collision Detector uses polygons relative the robot's base frame origin to define "zones".
However, unlike the Collision Monitor that uses different behavior models, the Collision Detector does not use any of them and therefore the `action_type` should always be set to `none`. If set to anything else, it will implicitly be set to `none` and yield a warning.

The zones around the robot and the data sources are the same as for the Collision Monitor, with the exception of the footprint polygon, which is not supported by the Collision Detector.

### Configuration

Detailed configuration parameters, their description and how to setup a Collision Detector could be found at its [Configuration Guide](https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-detector-node.html).

The `CollisionMonitor` node makes use of a [nav2_util::TwistSubscriber](../nav2_util/README.md#twist-publisher-and-twist-subscriber-for-commanded-velocities).
