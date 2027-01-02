# AMCL
Adaptive Monte Carlo Localization (AMCL) is a probabilistic localization module which estimates the position and orientation (i.e. Pose) of a robot in a given known map using a 2D laser scanner. This is largely a refactored port from ROS 1 without any algorithmic changes.

See the [Configuration Guide Page](https://docs.nav2.org/configuration/packages/configuring-amcl.html) for more details about configurable settings and their meanings.

## Parameter note: `random_seed`

AMCL supports a `random_seed` parameter to control the particle filter RNG seeding.

- `random_seed >= 0`: seed the RNG with the provided value (repeatable runs).
- `random_seed < 0` (default): seed the RNG from time (preserves historical behavior).

## Parameter note: `map_origin_convention`

AMCL supports a `map_origin_convention` parameter to select which point of map cell (0, 0) the `origin` of the map refers to. It is read when the node is configured.

| Value | `origin` is | Use it for |
|---|---|---|
| `legacy` (default) | the center of cell (0, 0) | Maps made by `slam_toolbox`, and any setup that already works well. Preserves historical behavior. |
| `cell_corner` | the lower left corner of cell (0, 0), as defined in `nav_msgs/MapMetaData` | Maps whose cells start at `origin`, such as maps generated from a floor plan, CAD or a simulation world. |

Choosing the wrong value shifts the estimated pose by half a map cell in x and y, for example 2.5 cm with a resolution of 0.05 m. The map itself doesn't record which convention it was made with, so AMCL can't detect it. If you are unsure, keep `legacy`.

To check a map, compare the AMCL pose with a position you know, such as a docking station or a surveyed marker. An error that stays near half a cell in both x and y, in the map frame and wherever the robot is, suggests the other value.

This only changes how AMCL reads the map. `nav2_costmap_2d` always uses the corner of the cell.
