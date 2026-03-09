# TurtleBot3 A* Path Planning — COMP7003 Cognitive Robotics

A custom global path planner for TurtleBot3 Burger in ROS Noetic, implementing both Standard A* and Enhanced A* with turn penalty, travel time cost, and line-of-sight smoothing. Built and tested in a custom Gazebo maze environment with SLAM-generated maps.

---

## Demo

The robot navigates four sequential waypoints using either Standard A* or Enhanced A*. GridViz publishes node expansion in RViz (yellow = traversed, orange = frontier neighbours, throttled to every 20th node).

---

## Features

- **Standard A*** — shortest path on an 8-connected grid using Euclidean heuristic
- **Enhanced A*** — richer g-cost with three weighted terms:
  - Turn penalty (dot product, double penalty for turns > 135°)
  - Travel time cost (translational + rotational, conservative velocity values)
  - Line-of-sight post-processing smoothing (Bresenham's algorithm, lethal_cost = 150)
- **GridViz** — RViz visualisation of node expansion during planning
- **way_dispatcher.py** — separate ROS node for sequential waypoint delivery via action client
- **Custom Gazebo world** — rectangular maze with corridors, SLAM-mapped with Gmapping

---

## System Requirements

- Ubuntu 20.04
- ROS Noetic
- TurtleBot3 packages
- Gazebo 11

---

## Installation

```bash
# Create workspace
mkdir -p ~/assessment1_ws/src
cd ~/assessment1_ws/src

# Clone this repository
git clone https://github.com/YOUR_USERNAME/YOUR_REPO_NAME.git

# Install dependencies
cd ~/assessment1_ws
rosdep install --from-paths src --ignore-src -r -y

# Build
catkin_make

# Source
source devel/setup.bash
```

---

## Usage

Set TurtleBot3 model before launching:

```bash
export TURTLEBOT3_MODEL=burger
```

### Launch sequence — four terminals

**Terminal 1 — Gazebo world:**
```bash
roslaunch custom_gazebo_world custom_world.launch
```

**Terminal 2 — Navigation stack (map server, AMCL, move_base, RViz):**
```bash
roslaunch path_planning turtlebot3_custom_world.launch
```

**Terminal 3 — Path planning server:**
```bash
rosrun path_planning path_planning.py
```

**Terminal 4 — Waypoint dispatcher:**
```bash
rosrun path_planning way_dispatcher.py
```

### Switching between algorithms

In `path_planning.py`, edit the planning call inside `make_plan()`:

```python
# Enhanced A* (default)
plan = a_star_smoothed(start, goal, width, height, costmap, resolution, origin, grid_viz)

# Standard A*
plan = a_star(start, goal, width, height, costmap, resolution, origin, grid_viz)
```

Restart Terminal 3 after changing.

---

## SLAM (if redoing the map)

```bash
# Terminal 1
roslaunch custom_gazebo_world custom_world.launch

# Terminal 2
roslaunch custom_gazebo_world slam_gmapping.launch

# Terminal 3
roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch
```

Drive the robot through all corridors. Once the full map is visible in RViz:

```bash
rosrun map_server map_saver -f ~/assessment1_ws/src/custom_gazebo_world/maps/maze_world_map2
```

---

## Waypoints

All four segments use these hardcoded coordinates in `way_dispatcher.py`:

| Waypoint | X | Y |
|---|---|---|
| Start | -2.353 | 2.469 |
| WP2 | 0.879 | 0.541 |
| WP3 | -0.786 | 0.362 |
| WP4 | 0.045 | -1.462 |
| WP5 | 1.800 | -2.104 |

---

## Results

| Segment | Metric | Standard A* | Enhanced A* |
|---|---|---|---|
| Seg 1 | Path Cells | 96 | **84** |
| | Comp Time | 24.670 s | **18.509 s** |
| | Exec Time | 27.0 s | **23.8 s** |
| Seg 2 | Path Cells | **33** | 34 |
| | Comp Time | **3.043 s** | 4.109 s |
| | Exec Time | 15.2 s | **14.8 s** |
| Seg 3 | Path Cells | **37** | 38 |
| | Comp Time | **7.371 s** | 7.923 s |
| | Exec Time | **13.8 s** | 14.4 s |
| Seg 4 | Path Cells | 40 | 40 |
| | Comp Time | 7.952 s | 8.338 s |
| | Exec Time | 12.4 s | **12.0 s** |
| **Total** | **Path Cells** | **206** | **196 (−4.9%)** |

---

## Package Structure

```
assessment1_ws/
├── src/
│   ├── custom_gazebo_world/
│   │   ├── launch/
│   │   │   ├── custom_world.launch
│   │   │   └── slam_gmapping.launch
│   │   ├── worlds/
│   │   │   └── maze_world2.world
│   │   └── maps/
│   │       ├── maze_world_map2.pgm
│   │       └── maze_world_map2.yaml
│   └── path_planning/
│       ├── launch/
│       │   └── turtlebot3_custom_world.launch
│       ├── scripts/
│       │   ├── path_planning.py
│       │   └── way_dispatcher.py
│       └── rviz/
│           └── maze_world.rviz
```

---

## Algorithm Details

### Enhanced A* g-cost

```python
g = w_distance * distance_cost   # w = 1.0
  + w_turn    * turn_penalty      # w = 0.5
  + w_time    * travel_time       # w = 0.3
```

### Turn penalty
```python
dot = dx1*dx2 + dy1*dy2
turn_angle = acos(clamp(dot / (|v1| * |v2|), -1, 1))
if turn_angle > math.pi * 0.75:
    turn_penalty *= 2.0
```

### Travel time cost
```python
time_trans = distance_metres / 0.18   # vel_trans = 0.18 m/s
time_rot   = abs(turn_angle)  / 2.0   # vel_rot   = 2.0 rad/s
```

### Line-of-sight smoothing
Bresenham's algorithm checks each cell along a candidate shortcut against the costmap. Threshold: `lethal_cost = 150`.

---

## Key Design Decisions

**Why Gmapping for SLAM?**
Static indoor environment with rigid walls. Gmapping's Rao-Blackwellised particle filter works well with consistent laser returns. Hector SLAM ignores odometry and becomes unstable at varying speeds. RTAB-Map requires RGB-D cameras not available on TurtleBot3 Burger.

**Why conservative velocity values?**
DWA limits robot speed near obstacles. Using the TurtleBot3 maximum values (0.22 m/s, 2.84 rad/s) would underestimate real execution cost and bias the planner toward paths that look fast but are slower in practice.

**Why way_dispatcher.py?**
`make_plan()` is a service callback — it responds to move_base requesting a path but has no control over goal sequencing. Hardcoding waypoints inside it does not produce sequential navigation. `way_dispatcher.py` uses the action client to send one goal at a time and waits for completion before sending the next.

**Why inflate costmap to 0.6 m?**
Default 1.0 m inflation caused inflated zones around walls to overlap, blocking all navigation paths through the maze corridors.

---

## License

MIT License
