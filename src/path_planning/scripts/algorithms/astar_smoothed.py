#!/usr/bin/env python3


"""
A* Path Planning Algorithms for TurtleBot3 Burger Navigation
=============================================================
This module contains two A* implementations:

1. a_star()          ? Standard A* using Euclidean heuristic (benchmark)
2. a_star_smoothed() ? Enhanced A* with:
     (a) Turn-angle penalty in the cost function
     (b) Travel-time cost (translational + rotational)
     (c) Line-of-sight post-processing smoothing

"""
import heapq
import math
from .neighbors import find_neighbors
import rospy


# ============================================================
#  SHARED UTILITY FUNCTIONS
# ============================================================

def index_to_xy(index, width):
    """Convert a 1D grid index to (x, y) grid coordinates."""
    x = index % width
    y = index // width
    return x, y


def xy_to_index(x, y, width):
    """Convert (x, y) grid coordinates to a 1D grid index."""
    return y * width + x


def euclidean_distance(idx1, idx2, width):
    """Compute Euclidean distance between two grid indices (in grid cells)."""
    x1, y1 = index_to_xy(idx1, width)
    x2, y2 = index_to_xy(idx2, width)
    return math.sqrt((x1 - x2)**2 + (y1 - y2)**2)


def compute_turn_angle(dx1, dy1, dx2, dy2):
    """
    Compute the turning angle (in radians) between two direction vectors.

    Parameters:
        dx1, dy1 ? direction from previous node to current node
        dx2, dy2 ? direction from current node to candidate neighbour

    Returns:
        Angle in [0, pi]:
          0   = straight ahead (no turn)
          pi  = full reversal  (backtracking)
    """
    dot = dx1 * dx2 + dy1 * dy2
    mag1 = math.sqrt(dx1**2 + dy1**2)
    mag2 = math.sqrt(dx2**2 + dy2**2)
    if mag1 == 0 or mag2 == 0:
        return 0.0
    cos_angle = dot / (mag1 * mag2)
    # Clamp to [-1, 1] for numerical safety
    cos_angle = max(-1.0, min(1.0, cos_angle))
    return math.acos(cos_angle)


# ============================================================
#  STANDARD A* (for benchmarking ? no smoothing)
# ============================================================

def a_star(start, goal, width, height, costmap, resolution, origin, grid_visualisation):
    """
    Traditional A* path planner (no smoothing).

    Uses Euclidean distance as the heuristic. The step cost comes from
    neighbors.py and includes the grid distance plus the costmap cell cost.

    Returns:
        A list of grid indices representing the path from start to goal,
        or an empty list if no path is found.
    """
    open_set = []
    heapq.heappush(open_set, (0, start))

    came_from = {}
    g_cost = {start: 0}
    visited = set()

    orthogonal_step_cost = 1.0

    while open_set and not rospy.is_shutdown():

        _, current = heapq.heappop(open_set)

        if current in visited:
            continue
        visited.add(current)

        # Visualise expanded node (throttled for performance)
        if len(visited) % 20 == 0:
            grid_visualisation.set_color(current, "pale yellow")

        # Goal reached
        if current == goal:
            rospy.loginfo("Standard A*: goal reached. Nodes expanded: %d",
                          len(visited))
            return _reconstruct_and_visualise(came_from, start, goal,
                                              grid_visualisation)

        neighbors = find_neighbors(current, width, height, costmap,
                                   orthogonal_step_cost)

        for neighbor, step_cost in neighbors:
            if neighbor in visited:
                continue

            tentative_g = g_cost[current] + step_cost

            if neighbor not in g_cost or tentative_g < g_cost[neighbor]:
                came_from[neighbor] = current
                g_cost[neighbor] = tentative_g

                h = euclidean_distance(neighbor, goal, width)
                f = tentative_g + h
                heapq.heappush(open_set, (f, neighbor))

                # Visualise frontier neighbour (throttled)
                if len(visited) % 20 == 0:
                    grid_visualisation.set_color(neighbor, "orange")

    rospy.logwarn("Standard A*: no path found!")
    return []


def _reconstruct_and_visualise(came_from, start, goal, grid_visualisation):
    """Backtrack from goal to start, colour the path lime green."""
    path = []
    current = goal
    while current != start:
        path.append(current)
        current = came_from.get(current)
        if current is None:
            return []
    path.append(start)
    path.reverse()

    for idx in path:
        grid_visualisation.set_color(idx, "lime_green")
    return path


# ============================================================
#  ENHANCED A* WITH PATH SMOOTHING
# ============================================================

def a_star_smoothed(start, goal, width, height, costmap, resolution, origin,
                    grid_visualisation):
    """
    Enhanced A* path planner with multi-objective cost optimisation and
    line-of-sight post-processing smoothing.

    Multi-objective cost components (integrated into the g-cost):
      1. Distance cost  ? base step cost from neighbors.py (grid distance +
                          costmap cell cost)
      2. Turn penalty   ? angle between prev->current->neighbour direction
                          vectors, in radians.  Near-reversals (>135 deg)
                          receive double penalty to discourage backtracking.
      3. Travel time    ? translational time  = distance_m / vel_trans
                          rotational time     = |turn_angle| / vel_rot
                          Summed to give total estimated travel time per step.

    Post-processing:
      3. Line-of-sight smoothing ? greedily removes intermediate waypoints
         that can be replaced by collision-free straight lines, checked via
         Bresenham's algorithm against the inflated costmap.

    TurtleBot3 Burger specs used:
      Max linear  velocity = 0.22 m/s
      Max angular velocity = 2.84 rad/s
      We use conservative values (0.18 m/s, 2.0 rad/s) to reflect realistic
      operating speeds during autonomous navigation through corridors.

    Returns:
        A list of grid indices representing the smoothed path, or an empty
        list if no path is found.
    """

    # ----------------------------------------------------------
    #  Robot velocity parameters (must not exceed TurtleBot3 max)
    # ----------------------------------------------------------
    vel_trans = 0.18   # m/s  ? conservative linear velocity
    vel_rot   = 2.0    # rad/s ? conservative angular velocity

    # ----------------------------------------------------------
    #  Multi-objective cost weights
    # ----------------------------------------------------------
    w_distance = 1.0   # base distance + costmap cost
    w_turn     = 0.5   # turning-angle penalty
    w_time     = 0.3   # estimated travel time

    # Lethal cost threshold ? must match neighbors.py
    lethal_cost = 150

    # ----------------------------------------------------------
    #  A* initialisation
    # ----------------------------------------------------------
    open_set = []
    heapq.heappush(open_set, (0, start))

    came_from = {}
    g_cost = {start: 0}
    visited = set()

    orthogonal_step_cost = 1.0

    # ----------------------------------------------------------
    #  A* main loop
    # ----------------------------------------------------------
    while open_set and not rospy.is_shutdown():

        _, current = heapq.heappop(open_set)

        if current in visited:
            continue
        visited.add(current)

        # Visualise expanded node (throttled every 20 nodes)
        if len(visited) % 20 == 0:
            grid_visualisation.set_color(current, "pale yellow")

        # ----- Goal reached -----
        if current == goal:
            rospy.loginfo("Enhanced A*: goal reached. Nodes expanded: %d",
                          len(visited))

            # Step 1: reconstruct the raw A* path (no colouring yet)
            raw_path = _reconstruct_raw_path(came_from, start, goal)
            if not raw_path:
                return []
            rospy.loginfo("Enhanced A*: raw path length (cells) = %d",
                          len(raw_path))

            # Step 2: apply line-of-sight post-processing smoothing
            smoothed_path = line_of_sight_smoothing(
                raw_path, width, height, costmap, lethal_cost
            )
            rospy.loginfo("Enhanced A*: smoothed path length (cells) = %d",
                          len(smoothed_path))

            # Step 3: visualise the final smoothed path
            for idx in smoothed_path:
                grid_visualisation.set_color(idx, "lime_green")

            return smoothed_path

        # ----- Expand neighbours -----
        neighbors = find_neighbors(current, width, height, costmap,
                                   orthogonal_step_cost)

        cx, cy = index_to_xy(current, width)

        for neighbor, step_cost in neighbors:

            if neighbor in visited:
                continue

            nx, ny = index_to_xy(neighbor, width)

            # ======================================================
            #  COST COMPONENT 1: Base distance cost
            #  (from neighbors.py: grid step + costmap cell cost)
            # ======================================================
            distance_cost = step_cost

            # ======================================================
            #  COST COMPONENT 2: Turn penalty
            #  Angle between prev?current and current?neighbour.
            #  Penalise proportionally to angle (radians).
            #  Double penalty for near-backtracking (> 135�).
            # ======================================================
            turn_angle = 0.0
            turn_penalty = 0.0

            if current in came_from:
                prev = came_from[current]
                px, py = index_to_xy(prev, width)

                # Direction vector: prev ? current
                dx1 = cx - px
                dy1 = cy - py
                # Direction vector: current ? neighbour
                dx2 = nx - cx
                dy2 = ny - cy

                turn_angle = compute_turn_angle(dx1, dy1, dx2, dy2)
                turn_penalty = turn_angle

                # Extra backtracking penalty (> 135 degrees ? 2.356 rad)
                if turn_angle > math.pi * 0.75:
                    turn_penalty *= 2.0

            # ======================================================
            #  COST COMPONENT 3: Travel time
            #  time_trans = distance_in_metres / vel_trans
            #  time_rot   = |turn_angle|       / vel_rot
            # ======================================================
            dist_metres = math.sqrt((nx - cx)**2 + (ny - cy)**2) * resolution
            time_trans = dist_metres / vel_trans
            time_rot   = abs(turn_angle) / vel_rot
            travel_time = time_trans + time_rot

            # ======================================================
            #  COMBINED g-COST
            # ======================================================
            tentative_g = (g_cost[current]
                           + w_distance * distance_cost
                           + w_turn     * turn_penalty
                           + w_time     * travel_time)

            if neighbor not in g_cost or tentative_g < g_cost[neighbor]:
                came_from[neighbor] = current
                g_cost[neighbor] = tentative_g

                h = euclidean_distance(neighbor, goal, width)
                f = tentative_g + h
                heapq.heappush(open_set, (f, neighbor))

                # Visualise frontier neighbour (throttled)
                if len(visited) % 20 == 0:
                    grid_visualisation.set_color(neighbor, "orange")

    rospy.logwarn("Enhanced A*: no path found!")
    return []


# ============================================================
#  RAW PATH RECONSTRUCTION (no visualisation)
# ============================================================

def _reconstruct_raw_path(came_from, start, goal):
    """
    Backtrack from goal to start to build the path as a list of grid indices.
    Does NOT colour any cells ? used internally before smoothing is applied.
    """
    path = []
    current = goal
    while current != start:
        path.append(current)
        current = came_from.get(current)
        if current is None:
            return []
    path.append(start)
    path.reverse()
    return path


# ============================================================
#  LINE-OF-SIGHT POST-PROCESSING SMOOTHING
# ============================================================

def line_of_sight_smoothing(path, width, height, costmap, lethal_cost):
    """
    Apply line-of-sight smoothing to an A* path.

    Iteratively inspects the path and attempts to replace sequences of
    intermediate waypoints with straight-line connections, provided that
    no obstacle (cell with cost >= lethal_cost) lies on the line.  This
    respects the inflated costmap and hence the robot's footprint.

    Algorithm:
      1. Start at the first waypoint (index 0 in the path list).
      2. From the current waypoint, look backwards from the end of the
         path to find the *farthest* waypoint reachable via a clear
         straight line (greedy approach).
      3. Fill in the grid cells along that straight line using Bresenham's
         algorithm and add them to the smoothed path.
      4. Advance to the farthest reachable waypoint and repeat.

    Returns:
        A list of grid indices representing the smoothed path.
    """
    if len(path) <= 2:
        return list(path)

    smoothed = []
    current_idx = 0   # index into the 'path' list

    while current_idx < len(path) - 1:

        # Greedily find the farthest directly-reachable waypoint
        farthest_idx = current_idx + 1

        for test_idx in range(len(path) - 1, current_idx + 1, -1):
            if _has_line_of_sight(path[current_idx], path[test_idx],
                                  width, height, costmap, lethal_cost):
                farthest_idx = test_idx
                break

        # Get all grid cells along the straight line between them
        line_cells = _get_bresenham_line(
            path[current_idx], path[farthest_idx], width
        )

        # Avoid duplicating the junction cell
        if smoothed:
            line_cells = line_cells[1:]

        smoothed.extend(line_cells)
        current_idx = farthest_idx

    return smoothed


def _has_line_of_sight(idx1, idx2, width, height, costmap, lethal_cost):
    """
    Check whether a straight line between two grid cells is collision-free.

    Uses Bresenham's line algorithm to enumerate every cell along the line
    and checks that none has a costmap value >= lethal_cost.  This ensures
    the line respects both hard obstacles and inflated zones.
    """
    x0, y0 = index_to_xy(idx1, width)
    x1, y1 = index_to_xy(idx2, width)

    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy

    while True:
        # Boundary check
        if x0 < 0 or x0 >= width or y0 < 0 or y0 >= height:
            return False

        index = y0 * width + x0
        if index < 0 or index >= len(costmap):
            return False

        # Obstacle or inflated-zone check
        if costmap[index] >= lethal_cost:
            return False

        # Reached destination cell
        if x0 == x1 and y0 == y1:
            break

        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy

    return True


def _get_bresenham_line(idx1, idx2, width):
    """
    Return all grid-cell indices along a straight line from idx1 to idx2
    using Bresenham's line algorithm.
    """
    x0, y0 = index_to_xy(idx1, width)
    x1, y1 = index_to_xy(idx2, width)

    cells = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy

    while True:
        cells.append(xy_to_index(x0, y0, width))

        if x0 == x1 and y0 == y1:
            break

        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy

    return cells

from .neighbors import find_neighbors
import rospy


def index_to_xy(index, width):
    x = index % width
    y = index // width
    return x, y


def euclidean_distance(idx1, idx2, width):
    x1, y1 = index_to_xy(idx1, width)
    x2, y2 = index_to_xy(idx2, width)
    return math.sqrt((x1 - x2)**2 + (y1 - y2)**2)


def a_star(start, goal, width, height, costmap, resolution, origin, grid_visualisation):
    """
    Standard A* path planner using Euclidean heuristic.
    Returns a list of grid indices from start to goal,
    or an empty list if no path is found.
    """
    open_set = []
    heapq.heappush(open_set, (0, start))

    came_from = {}
    g_cost = {start: 0}
    visited = set()

    orthogonal_step_cost = 1.0

    while open_set and not rospy.is_shutdown():

        _, current = heapq.heappop(open_set)

        if current in visited:
            continue
        visited.add(current)

        # visualise expanded node
        if len(visited) % 20 == 0:
            grid_visualisation.set_color(current, "pale yellow")

        # goal reached
        if current == goal:
            rospy.loginfo("Standard A*: goal reached. Nodes expanded: %d", len(visited))
            # reconstruct path
            path = []
            current = goal
            while current != start:
                path.append(current)
                current = came_from.get(current)
                if current is None:
                    return []
            path.append(start)
            path.reverse()
            # visualise final path
            for idx in path:
                grid_visualisation.set_color(idx, "lime_green")
            return path

        neighbors = find_neighbors(current, width, height, costmap, orthogonal_step_cost)

        for neighbor, step_cost in neighbors:
            if neighbor in visited:
                continue

            tentative_g = g_cost[current] + step_cost

            if neighbor not in g_cost or tentative_g < g_cost[neighbor]:
                came_from[neighbor] = current
                g_cost[neighbor] = tentative_g

                h = euclidean_distance(neighbor, goal, width)
                f = tentative_g + h
                heapq.heappush(open_set, (f, neighbor))

                # visualise frontier
                if len(visited) % 20 == 0:
                    grid_visualisation.set_color(neighbor, "orange")

    rospy.logwarn("Standard A*: no path found!")
    return []