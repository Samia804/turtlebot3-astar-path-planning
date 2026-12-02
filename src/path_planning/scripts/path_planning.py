#!/usr/bin/env python3
import math
import rospy
from pp_msgs.srv import PathPlanningPlugin, PathPlanningPluginResponse
from geometry_msgs.msg import Twist
from gridviz import GridViz
from algorithms.astar_smoothed import a_star, a_star_smoothed


cmd_vel = None


def make_plan(req):
    """
    Global planner service:
    - move_base calls this with req.start and req.goal
    - we return a path (list of grid indices) from start -> goal
    """
    costmap = req.costmap_ros
    width = req.width
    height = req.height
    start = req.start
    goal = req.goal

    # Must match your map yaml
    resolution = 0.05
    origin = [-10.0, -10.0, 0.0]

    grid_visualisation = GridViz(costmap, resolution, origin, start, goal, width)

    t0 = rospy.Time.now()
    plan = a_star(start, goal, width, height, costmap, resolution, origin, grid_visualisation)
    dt = (rospy.Time.now() - t0).to_sec()

    resp = PathPlanningPluginResponse()
    resp.plan = plan

    if not plan:
        rospy.logwarn("No path found (start=%d -> goal=%d) | compute_time=%.3fs", start, goal, dt)
    else:
        rospy.loginfo("Plan OK (start=%d -> goal=%d) | nodes=%d | compute_time=%.3fs",
                      start, goal, len(plan), dt)

    return resp


def clean_shutdown():
    if cmd_vel is not None:
        cmd_vel.publish(Twist())
        rospy.sleep(0.2)


if __name__ == '__main__':
    rospy.init_node('path_planning_server', log_level=rospy.INFO)

    # IMPORTANT: must match what your move_base plugin is waiting for
    rospy.Service("/move_base/SrvClientPlugin/make_plan", PathPlanningPlugin, make_plan)

    cmd_vel = rospy.Publisher('/cmd_vel', Twist, queue_size=5)
    rospy.on_shutdown(clean_shutdown)

    rospy.spin()