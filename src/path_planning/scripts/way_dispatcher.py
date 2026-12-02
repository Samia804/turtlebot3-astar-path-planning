#!/usr/bin/env python3
"""
waypoint_dispatcher.py
Option (b): Send waypoints to move_base one-by-one using the move_base action.

- This is SEPARATE from your global planner service.
- It makes the robot navigate waypoint-by-waypoint automatically.
- Do NOT click "2D Nav Goal" in RViz while this is running.
"""

import rospy
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import Quaternion
import tf


def make_goal(x, y, yaw_rad=0.0):
    g = MoveBaseGoal()
    g.target_pose.header.frame_id = "map"
    g.target_pose.header.stamp = rospy.Time.now()
    g.target_pose.pose.position.x = x
    g.target_pose.pose.position.y = y

    q = tf.transformations.quaternion_from_euler(0.0, 0.0, yaw_rad)
    g.target_pose.pose.orientation = Quaternion(*q)
    return g


def main():
    rospy.init_node("waypoint_dispatcher", log_level=rospy.INFO)

    # --- Your waypoints in MAP frame (meters) ---
    waypoints = [
        ( 0.879,  0.541,0.00),   # WP2 ? first intermediate
        (-0.786,  0.362,0.00),   # WP3 ? second intermediate
        ( 0.045, -1.462,0.00),   # WP4 ? third intermediate
        ( 1.800, -2.104, 0.0),  # wp4 (final)
    ]
    # ------------------------------------------

    client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
    rospy.loginfo("Waiting for move_base action server...")
    if not client.wait_for_server(rospy.Duration(20.0)):
        rospy.logerr("move_base action server not available. Is move_base running?")
        return

    rospy.loginfo("move_base server connected. Dispatching %d waypoints.", len(waypoints))

    for i, (x, y, yaw) in enumerate(waypoints, start=1):
        if rospy.is_shutdown():
            return

        goal = make_goal(x, y, yaw)
        rospy.loginfo("Sending waypoint %d/%d: x=%.3f y=%.3f yaw=%.2f",
                      i, len(waypoints), x, y, yaw)

        client.send_goal(goal)
        client.wait_for_result()  # waits until reached/aborted

        state = client.get_state()
        # 3 = SUCCEEDED in actionlib
        if state == 3:
            rospy.loginfo("Waypoint %d reached ?", i)
        else:
            rospy.logwarn("Waypoint %d failed (state=%d). Stopping dispatcher.", i, state)
            return

    rospy.loginfo("All waypoints completed ?")


if __name__ == "__main__":
    main()