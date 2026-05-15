#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
trajectory_planner_node.py  –  ROS1 (Noetic) Frenet trajectory planner
───────────────────────────────────────────────────────────────────────
Reads target speed from state machine, plans a Frenet trajectory,
and publishes AckermannDrive to /ackermann_cmd.

Uses /gazebo/model_states for vehicle pose (no GPS needed in sim).

ROS Params
~~~~~~~~~~
  ~waypoint_mode  : oval_sim | cartesian       [oval_sim]
  ~waypoint_file  : path to CSV                [""]
  ~vehicle_name   : Gazebo model name          [gem_e4]
  ~wheelbase      : m                          [1.75]
  ~lookahead_base : m                          [3.0]
  ~lookahead_gain : m·s/m                      [0.5]
  ~max_steer      : rad                        [0.5]
  ~plan_rate_hz   : Hz                         [10.0]
"""

import sys, os, math
import numpy as np
import rospy
from std_msgs.msg import String, Float32
from ackermann_msgs.msg import AckermannDrive
from gazebo_msgs.msg import ModelStates

# Allow importing frenet_planner from same scripts/ directory
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from frenet_planner import (
    FrenetPlanner, ReferencePath,
    pure_pursuit, load_cartesian_waypoints, generate_oval_waypoints,
)


class TrajectoryPlannerRos1:

    def __init__(self):
        rospy.init_node("trajectory_planner_node")

        mode        = rospy.get_param("~waypoint_mode",   "oval_sim")
        wp_file     = rospy.get_param("~waypoint_file",   "")
        self.vname  = rospy.get_param("~vehicle_name",    "gem_e4")
        self.wb     = rospy.get_param("~wheelbase",       1.75)
        self.la_b   = rospy.get_param("~lookahead_base",  3.0)
        self.la_g   = rospy.get_param("~lookahead_gain",  0.5)
        self.ms     = rospy.get_param("~max_steer",       0.5)
        rate_hz     = rospy.get_param("~plan_rate_hz",    10.0)

        wx, wy = self._load(mode, wp_file)
        self.ref     = ReferencePath(wx, wy)
        self.planner = FrenetPlanner(self.ref)
        rospy.loginfo("[planner] %d waypoints loaded (mode=%s)", len(wx), mode)

        self._target_speed = 0.0
        self._override     = "PROCEED"
        self._pose         = None   # (x, y, yaw, speed)

        self.pub_cmd = rospy.Publisher("/ackermann_cmd", AckermannDrive, queue_size=10)
        rospy.Subscriber("/state_machine/target_speed", Float32, self._speed_cb)
        rospy.Subscriber("/safety/action_override",     String,  self._override_cb)
        rospy.Subscriber("/gazebo/model_states",        ModelStates, self._gz_cb, queue_size=1)

        self._rate = rospy.Rate(rate_hz)
        rospy.loginfo("[planner] started")

    def _load(self, mode, wp_file):
        if mode == "oval_sim":
            return generate_oval_waypoints()
        if wp_file and os.path.isfile(wp_file):
            return load_cartesian_waypoints(wp_file)
        rospy.logwarn("[planner] waypoint_file not found – using oval_sim")
        return generate_oval_waypoints()

    def _speed_cb(self, msg):
        self._target_speed = float(msg.data)

    def _override_cb(self, msg):
        self._override = msg.data.strip().upper()

    def _gz_cb(self, msg):
        if self.vname not in msg.name:
            return
        idx = msg.name.index(self.vname)
        p   = msg.pose[idx].position
        q   = msg.pose[idx].orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y**2 + q.z**2))
        v   = msg.twist[idx].linear
        spd = float(np.hypot(v.x, v.y))
        self._pose = (p.x, p.y, yaw, spd)

    def spin(self):
        while not rospy.is_shutdown():
            self._tick()
            self._rate.sleep()

    def _tick(self):
        if self._pose is None:
            return
        x, y, yaw, speed = self._pose
        target_speed = self._target_speed

        if self._override == "STOP":
            self._pub(0.0, 0.0)
            return

        fs, _ = self.ref.cartesian_to_frenet(x, y, yaw, speed)
        traj  = self.planner.plan(fs, target_speed)

        la = self.la_b + self.la_g * max(0.1, speed)
        if traj is None or len(traj.x) < 2:
            steer, _ = pure_pursuit(
                x, y, yaw,
                self.ref.x.tolist(), self.ref.y.tolist(),
                target_speed, la, self.wb,
            )
        else:
            steer, _ = pure_pursuit(x, y, yaw, traj.x, traj.y,
                                    target_speed, la, self.wb)
        self._pub(target_speed, steer)

    def _pub(self, speed, steer):
        cmd = AckermannDrive()
        cmd.speed          = float(speed)
        cmd.steering_angle = float(np.clip(steer, -self.ms, self.ms))
        self.pub_cmd.publish(cmd)


if __name__ == "__main__":
    TrajectoryPlannerRos1().spin()
