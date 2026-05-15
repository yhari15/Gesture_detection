#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
trajectory_planner_node.py  –  ROS1 (Noetic) straight-line speed relay
───────────────────────────────────────────────────────────────────────
Forwards the state machine's target speed to /ackermann_cmd with zero
steering. STOP overrides force speed=0 immediately. No waypoints, no
pose feedback — the vehicle only moves forward.

ROS Params
~~~~~~~~~~
  ~plan_rate_hz   : Hz                          [10.0]
  ~max_speed      : m/s clamp for safety        [3.0]
"""

import rospy
from std_msgs.msg import String, Float32
from ackermann_msgs.msg import AckermannDrive


class TrajectoryPlannerRos1:

    def __init__(self):
        rospy.init_node("trajectory_planner_node")

        rate_hz         = rospy.get_param("~plan_rate_hz", 10.0)
        self.max_speed  = rospy.get_param("~max_speed",    3.0)

        self._target_speed = 0.0
        self._override     = "PROCEED"

        self.pub_cmd = rospy.Publisher("/ackermann_cmd", AckermannDrive, queue_size=10)
        rospy.Subscriber("/state_machine/target_speed", Float32, self._speed_cb)
        rospy.Subscriber("/safety/action_override",     String,  self._override_cb)

        self._rate = rospy.Rate(rate_hz)
        rospy.loginfo("[planner] straight-forward mode, max_speed=%.2f", self.max_speed)

    def _speed_cb(self, msg):
        self._target_speed = float(msg.data)

    def _override_cb(self, msg):
        self._override = msg.data.strip().upper()

    def spin(self):
        while not rospy.is_shutdown():
            self._tick()
            self._rate.sleep()

    def _tick(self):
        speed = 0.0 if self._override == "STOP" else self._target_speed
        speed = max(0.0, min(self.max_speed, speed))
        cmd = AckermannDrive()
        cmd.speed          = float(speed)
        cmd.steering_angle = 0.0
        self.pub_cmd.publish(cmd)


if __name__ == "__main__":
    TrajectoryPlannerRos1().spin()
