#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
state_machine_node.py  –  ROS1 (Noetic) behavioral state machine
─────────────────────────────────────────────────────────────────
Mirrors gem_planner/state_machine_node.py for the simulator.

Topics sub : /safety/action_override (std_msgs/String)
Topics pub : /state_machine/state (String), /state_machine/target_speed (Float32)
"""

import time
import rospy
from std_msgs.msg import String, Float32

_PRIORITY = {"STOP": 3, "SLOW": 2, "YIELD": 1, "PROCEED": 0}


class StateMachineRos1:

    def __init__(self):
        rospy.init_node("state_machine_node")

        self._speeds = {
            "PROCEED": rospy.get_param("~speed_proceed",    2.5),
            "SLOW":    rospy.get_param("~speed_slow",       1.0),
            "YIELD":   rospy.get_param("~speed_yield",      0.5),
            "STOP":    rospy.get_param("~speed_stop",       0.0),
        }
        self._min_stop_hold  = rospy.get_param("~min_stop_hold_s",  2.0)
        self._downgrade_hold = rospy.get_param("~downgrade_hold_s", 1.5)

        self._state       = "PROCEED"
        self._override    = "PROCEED"
        self._state_entry = time.time()
        self._override_steady_since: dict = {}

        self.pub_state = rospy.Publisher("/state_machine/state",        String,  queue_size=10)
        self.pub_speed = rospy.Publisher("/state_machine/target_speed", Float32, queue_size=10)
        rospy.Subscriber("/safety/action_override", String, self._cb, queue_size=10)

        rospy.loginfo("[state_machine] ready")

    def _cb(self, msg):
        action = msg.data.strip().upper()
        if action not in _PRIORITY:
            return
        if action != self._override:
            self._override_steady_since[action] = time.time()
        self._override = action

    def _transition(self, state, override, in_state, steady_t):
        if _PRIORITY.get(override, 0) > _PRIORITY.get(state, 0):
            return override
        if state == "STOP":
            if in_state >= self._min_stop_hold:
                if override == "PROCEED": return "PROCEED"
                if override == "SLOW":    return "SLOW"
                if override == "YIELD":   return "YIELD"
            return "STOP"
        if _PRIORITY.get(override, 0) < _PRIORITY.get(state, 0):
            if steady_t >= self._downgrade_hold:
                return override
        return state

    def spin(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            now      = time.time()
            override = self._override
            state    = self._state
            in_state = now - self._state_entry
            steady_t = now - self._override_steady_since.get(override, now)
            new_state = self._transition(state, override, in_state, steady_t)
            if new_state != state:
                rospy.loginfo("[state_machine] %s → %s", state, new_state)
                self._state       = new_state
                self._state_entry = now
            self.pub_state.publish(self._state)
            self.pub_speed.publish(Float32(data=float(self._speeds[self._state])))
            rate.sleep()


if __name__ == "__main__":
    StateMachineRos1().spin()
