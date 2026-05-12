#!/usr/bin/env python3
"""
state_machine_node.py  –  CS588 Team 6, Sam's contribution (ROS2)
──────────────────────────────────────────────────────────────────
Behavioral state machine that translates /safety/action_override
into a driving state (PROCEED, SLOW, YIELD, STOP) and its
corresponding target speed.

Subscriptions
~~~~~~~~~~~~~
  /safety/action_override  (std_msgs/String)

Publications
~~~~~~~~~~~~
  /state_machine/state        (std_msgs/String)  current FSM state
  /state_machine/target_speed (std_msgs/Float32) target speed for planner

State transitions
~~~~~~~~~~~~~~~~~
  Any state  → STOP   : immediate (safety critical)
  STOP       → PROCEED: hold STOP for min_stop_hold_s, then check action
  SLOW       → PROCEED: action == PROCEED for downgrade_hold_s
  YIELD      → SLOW   : action == SLOW
  YIELD      → PROCEED: action == PROCEED for downgrade_hold_s
  SLOW/YIELD → STOP   : immediate when action == STOP
  PROCEED    → SLOW/YIELD/STOP: immediate

ROS Parameters
~~~~~~~~~~~~~~
  speed_proceed   : m/s  [2.5]
  speed_slow      : m/s  [1.0]
  speed_yield     : m/s  [0.5]
  speed_stop      : m/s  [0.0]
  min_stop_hold_s : minimum seconds to hold STOP before re-evaluating  [2.0]
  downgrade_hold_s: seconds action must persist before downgrading state [1.5]
"""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32


_PRIORITY = {"STOP": 3, "SLOW": 2, "YIELD": 1, "PROCEED": 0}


class StateMachineNode(Node):

    def __init__(self):
        super().__init__("state_machine_node")

        self.declare_parameter("speed_proceed",    2.5)
        self.declare_parameter("speed_slow",       1.0)
        self.declare_parameter("speed_yield",      0.5)
        self.declare_parameter("speed_stop",       0.0)
        self.declare_parameter("min_stop_hold_s",  2.0)
        self.declare_parameter("downgrade_hold_s", 1.5)

        self._speeds = {
            "PROCEED": self.get_parameter("speed_proceed").value,
            "SLOW":    self.get_parameter("speed_slow").value,
            "YIELD":   self.get_parameter("speed_yield").value,
            "STOP":    self.get_parameter("speed_stop").value,
        }
        self._min_stop_hold   = self.get_parameter("min_stop_hold_s").value
        self._downgrade_hold  = self.get_parameter("downgrade_hold_s").value

        self._state       = "PROCEED"
        self._override    = "PROCEED"
        self._state_entry = time.time()
        self._override_steady_since: dict = {}  # tracks how long each override has held

        self.pub_state = self.create_publisher(String,  "/state_machine/state",        10)
        self.pub_speed = self.create_publisher(Float32, "/state_machine/target_speed", 10)

        self.create_subscription(
            String, "/safety/action_override", self._override_cb, 10)

        self.create_timer(0.1, self._tick)  # 10 Hz
        self.get_logger().info("state_machine_node started.")

    # ── callbacks ──────────────────────────────────────────────────────────────

    def _override_cb(self, msg: String):
        action = msg.data.strip().upper()
        if action not in _PRIORITY:
            return
        prev = self._override
        self._override = action
        if action != prev:
            # Reset steady timer for this action
            self._override_steady_since[action] = time.time()

    # ── FSM tick ───────────────────────────────────────────────────────────────

    def _tick(self):
        now       = time.time()
        override  = self._override
        state     = self._state
        in_state  = now - self._state_entry
        steady_t  = now - self._override_steady_since.get(override, now)

        new_state = self._transition(state, override, in_state, steady_t)
        if new_state != state:
            self.get_logger().info(f"FSM: {state} → {new_state}  (override={override})")
            self._state       = new_state
            self._state_entry = now

        spd = self._speeds[self._state]
        self.pub_state.publish(String(data=self._state))
        self.pub_speed.publish(Float32(data=float(spd)))

    def _transition(self, state: str, override: str,
                    in_state: float, steady_t: float) -> str:
        # Upgrade to higher urgency: always immediate
        if _PRIORITY.get(override, 0) > _PRIORITY.get(state, 0):
            return override

        # STOP hold: don't leave STOP until min hold time + action permits
        if state == "STOP":
            if in_state >= self._min_stop_hold and override == "PROCEED":
                return "PROCEED"
            if in_state >= self._min_stop_hold and override == "SLOW":
                return "SLOW"
            if in_state >= self._min_stop_hold and override == "YIELD":
                return "YIELD"
            return "STOP"

        # Downgrade: require action to persist for downgrade_hold_s
        if _PRIORITY.get(override, 0) < _PRIORITY.get(state, 0):
            if steady_t >= self._downgrade_hold:
                return override

        return state


def main(args=None):
    rclpy.init(args=args)
    node = StateMachineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
