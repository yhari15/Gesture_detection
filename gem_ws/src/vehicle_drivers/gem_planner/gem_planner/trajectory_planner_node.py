#!/usr/bin/env python3
"""
trajectory_planner_node.py  –  CS588 Team 6, Ruize's contribution (ROS2)
─────────────────────────────────────────────────────────────────────────
Receives the current vehicle state and state-machine target speed, runs
a Frenet-coordinate trajectory planner, and publishes AckermannDrive
commands. Pure-pursuit is used as the final waypoint follower.

Subscriptions
~~~~~~~~~~~~~
  /state_machine/target_speed  (std_msgs/Float32)   desired speed from FSM
  /safety/action_override      (std_msgs/String)    immediate override (STOP→halt)
  /localization/pose            (geometry_msgs/PoseStamped)  vehicle pose
    – OR –
  /gazebo/model_states          (gazebo_msgs/ModelStates)    used in simulation

Publications
~~~~~~~~~~~~
  /ackermann_cmd  (ackermann_msgs/AckermannDrive)

ROS Parameters
~~~~~~~~~~~~~~
  waypoint_mode   : gps | cartesian | oval_sim            [cartesian]
  waypoint_file   : path to CSV file (x,y per row)        [""]
  vehicle_name    : Gazebo model name (sim mode)           [gem_e4]
  wheelbase       : vehicle wheelbase (m)                  [1.75]
  lookahead_base  : pure-pursuit lookahead base (m)        [3.0]
  lookahead_gain  : lookahead = base + gain * speed        [0.5]
  max_steer       : max steering angle (rad)               [0.5]
  plan_rate_hz    : planning frequency                     [10.0]
"""

import math
import os
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
from geometry_msgs.msg import PoseStamped

try:
    from ackermann_msgs.msg import AckermannDrive
    _ACKERMANN = True
except ImportError:
    _ACKERMANN = False

try:
    from gazebo_msgs.msg import ModelStates
    _GAZEBO = True
except ImportError:
    _GAZEBO = False

from gem_planner.frenet_planner import (
    FrenetPlanner,
    ReferencePath,
    pure_pursuit,
    load_cartesian_waypoints,
    generate_oval_waypoints,
)


class TrajectoryPlannerNode(Node):

    def __init__(self):
        super().__init__("trajectory_planner_node")

        # ── params ────────────────────────────────────────────────────────────
        self.declare_parameter("waypoint_mode",   "cartesian")
        self.declare_parameter("waypoint_file",   "")
        self.declare_parameter("vehicle_name",    "gem_e4")
        self.declare_parameter("wheelbase",       1.75)
        self.declare_parameter("lookahead_base",  3.0)
        self.declare_parameter("lookahead_gain",  0.5)
        self.declare_parameter("max_steer",       0.5)
        self.declare_parameter("plan_rate_hz",    10.0)

        mode        = self.get_parameter("waypoint_mode").value
        wp_file     = self.get_parameter("waypoint_file").value
        self.veh_name   = self.get_parameter("vehicle_name").value
        self.wheelbase  = self.get_parameter("wheelbase").value
        self.la_base    = self.get_parameter("lookahead_base").value
        self.la_gain    = self.get_parameter("lookahead_gain").value
        self.max_steer  = self.get_parameter("max_steer").value

        # ── load waypoints ────────────────────────────────────────────────────
        wx, wy = self._load_waypoints(mode, wp_file)
        self.ref = ReferencePath(wx, wy)
        self.planner = FrenetPlanner(self.ref)
        self.get_logger().info(f"Loaded {len(wx)} waypoints (mode={mode})")

        # ── state ─────────────────────────────────────────────────────────────
        self._target_speed: float = 0.0
        self._override: str = "PROCEED"
        self._pose: Optional[Tuple[float, float, float, float]] = None  # x,y,yaw,speed

        # ── pub / sub ─────────────────────────────────────────────────────────
        if not _ACKERMANN:
            self.get_logger().error("ackermann_msgs not available – publishing /ackermann_cmd_float")
        self.pub_cmd = (
            self.create_publisher(AckermannDrive, "/ackermann_cmd", 10)
            if _ACKERMANN else
            self.create_publisher(Float32, "/ackermann_cmd_float", 10)
        )

        self.create_subscription(Float32, "/state_machine/target_speed",
                                 self._speed_cb, 10)
        self.create_subscription(String,  "/safety/action_override",
                                 self._override_cb, 10)
        self.create_subscription(PoseStamped, "/localization/pose",
                                 self._pose_cb, 10)

        if _GAZEBO:
            self.create_subscription(ModelStates, "/gazebo/model_states",
                                     self._gazebo_cb, 1)

        rate = self.get_parameter("plan_rate_hz").value
        self.create_timer(1.0 / rate, self._plan_tick)
        self.get_logger().info("trajectory_planner_node started.")

    # ── waypoint loaders ───────────────────────────────────────────────────────

    def _load_waypoints(self, mode: str, wp_file: str):
        if mode == "oval_sim":
            return generate_oval_waypoints()
        if mode in ("cartesian", "gps") and wp_file and os.path.isfile(wp_file):
            return load_cartesian_waypoints(wp_file)
        self.get_logger().warn(
            f"waypoint_file not found ('{wp_file}') – falling back to oval_sim"
        )
        return generate_oval_waypoints()

    # ── callbacks ──────────────────────────────────────────────────────────────

    def _speed_cb(self, msg: Float32):
        self._target_speed = float(msg.data)

    def _override_cb(self, msg: String):
        self._override = msg.data.strip().upper()

    def _pose_cb(self, msg: PoseStamped):
        x   = msg.pose.position.x
        y   = msg.pose.position.y
        q   = msg.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y),
                         1 - 2*(q.y**2 + q.z**2))
        spd = getattr(self, "_last_speed", 0.0)
        self._pose = (x, y, yaw, spd)

    def _gazebo_cb(self, msg: "ModelStates"):
        if self.veh_name not in msg.name:
            return
        idx = msg.name.index(self.veh_name)
        p   = msg.pose[idx].position
        q   = msg.pose[idx].orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y),
                         1 - 2*(q.y**2 + q.z**2))
        v   = msg.twist[idx].linear
        spd = float(np.hypot(v.x, v.y))
        self._pose = (p.x, p.y, yaw, spd)

    # ── planning tick ──────────────────────────────────────────────────────────

    def _plan_tick(self):
        if self._pose is None:
            return

        x, y, yaw, speed = self._pose
        target_speed = self._target_speed

        # Hard override: if safety says STOP, emit zero immediately
        if self._override == "STOP":
            self._publish(0.0, 0.0)
            return

        # Convert current state to Frenet
        frenet_state, _ = self.ref.cartesian_to_frenet(
            x, y, yaw, speed)

        # Run Frenet planner
        traj = self.planner.plan(frenet_state, target_speed)

        if traj is None or len(traj.x) < 2:
            # Fallback: pure pursuit directly on reference waypoints
            la = self.la_base + self.la_gain * max(0.1, speed)
            steer, _ = pure_pursuit(
                x, y, yaw,
                self.ref.x.tolist(), self.ref.y.tolist(),
                target_speed, la, self.wheelbase,
            )
            self._publish(target_speed, steer)
            return

        # Pure pursuit on planned trajectory
        la = self.la_base + self.la_gain * max(0.1, speed)
        steer, _ = pure_pursuit(
            x, y, yaw, traj.x, traj.y,
            target_speed, la, self.wheelbase,
        )
        self._publish(target_speed, steer)

    def _publish(self, speed: float, steer: float):
        steer = float(np.clip(steer, -self.max_steer, self.max_steer))
        if _ACKERMANN:
            cmd = AckermannDrive()
            cmd.speed          = float(speed)
            cmd.steering_angle = steer
            self.pub_cmd.publish(cmd)
        else:
            self.pub_cmd.publish(Float32(data=float(speed)))


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
