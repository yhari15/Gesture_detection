#!/usr/bin/env python3
"""
safety_layer_node.py  –  CS588 Team 6, Hari's contribution
────────────────────────────────────────────────────────────
Fuses YOLO detections and VLM semantic labels into actionable commands.
Acts as system watchdog and trajectory-planner override.

Subscriptions
~~~~~~~~~~~~~
  /yolo/detections        (std_msgs/String)  JSON detection list from YOLO node
  /vlm/scene_label        (std_msgs/String)  semantic label from VLM node

Publications
~~~~~~~~~~~~
  /safety/action_override  (std_msgs/String)  STOP | SLOW | YIELD | PROCEED
  /safety/watchdog_status  (std_msgs/String)  OK | DEGRADED_YOLO | DEGRADED_VLM | CRITICAL
  /safety/ackermann_override (ackermann_msgs/AckermannDrive)  speed override cmd

Hardcoded safety rules (highest priority wins):
  R1  YOLO: stop_sign detected                    → STOP
  R2  YOLO: person, distance < CLOSE_DIST         → STOP
  R3  YOLO: person, bbox area > AREA_THRESH        → STOP  (close in frame)
  R4  YOLO: person detected at any range           → SLOW
  R5  VLM: "STOP"                                  → STOP
  R6  VLM: "SLOW"                                  → SLOW
  R7  VLM: "YIELD"                                 → YIELD
  R8  Watchdog: YOLO silent > timeout              → SLOW  (fail-safe)
  R9  Watchdog: VLM silent > timeout               → SLOW  (fail-safe)
  R10 Both silent > timeout                        → STOP  (max safety)
"""

import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

try:
    from ackermann_msgs.msg import AckermannDrive
    _ACKERMANN = True
except ImportError:
    _ACKERMANN = False

# ── tunable constants ─────────────────────────────────────────────────────────
WATCHDOG_TIMEOUT  = 3.0   # s: time without messages before watchdog fires
CLOSE_DIST        = 6.0   # m: person closer than this → STOP
AREA_THRESH       = 8000  # px²: bbox w×h above this → person is dangerously close
SLOW_SPEED        = 1.0   # m/s when SLOW
YIELD_SPEED       = 0.5   # m/s when YIELD

_PRIORITY = {"STOP": 3, "SLOW": 2, "YIELD": 1, "PROCEED": 0}


class SafetyLayerNode(Node):

    def __init__(self):
        super().__init__("safety_layer_node")

        self.declare_parameter("use_vlm", True)
        self._use_vlm = self.get_parameter("use_vlm").value

        self._yolo_time  = time.time()
        self._vlm_time   = time.time()
        self._yolo_data  = None
        self._vlm_label  = "PROCEED"

        self.sub_yolo = self.create_subscription(
            String, "/yolo/detections", self._yolo_cb, 10)
        if self._use_vlm:
            self.sub_vlm = self.create_subscription(
                String, "/vlm/scene_label", self._vlm_cb, 10)

        self.pub_action   = self.create_publisher(String, "/safety/action_override", 10)
        self.pub_watchdog = self.create_publisher(String, "/safety/watchdog_status", 10)
        self.pub_ack = (
            self.create_publisher(AckermannDrive, "/safety/ackermann_override", 10)
            if _ACKERMANN else None
        )

        self.create_timer(0.1, self._tick)  # 10 Hz evaluation loop

        self.get_logger().info(
            f"safety_layer_node started (use_vlm={self._use_vlm})."
        )

    # ── callbacks ─────────────────────────────────────────────────────────────

    def _yolo_cb(self, msg: String):
        self._yolo_time = time.time()
        self._yolo_data = msg.data

    def _vlm_cb(self, msg: String):
        self._vlm_time  = time.time()
        self._vlm_label = msg.data.strip().upper()

    # ── main tick ─────────────────────────────────────────────────────────────

    def _tick(self):
        now = time.time()
        yolo_ok = (now - self._yolo_time) < WATCHDOG_TIMEOUT
        # When VLM is disabled, treat it as always healthy so watchdog ignores it
        vlm_ok  = True if not self._use_vlm else (now - self._vlm_time) < WATCHDOG_TIMEOUT

        watchdog = self._watchdog_status(yolo_ok, vlm_ok)
        action   = self._compute_action(yolo_ok, vlm_ok)

        self.pub_action.publish(String(data=action))
        self.pub_watchdog.publish(String(data=watchdog))
        self._publish_ackermann(action)

    # ── logic helpers ──────────────────────────────────────────────────────────

    def _watchdog_status(self, yolo_ok: bool, vlm_ok: bool) -> str:
        if not yolo_ok and not vlm_ok:
            return "CRITICAL"
        if not yolo_ok:
            return "DEGRADED_YOLO"
        if not vlm_ok:
            return "DEGRADED_VLM"
        return "OK"

    def _compute_action(self, yolo_ok: bool, vlm_ok: bool) -> str:
        # R10: both dead → maximum safety
        if not yolo_ok and not vlm_ok:
            self.get_logger().warn(
                "YOLO + VLM both silent → STOP", throttle_duration_sec=5)
            return "STOP"

        # R8/R9: one dead → slow down
        if not yolo_ok or not vlm_ok:
            self.get_logger().warn(
                "Perception degraded → SLOW", throttle_duration_sec=5)
            return "SLOW"

        yolo_action = self._eval_yolo()

        if not self._use_vlm:
            return yolo_action

        vlm_action = self._eval_vlm()
        # Higher priority wins (STOP > SLOW > YIELD > PROCEED)
        if _PRIORITY.get(yolo_action, 0) >= _PRIORITY.get(vlm_action, 0):
            return yolo_action
        return vlm_action

    def _eval_yolo(self) -> str:
        if not self._yolo_data:
            return "PROCEED"
        try:
            data = json.loads(self._yolo_data)
            dets = data.get("detections", [])
        except (json.JSONDecodeError, TypeError):
            return "PROCEED"

        worst = "PROCEED"
        for det in dets:
            cls  = det.get("class", "")
            dist = float(det.get("distance_m", 999))
            bbox = det.get("bbox", [0, 0, 0, 0])
            area = bbox[2] * bbox[3] if len(bbox) >= 4 else 0

            # R1
            if cls == "stop_sign":
                return "STOP"

            if cls == "person":
                # R2
                if dist < CLOSE_DIST:
                    return "STOP"
                # R3
                if area > AREA_THRESH:
                    return "STOP"
                # R4
                worst = "SLOW" if _PRIORITY["SLOW"] > _PRIORITY.get(worst, 0) else worst

        return worst

    def _eval_vlm(self) -> str:
        label = self._vlm_label
        if label == "STOP":
            return "STOP"    # R5
        if label == "SLOW":
            return "SLOW"    # R6
        if label == "YIELD":
            return "YIELD"   # R7
        return "PROCEED"

    def _publish_ackermann(self, action: str):
        if self.pub_ack is None or action == "PROCEED":
            return
        cmd = AckermannDrive()
        cmd.steering_angle = 0.0
        if action == "STOP":
            cmd.speed = 0.0
        elif action == "SLOW":
            cmd.speed = SLOW_SPEED
        elif action == "YIELD":
            cmd.speed = YIELD_SPEED
        self.pub_ack.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyLayerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
