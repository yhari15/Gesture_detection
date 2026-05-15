#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
safety_layer_node.py  –  ROS1 (Noetic) safety layer
─────────────────────────────────────────────────────
Mirrors gem_safety/safety_layer_node.py for the simulator.
Fuses /yolo/detections + /vlm/scene_label → /safety/action_override.
Watchdog: SLOW if either node silent > 3s; STOP if both silent > 3s.
"""

import json, time
import rospy
from std_msgs.msg import String
from ackermann_msgs.msg import AckermannDrive

WATCHDOG_TIMEOUT  = 3.0
CLOSE_DIST        = 6.0
AREA_THRESH       = 8000
SLOW_SPEED        = 1.0
YIELD_SPEED       = 0.5
_PRIORITY = {"STOP": 3, "SLOW": 2, "YIELD": 1, "PROCEED": 0}


class SafetyLayerRos1:

    def __init__(self):
        rospy.init_node("safety_layer_node")
        self._yolo_t = time.time(); self._vlm_t = time.time()
        self._yolo_d = None; self._vlm_l = "PROCEED"

        self.pub_act = rospy.Publisher("/safety/action_override", String, queue_size=10)
        self.pub_wdg = rospy.Publisher("/safety/watchdog_status", String, queue_size=10)
        self.pub_ack = rospy.Publisher("/safety/ackermann_override",
                                       AckermannDrive, queue_size=10)
        rospy.Subscriber("/yolo/detections", String, self._yolo_cb)
        rospy.Subscriber("/vlm/scene_label", String, self._vlm_cb)
        rospy.loginfo("[safety_layer] ready")

    def _yolo_cb(self, msg): self._yolo_t = time.time(); self._yolo_d = msg.data
    def _vlm_cb(self, msg):  self._vlm_t  = time.time(); self._vlm_l  = msg.data.strip().upper()

    def _eval_yolo(self):
        if not self._yolo_d: return "PROCEED"
        try: dets = json.loads(self._yolo_d).get("detections", [])
        except: return "PROCEED"
        worst = "PROCEED"
        for d in dets:
            cls  = d.get("class", "")
            dist = float(d.get("distance_m", 999))
            bbox = d.get("bbox", [0,0,0,0])
            area = bbox[2]*bbox[3] if len(bbox)>=4 else 0
            if cls == "stop_sign":                           return "STOP"
            if cls == "person" and (dist < CLOSE_DIST or area > AREA_THRESH): return "STOP"
            if cls == "person":
                worst = "SLOW" if _PRIORITY["SLOW"] > _PRIORITY.get(worst,0) else worst
        return worst

    def _eval_vlm(self):
        l = self._vlm_l
        if l == "STOP": return "STOP"
        if l == "SLOW": return "SLOW"
        if l == "YIELD": return "YIELD"
        return "PROCEED"

    def spin(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            now = time.time()
            yo = (now - self._yolo_t) < WATCHDOG_TIMEOUT
            vo = (now - self._vlm_t)  < WATCHDOG_TIMEOUT
            if   not yo and not vo: wdg, action = "CRITICAL",      "STOP"
            elif not yo:             wdg, action = "DEGRADED_YOLO", "SLOW"
            elif not vo:             wdg, action = "DEGRADED_VLM",  "SLOW"
            else:
                wdg = "OK"
                ya  = self._eval_yolo(); va = self._eval_vlm()
                action = ya if _PRIORITY.get(ya,0) >= _PRIORITY.get(va,0) else va

            self.pub_act.publish(action)
            self.pub_wdg.publish(wdg)
            if action in ("STOP", "SLOW", "YIELD"):
                cmd = AckermannDrive()
                cmd.speed = 0.0 if action == "STOP" else (
                    SLOW_SPEED if action == "SLOW" else YIELD_SPEED)
                self.pub_ack.publish(cmd)
            rate.sleep()


if __name__ == "__main__":
    SafetyLayerRos1().spin()
