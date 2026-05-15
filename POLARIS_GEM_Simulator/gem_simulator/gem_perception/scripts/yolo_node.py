#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
yolo_node.py  –  ROS1 (Noetic) YOLO detection node for simulator
─────────────────────────────────────────────────────────────────
Subscribes to /oak/rgb/image_raw (Gazebo camera) and publishes
bounding-box detections to /yolo/detections (std_msgs/String JSON).

ROS Params
~~~~~~~~~~
  ~camera_topic : str   [/oak/rgb/image_raw]
  ~model        : str   [yolov8m.pt]
  ~confidence   : float [0.45]
  ~image_h      : int   [720]
  ~image_w      : int   [1152]
  ~hfov_rad     : float [1.5708]   (90° – see gem_e4.gazebo)
"""

import json, math
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    from cv_bridge import CvBridge
    import cv2
    _CV2 = True
except ImportError:
    _CV2 = False

try:
    from ultralytics import YOLO
    _YOLO = True
except ImportError:
    _YOLO = False

_CLASSES = {0: "person", 1: "bicycle", 2: "car", 11: "stop_sign"}
_REAL_H  = {"person": 1.70, "bicycle": 1.10, "car": 1.50, "stop_sign": 0.75}


class YoloNodeRos1:

    def __init__(self):
        rospy.init_node("yolo_node")

        cam_topic  = rospy.get_param("~camera_topic", "/oak/rgb/image_raw")
        model_name = rospy.get_param("~model",        "yolov8m.pt")
        self.conf  = rospy.get_param("~confidence",   0.45)
        self.img_h = rospy.get_param("~image_h",      720)
        self.img_w = rospy.get_param("~image_w",      1152)
        hfov       = rospy.get_param("~hfov_rad",     1.5708)

        self.focal_px = (self.img_w / 2.0) / math.tan(hfov / 2.0)
        self.bridge   = CvBridge() if _CV2 else None
        self.model    = None

        if _YOLO:
            try:
                self.model = YOLO(model_name)
                rospy.loginfo("[yolo_node] YOLOv8 loaded: %s", model_name)
            except Exception as e:
                rospy.logwarn("[yolo_node] YOLO load failed (%s) – mock mode", e)
        else:
            rospy.logwarn("[yolo_node] ultralytics not installed – mock mode")

        self.pub_det = rospy.Publisher("/yolo/detections",      String, queue_size=10)
        self.pub_img = rospy.Publisher("/yolo/annotated_image", Image,  queue_size=1)
        rospy.Subscriber(cam_topic, Image, self._cb, queue_size=1, buff_size=2**24)
        rospy.loginfo("[yolo_node] subscribed to %s", cam_topic)

    def _cb(self, msg):
        stamp = msg.header.stamp.to_sec()

        if self.model is None or not _CV2:
            payload = json.dumps({"detections": [], "stamp": stamp})
            self.pub_det.publish(payload)
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            rospy.logwarn_throttle(5, "[yolo_node] cv_bridge: %s", e)
            return

        try:
            results = self.model.predict(
                frame, conf=self.conf, verbose=False,
                classes=list(_CLASSES.keys()),
            )
        except Exception as e:
            rospy.logwarn_throttle(5, "[yolo_node] inference: %s", e)
            return

        detections = []
        for result in results:
            for box in result.boxes:
                cls_id   = int(box.cls[0])
                if cls_id not in _CLASSES:
                    continue
                cls_name = _CLASSES[cls_id]
                conf     = float(box.conf[0])
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                cx = (x1 + x2) / 2; cy = (y1 + y2) / 2
                bw = x2 - x1;       bh = y2 - y1
                dist = self._dist(cls_name, bh)
                detections.append({
                    "class": cls_name, "confidence": round(conf, 3),
                    "distance_m": round(dist, 2),
                    "bbox": [round(v, 1) for v in [cx, cy, bw, bh]],
                    "frame_id": msg.header.frame_id,
                })

        payload = json.dumps({"detections": detections, "stamp": stamp})
        self.pub_det.publish(payload)

        try:
            ann     = results[0].plot()
            ann_msg = self.bridge.cv2_to_imgmsg(ann, encoding="bgr8")
            ann_msg.header = msg.header
            self.pub_img.publish(ann_msg)
        except Exception:
            pass

    def _dist(self, cls_name, bbox_h_px):
        real_h = _REAL_H.get(cls_name, 1.5)
        return (real_h * self.focal_px) / max(1.0, bbox_h_px)

    def spin(self):
        rospy.spin()


if __name__ == "__main__":
    YoloNodeRos1().spin()
