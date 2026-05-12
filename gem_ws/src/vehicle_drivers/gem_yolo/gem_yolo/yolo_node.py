#!/usr/bin/env python3
"""
yolo_node.py  –  CS588 Team 6, Sam's contribution (ROS2 wrapper)
─────────────────────────────────────────────────────────────────
Real-time object detection using YOLOv8. Publishes bounding boxes,
class labels, and estimated distances for the safety pipeline.

Subscriptions
~~~~~~~~~~~~~
  ~camera_topic  (sensor_msgs/Image)   default: /zed2/zed_node/rgb/image_rect_color

Publications
~~~~~~~~~~~~
  /yolo/detections        (std_msgs/String)  JSON detection list
  /yolo/annotated_image   (sensor_msgs/Image) debug visualisation

ROS Parameters
~~~~~~~~~~~~~~
  camera_topic  : camera image topic                [see above default]
  model         : YOLOv8 model name or path         [yolov8m.pt]
  confidence    : detection threshold               [0.45]
  image_h       : camera frame height (px)          [720]
  image_w       : camera frame width  (px)          [1152]
  hfov_rad      : horizontal field of view (rad)    [1.5708]
  publish_vis   : publish annotated image           [true]

Detection JSON schema
~~~~~~~~~~~~~~~~~~~~~
  {
    "detections": [
      {
        "class":        "person" | "stop_sign" | "bicycle" | "car",
        "confidence":   float,
        "distance_m":   float,
        "bbox":         [cx, cy, w, h],   # pixel coords
        "frame_id":     str
      }
    ],
    "stamp":     float   # ROS time.sec
  }
"""

import json
import math
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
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


# COCO class indices we care about
_CLASSES = {
    0:  "person",
    1:  "bicycle",
    2:  "car",
    11: "stop_sign",
}

# Known real-world heights (m) for distance estimation via pinhole model
_REAL_H = {
    "person":    1.70,
    "bicycle":   1.10,
    "car":       1.50,
    "stop_sign": 0.75,
}


class YoloNode(Node):

    def __init__(self):
        super().__init__("yolo_node")

        # ── params ────────────────────────────────────────────────────────────
        self.declare_parameter("camera_topic",
                               "/zed2/zed_node/rgb/image_rect_color")
        self.declare_parameter("model",        "yolov8m.pt")
        self.declare_parameter("confidence",   0.45)
        self.declare_parameter("image_h",      720)
        self.declare_parameter("image_w",      1152)
        self.declare_parameter("hfov_rad",     1.5708)
        self.declare_parameter("publish_vis",  True)

        cam_topic   = self.get_parameter("camera_topic").value
        model_name  = self.get_parameter("model").value
        self.conf   = self.get_parameter("confidence").value
        self.img_h  = self.get_parameter("image_h").value
        self.img_w  = self.get_parameter("image_w").value
        hfov        = self.get_parameter("hfov_rad").value
        self.pub_vis = self.get_parameter("publish_vis").value

        # focal length from camera geometry (pixels)
        self.focal_px = (self.img_w / 2.0) / math.tan(hfov / 2.0)

        # ── model ─────────────────────────────────────────────────────────────
        self.model: Optional[object] = None
        if _YOLO:
            try:
                self.model = YOLO(model_name)
                self.get_logger().info(f"YOLOv8 loaded: {model_name}")
            except Exception as e:
                self.get_logger().error(f"YOLO load failed ({e}) – running in mock mode")
        else:
            self.get_logger().warn("ultralytics not installed – running in mock mode")

        self.bridge = CvBridge() if _CV2 else None

        # ── pub / sub ─────────────────────────────────────────────────────────
        self.pub_det = self.create_publisher(String, "/yolo/detections", 10)
        self.pub_img = (
            self.create_publisher(Image, "/yolo/annotated_image", 1)
            if self.pub_vis else None
        )
        self.create_subscription(Image, cam_topic, self._image_cb, 1)
        self.get_logger().info(f"Subscribed to {cam_topic}")

    # ── callbacks ──────────────────────────────────────────────────────────────

    def _image_cb(self, msg: Image):
        if self.model is None or not _CV2:
            self._publish_mock(msg)
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"cv_bridge failed: {e}", throttle_duration_sec=5)
            return

        try:
            results = self.model.predict(
                frame, conf=self.conf, verbose=False,
                classes=list(_CLASSES.keys()),
            )
        except Exception as e:
            self.get_logger().warn(f"YOLO inference failed: {e}", throttle_duration_sec=5)
            return

        detections = []
        for result in results:
            for box in result.boxes:
                cls_id = int(box.cls[0])
                if cls_id not in _CLASSES:
                    continue
                cls_name = _CLASSES[cls_id]
                conf     = float(box.conf[0])
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                cx = (x1 + x2) / 2
                cy = (y1 + y2) / 2
                bw = x2 - x1
                bh = y2 - y1
                dist = self._estimate_distance(cls_name, bh)
                detections.append({
                    "class":      cls_name,
                    "confidence": round(conf, 3),
                    "distance_m": round(dist, 2),
                    "bbox":       [round(v, 1) for v in [cx, cy, bw, bh]],
                    "frame_id":   msg.header.frame_id,
                })

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        payload = json.dumps({"detections": detections, "stamp": stamp})
        self.pub_det.publish(String(data=payload))

        if self.pub_img and _CV2:
            try:
                ann = results[0].plot()
                ann_msg = self.bridge.cv2_to_imgmsg(ann, encoding="bgr8")
                ann_msg.header = msg.header
                self.pub_img.publish(ann_msg)
            except Exception:
                pass

    def _estimate_distance(self, cls_name: str, bbox_h_px: float) -> float:
        """Pinhole model: dist = (real_h * focal) / bbox_h_px."""
        real_h = _REAL_H.get(cls_name, 1.5)
        if bbox_h_px < 1.0:
            return 99.0
        return (real_h * self.focal_px) / bbox_h_px

    def _publish_mock(self, msg: Image):
        """Fallback: publish empty detections so downstream nodes keep running."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        payload = json.dumps({"detections": [], "stamp": stamp})
        self.pub_det.publish(String(data=payload))


def main(args=None):
    rclpy.init(args=args)
    node = YoloNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
