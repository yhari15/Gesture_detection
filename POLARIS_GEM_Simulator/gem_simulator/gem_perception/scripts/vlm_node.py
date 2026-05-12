#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
vlm_node.py  –  ROS1 (Noetic) VLM reasoning node for simulator
───────────────────────────────────────────────────────────────
Receives YOLO detections + camera image → queries VLM → publishes
/vlm/scene_label (STOP | SLOW | YIELD | PROCEED).

ROS Params
~~~~~~~~~~
  ~camera_topic    : str   [/oak/rgb/image_raw]
  ~backend         : str   [mock]  (paligemma | mock)
  ~model_id        : str   [google/paligemma2-3b-ft-docci-448]
  ~max_new_tokens  : int   [5]
  ~crop_padding    : int   [20]
  ~gate_classes    : str   [person,stop_sign,bicycle]
  ~publish_rate    : float [2.0]

Note: Python 3.8 (Noetic default) + CPU → use backend:=mock for development.
      For GPU-equipped machine, backend:=paligemma works in Noetic.
"""

import json, time, threading
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    from cv_bridge import CvBridge
    import cv2
    _CV2 = True
except ImportError:
    _CV2 = False


# ── backends (same logic as ROS2 version) ─────────────────────────────────────

class _PaliGemmaBackend:
    def __init__(self, model_id, max_tok):
        from transformers import PaliGemmaForConditionalGeneration, PaliGemmaProcessor
        import torch
        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        self.processor = PaliGemmaProcessor.from_pretrained(model_id)
        self.model = PaliGemmaForConditionalGeneration.from_pretrained(
            model_id,
            torch_dtype=torch.bfloat16 if self.device == "cuda" else torch.float32,
            device_map=self.device,
        ).eval()
        self.max_new_tokens = max_tok

    def query(self, image_rgb, prompt):
        from PIL import Image as PILImage
        import torch
        pil = PILImage.fromarray(image_rgb)
        inputs = self.processor(text=prompt, images=pil, return_tensors="pt").to(self.device)
        with torch.no_grad():
            out = self.model.generate(**inputs, max_new_tokens=self.max_new_tokens)
        return self.processor.decode(out[0], skip_special_tokens=True).strip()


class _MockBackend:
    def query_from_detections(self, det_json):
        try:
            dets = json.loads(det_json).get("detections", [])
        except Exception:
            return "PROCEED"
        for d in dets:
            cls  = d.get("class", "")
            dist = float(d.get("distance_m", 999))
            if cls == "stop_sign":            return "STOP"
            if cls == "person" and dist < 5:  return "STOP"
            if cls == "person" and dist < 12: return "SLOW"
        return "PROCEED"

    def query(self, image_rgb, prompt):
        return "PROCEED"


_PROMPT_PERSON = (
    "Is this person: (A) STOP gesture, (B) SLOW wave, "
    "(C) YIELD crossing, (D) PROCEED not blocking? "
    "Reply: STOP SLOW YIELD or PROCEED."
)
_PROMPT_SIGN = "Is this a stop sign? If yes: STOP. Otherwise: PROCEED."
_LABEL_MAP   = {
    "stop": "STOP", "slow": "SLOW", "yield": "YIELD",
    "proceed": "PROCEED", "a": "STOP", "b": "SLOW",
    "c": "YIELD", "d": "PROCEED", "yes": "STOP", "no": "PROCEED",
}


class VlmNodeRos1:

    def __init__(self):
        rospy.init_node("vlm_node")

        cam_topic    = rospy.get_param("~camera_topic",   "/oak/rgb/image_raw")
        backend_name = rospy.get_param("~backend",        "mock")
        model_id     = rospy.get_param("~model_id",
                                        "google/paligemma2-3b-ft-docci-448")
        max_tok      = rospy.get_param("~max_new_tokens", 5)
        self.padding = rospy.get_param("~crop_padding",   20)
        gate_str     = rospy.get_param("~gate_classes",   "person,stop_sign,bicycle")
        pub_rate     = rospy.get_param("~publish_rate",   2.0)

        self.gate_cls   = set(c.strip() for c in gate_str.split(","))
        self.min_dt     = 1.0 / max(0.1, pub_rate)
        self._last_t    = 0.0
        self._det       = None
        self._img       = None
        self._lock      = threading.Lock()
        self.bridge     = CvBridge() if _CV2 else None

        self.backend = self._load(backend_name, model_id, max_tok)

        self.pub_label = rospy.Publisher("/vlm/scene_label", String, queue_size=10)
        self.pub_debug = rospy.Publisher("/vlm/debug",       String, queue_size=10)
        rospy.Subscriber("/yolo/detections", String, self._det_cb, queue_size=10)
        rospy.Subscriber(cam_topic, Image, self._img_cb, queue_size=1, buff_size=2**24)

        rospy.loginfo("[vlm_node] backend=%s", backend_name)

    def _load(self, name, model_id, max_tok):
        if name == "mock":
            rospy.loginfo("[vlm_node] using rule-based mock")
            return _MockBackend()
        try:
            b = _PaliGemmaBackend(model_id, max_tok)
            rospy.loginfo("[vlm_node] loaded paligemma")
            return b
        except Exception as e:
            rospy.logwarn("[vlm_node] %s – falling back to mock", e)
            return _MockBackend()

    def _det_cb(self, msg):
        with self._lock:
            self._det = msg.data

    def _img_cb(self, msg):
        if not _CV2 or not self.bridge:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
            with self._lock:
                self._img = frame
        except Exception:
            pass

    def _infer(self):
        now = time.time()
        if now - self._last_t < self.min_dt:
            return
        with self._lock:
            det_json = self._det
            frame    = self._img.copy() if self._img is not None else None

        if det_json is None:
            return

        try:
            dets = json.loads(det_json).get("detections", [])
        except Exception:
            dets = []

        triggered = [d for d in dets if d.get("class") in self.gate_cls]

        if isinstance(self.backend, _MockBackend):
            label = self.backend.query_from_detections(det_json)
            self._last_t = now
            self.pub_label.publish(label)
            self.pub_debug.publish("mock:" + label)
            return

        if not triggered or frame is None:
            self.pub_label.publish("PROCEED")
            return

        self._last_t = now
        best  = max(triggered, key=lambda d: d.get("confidence", 0))
        label = self._query(frame, best)
        rospy.loginfo("[vlm_node] %s @%.1fm → %s", best["class"],
                      best["distance_m"], label)
        self.pub_label.publish(label)
        self.pub_debug.publish(label)

    def _query(self, frame, det):
        cx, cy, bw, bh = det["bbox"]
        h, w = frame.shape[:2]
        p    = self.padding
        x1 = max(0, int(cx - bw/2) - p); y1 = max(0, int(cy - bh/2) - p)
        x2 = min(w, int(cx + bw/2) + p); y2 = min(h, int(cy + bh/2) + p)
        crop = frame[y1:y2, x1:x2]
        if crop.size == 0:
            return "PROCEED"
        prompt = _PROMPT_SIGN if det.get("class") == "stop_sign" else _PROMPT_PERSON
        try:
            raw = self.backend.query(crop, prompt)
        except Exception as e:
            rospy.logwarn_throttle(5, "[vlm_node] query error: %s", e)
            return "PROCEED"
        lower = raw.lower().strip().split()[0] if raw.strip() else ""
        return _LABEL_MAP.get(lower, "PROCEED")

    def spin(self):
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            self._infer()
            rate.sleep()


if __name__ == "__main__":
    VlmNodeRos1().spin()
