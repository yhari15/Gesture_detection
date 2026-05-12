#!/usr/bin/env python3
"""
vlm_node.py  –  CS588 Team 6, Frank's contribution (ROS2 wrapper)
──────────────────────────────────────────────────────────────────
Vision-Language Model node. Receives YOLO detections and a camera
image; crops the region of interest and queries a VLM to classify
the scene as STOP | SLOW | YIELD | PROCEED.

Supported backends (priority order)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
  1. PaliGemma 2   (google/paligemma2-3b-ft-docci-448)  – primary
  2. moondream2    (vikhyatk/moondream2)                 – Python ≥ 3.9
  3. Rule-based mock (no GPU, no model download required)

Subscriptions
~~~~~~~~~~~~~
  /yolo/detections  (std_msgs/String)  JSON from yolo_node
  ~camera_topic     (sensor_msgs/Image)

Publications
~~~~~~~~~~~~
  /vlm/scene_label  (std_msgs/String)  STOP | SLOW | YIELD | PROCEED
  /vlm/debug        (std_msgs/String)  raw VLM response for logging

ROS Parameters
~~~~~~~~~~~~~~
  camera_topic  : camera image topic               [/zed2/zed_node/rgb/image_rect_color]
  backend       : paligemma | moondream | mock     [paligemma]
  model_id      : HuggingFace model id or path     [google/paligemma2-3b-ft-docci-448]
  max_new_tokens: limit VLM output length          [5]
  crop_padding  : pixels to add around YOLO bbox   [20]
  gate_classes  : only run VLM when these present  [person,stop_sign,bicycle]
  publish_rate  : max VLM queries per second       [2.0]
"""

import json
import time
import threading
from typing import Optional, Dict, Any

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image

try:
    from cv_bridge import CvBridge
    import cv2
    _CV2 = True
except ImportError:
    _CV2 = False


# ── VLM backends ───────────────────────────────────────────────────────────────

class _PaliGemmaBackend:
    def __init__(self, model_id: str, max_new_tokens: int):
        from transformers import PaliGemmaForConditionalGeneration, PaliGemmaProcessor
        import torch
        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        self.processor = PaliGemmaProcessor.from_pretrained(model_id)
        self.model = PaliGemmaForConditionalGeneration.from_pretrained(
            model_id,
            torch_dtype=torch.bfloat16 if self.device == "cuda" else torch.float32,
            device_map=self.device,
        ).eval()
        self.max_new_tokens = max_new_tokens

    def query(self, image_rgb: np.ndarray, prompt: str) -> str:
        from PIL import Image as PILImage
        import torch
        pil = PILImage.fromarray(image_rgb)
        inputs = self.processor(text=prompt, images=pil, return_tensors="pt").to(self.device)
        with torch.no_grad():
            out = self.model.generate(**inputs, max_new_tokens=self.max_new_tokens)
        decoded = self.processor.decode(out[0], skip_special_tokens=True)
        return decoded.strip()


class _MoondreamBackend:
    def __init__(self, model_id: str, max_new_tokens: int):
        from transformers import AutoModelForCausalLM, AutoTokenizer
        import torch
        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        self.tokenizer = AutoTokenizer.from_pretrained(model_id, trust_remote_code=True)
        self.model = AutoModelForCausalLM.from_pretrained(
            model_id, trust_remote_code=True,
            torch_dtype=torch.float16 if self.device == "cuda" else torch.float32,
        ).to(self.device).eval()
        self.max_new_tokens = max_new_tokens

    def query(self, image_rgb: np.ndarray, prompt: str) -> str:
        from PIL import Image as PILImage
        pil = PILImage.fromarray(image_rgb)
        enc = self.model.encode_image(pil)
        return self.model.answer_question(enc, prompt, self.tokenizer)


class _MockBackend:
    """Rule-based fallback: infers label from YOLO JSON without a real VLM."""

    def query_from_detections(self, det_json: str) -> str:
        try:
            data = json.loads(det_json)
            dets = data.get("detections", [])
        except Exception:
            return "PROCEED"

        for d in dets:
            cls  = d.get("class", "")
            dist = float(d.get("distance_m", 999))
            if cls == "stop_sign":
                return "STOP"
            if cls == "person":
                if dist < 5.0:
                    return "STOP"
                if dist < 12.0:
                    return "SLOW"
        return "PROCEED"

    def query(self, image_rgb: np.ndarray, prompt: str) -> str:
        return "PROCEED"


# ── main node ──────────────────────────────────────────────────────────────────

_PROMPT_PERSON = (
    "Look at this cropped image of a person near a road. "
    "Are they: (A) gesturing STOP with arm raised, "
    "(B) waving to signal SLOW DOWN, "
    "(C) crossing the road so the vehicle should YIELD, "
    "(D) not interfering with traffic – PROCEED? "
    "Reply with exactly one word: STOP SLOW YIELD or PROCEED."
)

_PROMPT_SIGN = (
    "Is this a stop sign? "
    "If yes reply STOP. Otherwise reply PROCEED."
)

_LABEL_MAP = {
    "stop":    "STOP",
    "slow":    "SLOW",
    "yield":   "YIELD",
    "proceed": "PROCEED",
    "a":       "STOP",
    "b":       "SLOW",
    "c":       "YIELD",
    "d":       "PROCEED",
    "yes":     "STOP",
    "no":      "PROCEED",
}


class VlmNode(Node):

    def __init__(self):
        super().__init__("vlm_node")

        self.declare_parameter("camera_topic",
                               "/zed2/zed_node/rgb/image_rect_color")
        self.declare_parameter("backend",        "paligemma")
        self.declare_parameter("model_id",
                               "google/paligemma2-3b-ft-docci-448")
        self.declare_parameter("max_new_tokens", 5)
        self.declare_parameter("crop_padding",   20)
        self.declare_parameter("gate_classes",   "person,stop_sign,bicycle")
        self.declare_parameter("publish_rate",   2.0)

        cam_topic       = self.get_parameter("camera_topic").value
        backend_name    = self.get_parameter("backend").value
        model_id        = self.get_parameter("model_id").value
        max_tok         = self.get_parameter("max_new_tokens").value
        self.padding    = self.get_parameter("crop_padding").value
        gate_str        = self.get_parameter("gate_classes").value
        self.gate_cls   = set(c.strip() for c in gate_str.split(","))
        min_interval    = 1.0 / max(0.1, self.get_parameter("publish_rate").value)

        self.min_interval = min_interval
        self._last_infer  = 0.0
        self._latest_img: Optional[np.ndarray] = None
        self._latest_det: Optional[str]        = None
        self._lock = threading.Lock()

        # ── load backend ──────────────────────────────────────────────────────
        self.backend = self._load_backend(backend_name, model_id, max_tok)

        self.bridge = CvBridge() if _CV2 else None

        # ── pub / sub ─────────────────────────────────────────────────────────
        self.pub_label = self.create_publisher(String, "/vlm/scene_label", 10)
        self.pub_debug = self.create_publisher(String, "/vlm/debug",       10)
        self.create_subscription(String, "/yolo/detections", self._det_cb, 10)
        self.create_subscription(Image,  cam_topic,          self._img_cb,  1)
        self.create_timer(self.min_interval, self._infer_tick)

        self.get_logger().info(f"VLM backend: {backend_name}")

    # ── backend loader ─────────────────────────────────────────────────────────

    def _load_backend(self, name: str, model_id: str, max_tok: int):
        if name == "mock":
            self.get_logger().info("Using rule-based mock VLM")
            return _MockBackend()
        try:
            if name == "moondream":
                b = _MoondreamBackend(model_id, max_tok)
            else:
                b = _PaliGemmaBackend(model_id, max_tok)
            self.get_logger().info(f"Loaded {name} ({model_id})")
            return b
        except Exception as e:
            self.get_logger().error(
                f"Could not load {name}: {e} – falling back to mock"
            )
            return _MockBackend()

    # ── callbacks ──────────────────────────────────────────────────────────────

    def _img_cb(self, msg: Image):
        if not _CV2 or self.bridge is None:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
            with self._lock:
                self._latest_img = frame
        except Exception:
            pass

    def _det_cb(self, msg: String):
        with self._lock:
            self._latest_det = msg.data

    # ── inference tick ─────────────────────────────────────────────────────────

    def _infer_tick(self):
        now = time.time()
        if now - self._last_infer < self.min_interval:
            return

        with self._lock:
            det_json = self._latest_det
            frame    = self._latest_img.copy() if self._latest_img is not None else None

        if det_json is None:
            return

        # Gate: only call VLM if relevant classes detected
        try:
            dets = json.loads(det_json).get("detections", [])
        except Exception:
            dets = []

        triggered = [d for d in dets if d.get("class") in self.gate_cls]

        # Mock backend uses YOLO JSON directly (no image needed)
        if isinstance(self.backend, _MockBackend):
            label = self.backend.query_from_detections(det_json)
            self._last_infer = now
            self.pub_label.publish(String(data=label))
            self.pub_debug.publish(String(data=f"mock:{label}"))
            return

        if not triggered or frame is None:
            self.pub_label.publish(String(data="PROCEED"))
            return

        self._last_infer = now

        # Pick the highest-confidence detection to crop
        best = max(triggered, key=lambda d: d.get("confidence", 0))
        label = self._query_detection(frame, best)

        self.get_logger().info(
            f"VLM [{best['class']} @{best['distance_m']:.1f}m] → {label}"
        )
        self.pub_label.publish(String(data=label))
        self.pub_debug.publish(String(data=label))

    def _query_detection(self, frame: np.ndarray, det: Dict[str, Any]) -> str:
        cx, cy, bw, bh = det["bbox"]
        h, w = frame.shape[:2]
        p = self.padding
        x1 = max(0, int(cx - bw/2) - p)
        y1 = max(0, int(cy - bh/2) - p)
        x2 = min(w, int(cx + bw/2) + p)
        y2 = min(h, int(cy + bh/2) + p)
        crop = frame[y1:y2, x1:x2]
        if crop.size == 0:
            return "PROCEED"

        prompt = _PROMPT_SIGN if det.get("class") == "stop_sign" else _PROMPT_PERSON
        try:
            raw = self.backend.query(crop, prompt)
        except Exception as e:
            self.get_logger().warn(f"VLM query error: {e}", throttle_duration_sec=5)
            return "PROCEED"

        return self._parse_label(raw)

    @staticmethod
    def _parse_label(raw: str) -> str:
        lower = raw.lower().strip().split()[0] if raw.strip() else ""
        return _LABEL_MAP.get(lower, "PROCEED")


def main(args=None):
    rclpy.init(args=args)
    node = VlmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
