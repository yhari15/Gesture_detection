# CS588 Team 6 – Project Runbook
## VLM-Based Scene Understanding for Autonomous GEM e4

**Members**: Frank Xu (jx37) · Sam Qiu (zijieq2) · Ruize Gao (ruizeg2) · Hariprasad Yuvaraj (yuvaraj5)

---

## Companion Documents

| Document | Purpose |
|----------|---------|
| **This file** | Architecture, implementation status, parameter reference |
| [REAL_VEHICLE_PLAYBOOK.md](REAL_VEHICLE_PLAYBOOK.md) | Step-by-step operator guide for the physical GEM e4 (pre-flight, startup, injection tests, E-stop, evaluation) |
| [SIMULATOR_PLAYBOOK.md](SIMULATOR_PLAYBOOK.md) | Step-by-step guide for all 5 Gazebo test scenarios (ROS1 Noetic, mock perception, pass/fail criteria) |

---

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [System Architecture](#2-system-architecture)
3. [What Has Been Implemented](#3-what-has-been-implemented)
4. [Repository Structure](#4-repository-structure)
5. [Build & Verification Status](#5-build--verification-status)
6. [Building the Workspace](#6-building-the-workspace)
7. [Running on the Real GEM e4 (ROS2)](#7-running-on-the-real-gem-e4-ros2)
8. [Launch Configurations](#8-launch-configurations)
9. [Monitoring & Debugging](#9-monitoring--debugging)
10. [Simulator Testing (ROS1 / Gazebo)](#10-simulator-testing-ros1--gazebo)
11. [Safety Rules Reference](#11-safety-rules-reference)
12. [ROS2 Topic Reference](#12-ros2-topic-reference)
13. [Tunable Parameters](#13-tunable-parameters)
14. [Known Issues & Workarounds](#14-known-issues--workarounds)

---

## 1. Project Overview

Use a Vision-Language Model (VLM) to help the GEM e4 understand its surroundings — focusing on gestures of construction workers, pedestrians, and cyclists — and translate that understanding into real-time driving decisions (`STOP`, `SLOW`, `YIELD`, `PROCEED`).

The pipeline runs entirely on the vehicle's onboard computer:

```
Camera/ZED  →  YOLO (detection)  →  VLM (reasoning)  →  Safety Layer  →  Planner  →  PACMod
```

---

## 2. System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                         GEM e4 Vehicle                          │
│                                                                 │
│  ┌──────────┐   bboxes   ┌──────────┐   scene label  ┌──────┐  │
│  │  YOLO    │──────────▶│   VLM    │───────────────▶│Safety│  │
│  │  (Sam)   │   crops    │  (Frank) │                 │ Layer│  │
│  └──────────┘            └──────────┘                 │ (Hari│  │
│       │                                               └──┬───┘  │
│  Camera/ZED                                             │      │
│                                               action override   │
│                                                         │      │
│  ┌────────────────────────────────────────────────────┐│      │
│  │  State Machine (Sam)  ◀──────────────────────────── ┘      │
│  └──────────────────────────┬───────────────────────────────── │
│                             │ target_speed                      │
│  ┌──────────────────────────▼───────────────────────────────── │
│  │  Frenet Trajectory Planner + Pure Pursuit (Ruize)           │
│  └──────────────────────────┬───────────────────────────────── │
│                             │ /ackermann_cmd                    │
│                    ┌────────▼───────┐                          │
│                    │  PACMod / DBW  │                          │
│                    └────────────────┘                          │
└─────────────────────────────────────────────────────────────────┘
```

---

## 3. What Has Been Implemented

### 3.1 gem_yolo — YOLO Detection Node (Sam)

**File**: `gem_ws/src/vehicle_drivers/gem_yolo/gem_yolo/yolo_node.py`

- Subscribes to ZED camera topic and runs YOLOv8 inference.
- Detects: `person`, `bicycle`, `car`, `stop_sign` (COCO indices 0, 1, 2, 11).
- Estimates distance via pinhole model: `dist = (real_height * focal_length) / bbox_height_px`.
- Publishes JSON detections to `/yolo/detections`.
- Publishes annotated debug image to `/yolo/annotated_image`.
- **Graceful degradation**: if `ultralytics` is not installed or model load fails, publishes empty detections so downstream nodes keep running.

### 3.2 gem_vlm — VLM Reasoning Node (Frank)

**File**: `gem_ws/src/vehicle_drivers/gem_vlm/gem_vlm/vlm_node.py`

- Receives YOLO detections + raw camera frames; crops the region of interest around the best detection and queries a VLM.
- **Backend priority** (auto-selected or set via parameter):
  1. **PaliGemma 2** (`google/paligemma2-3b-ft-docci-448`) — primary, GPU recommended
  2. **moondream2** (`vikhyatk/moondream2`) — alternative, Python ≥ 3.9
  3. **Rule-based mock** — no GPU, no model download; derives label from YOLO JSON alone
- Gating: only calls VLM when `person`, `stop_sign`, or `bicycle` are detected.
- Rate-limited to 2 Hz by default to manage GPU load.
- Publishes: `/vlm/scene_label` (`STOP | SLOW | YIELD | PROCEED`) and `/vlm/debug` (raw model output).

### 3.3 gem_safety — Safety Layer (Hari)

**File**: `gem_ws/src/vehicle_drivers/gem_safety/gem_safety/safety_layer_node.py`

- Fuses YOLO detections and VLM scene labels into a single action override.
- Runs a **watchdog** at 10 Hz — fires `SLOW` if any perception node goes silent > 3 s, `STOP` if both go silent.
- Supports **`use_vlm:=false`** mode to run YOLO-only without VLM watchdog interference.
- Publishes: `/safety/action_override`, `/safety/watchdog_status`, `/safety/ackermann_override`.

### 3.4 gem_planner — State Machine + Trajectory Planner (Sam + Ruize)

**Files**:
- `gem_planner/state_machine_node.py` — FSM translating override → target speed
- `gem_planner/trajectory_planner_node.py` — Frenet planner + pure-pursuit controller
- `gem_planner/frenet_planner.py` — pure Python, ROS-agnostic planner library

**State machine**:
- Upgrades (PROCEED → STOP) are **immediate** (safety-critical).
- Downgrades (STOP → PROCEED) require holding the new action for `downgrade_hold_s` (default 1.5 s), plus a `min_stop_hold_s` (default 2.0 s) of mandatory stop time.

**Frenet planner**:
- Samples lateral quintic + longitudinal cubic polynomials over time horizons 2–4 s.
- Selects minimum-cost feasible trajectory (jerk + lateral deviation + speed error).
- Falls back to direct pure-pursuit on reference waypoints if no feasible trajectory found.

### 3.5 gem_test_scenarios — Simulator Test Scenarios (Hari)

**Location**: `POLARIS_GEM_Simulator/gem_simulator/gem_test_scenarios/`

- 5 ROS1 launch files + a `mock_perception_publisher.py` that injects timed YOLO/VLM signals into the simulator.

| Scenario | What it tests |
|----------|---------------|
| `scenario_01_stop_sign` | Stop sign 20 m ahead → STOP |
| `scenario_02_pedestrian_crossing` | Pedestrian crosses → STOP → PROCEED |
| `scenario_03_worker_wave_gesture` | Worker waving → SLOW |
| `scenario_04_worker_stop_gesture` | Worker blocks road → STOP → PROCEED |
| `scenario_05_circular_loop_mixed` | All of the above per lap |

---

## 4. Repository Structure

```
final_project/
├── RUNBOOK.md                          ← this file
├── PROJECT_PLAN.md                     ← original design doc
├── Team 6 Mid Report-1.pdf
│
├── gem_ws/                             ROS2 workspace (real GEM e4)
│   └── src/
│       ├── basic_launch/               Sensor bring-up launch files
│       │   └── launch/
│       │       ├── sensor_init.launch.py   ← Ouster + ZED + GNSS + cameras
│       │       ├── gnss.launch.py
│       │       ├── dbw_joystick.launch.py
│       │       └── perception/
│       │           ├── zed_camera.launch.py
│       │           ├── ouster_driver.launch.py
│       │           └── corner_cameras.launch.py
│       ├── hardware_drivers/           Camera/lidar/radar vendor drivers
│       └── vehicle_drivers/
│           ├── gem_gnss_control/       Existing pure-pursuit + GNSS controller
│           ├── gem_safety/             Safety layer node (Hari)
│           ├── gem_yolo/               YOLO detection node (Sam)
│           ├── gem_vlm/                VLM reasoning node (Frank)
│           ├── gem_planner/            State machine + Frenet planner (Sam + Ruize)
│           │   ├── launch/
│           │   │   └── full_pipeline.launch.py   ← main launch file
│           │   └── waypoints/          CSV waypoint files go here
│           └── gem_visualization/      RViz display nodes
│
└── POLARIS_GEM_Simulator/              ROS1 (Noetic) + Gazebo Classic
    └── gem_simulator/
        ├── gem_description/            URDF models (e2, e4)
        ├── gem_gazebo/                 Worlds + models
        ├── gem_launch/                 Simulator launch files
        └── gem_test_scenarios/         Test scenario launch + scripts
            ├── scenes/                 YAML object definitions per scenario
            ├── launch/                 One .launch per scenario
            └── scripts/
                └── mock_perception_publisher.py
```

---

## 5. Build & Verification Status

All checks below were run offline (no vehicle, no GPU) on 2026-05-11.

### ROS2 (gem_ws) — colcon build

```
colcon build --packages-select gem_safety gem_yolo gem_vlm gem_planner
```

| Package | Result |
|---------|--------|
| gem_safety | PASS |
| gem_yolo | PASS |
| gem_vlm | PASS |
| gem_planner | PASS |

### Python syntax check (py_compile)

All `.py` files across `gem_ws/src/vehicle_drivers/` and `POLARIS_GEM_Simulator/gem_simulator/` — **35 ROS2 files + 14 ROS1 files — all PASS**.

### ROS2 launch file validation

`ros2 launch gem_planner full_pipeline.launch.py --show-args` parsed correctly.
All 7 arguments resolved including the new `use_vlm` parameter.

### ROS1 launch XML validation

All 5 scenario `.launch` files are well-formed XML (validated with `xml.etree.ElementTree`).

### All `package.xml` files

All 8 ROS2 package.xml files are well-formed XML — PASS.

### Logic unit tests (no ROS required)

```
frenet_planner.py:
  generate_oval_waypoints    PASS  (200 pts, length 84.5 m)
  ReferencePath build         PASS
  nearest_index               PASS
  cartesian_to_frenet         PASS
  frenet_to_cartesian         PASS  (round-trip error 0.0000 m)
  FrenetPlanner.plan          PASS  (36 pts, cost 35.466)
  pure_pursuit                PASS  (steer 0.5 rad clamped correctly)
  plan at speed=0             PASS  (returns trajectory)

safety_layer_node.py (R1–R10 rules):
  stop_sign → STOP            PASS
  person < 6m → STOP          PASS
  person large bbox → STOP    PASS
  person far → SLOW           PASS
  empty detections → PROCEED  PASS
  no detections key → PROCEED PASS
  car only → PROCEED          PASS
  stop_sign + person far      PASS  (stop_sign wins)

state_machine_node.py transitions:
  PROCEED + STOP → STOP       PASS  (immediate)
  SLOW + STOP → STOP          PASS  (immediate)
  STOP < min_hold, PROCEED → STOP  PASS
  STOP ≥ min_hold, PROCEED → PROCEED  PASS
  SLOW + PROCEED short → SLOW PASS
  SLOW + PROCEED long → PROCEED  PASS
  PROCEED + SLOW → SLOW       PASS  (immediate)
  PROCEED + YIELD → YIELD     PASS  (immediate)
```

### What cannot be verified offline

| Item | Reason | Where to test |
|------|--------|--------------|
| ROS1 catkin build | ROS1 Noetic not installed on this machine | GEM e4 or lab machine with Noetic |
| Runtime topic wiring | Needs running ROS master | Run on vehicle or in simulator |
| YOLO inference | Needs `ultralytics` + camera feed | Run on vehicle |
| VLM inference | Needs model weights + GPU | Run on vehicle |
| PACMod actuator commands | Needs vehicle hardware | Run on vehicle |
| Gazebo physics | Needs Gazebo installed | Run on lab machine |

---

## 6. Building the Workspace

> For a full step-by-step build + environment setup guide see [REAL_VEHICLE_PLAYBOOK.md § 1](REAL_VEHICLE_PLAYBOOK.md).

```bash
# Source ROS2 Humble
source /opt/ros/humble/setup.bash

# Go to workspace root
cd ~/CS588-SP26/CS588-SP26/final_project/gem_ws

# Build only the pipeline packages (fast)
colcon build --packages-select gem_safety gem_yolo gem_vlm gem_planner

# Or build the full workspace (slower, includes hardware drivers)
colcon build

# Source the local install
source install/setup.bash
```

> **Note**: All heavy ML dependencies (`torch`, `transformers`, `ultralytics`, `cv2`) are wrapped in `try/except`. The build always succeeds even without them — nodes fall back to mock mode at runtime.

---

## 7. Running on the Real GEM e4 (ROS2)

> For the full operator procedure (pre-flight, startup sequence, injection tests, E-stop) see [REAL_VEHICLE_PLAYBOOK.md](REAL_VEHICLE_PLAYBOOK.md).

Open a **separate terminal for each step**. Source the workspace in every terminal.

```bash
# In every terminal:
source /opt/ros/humble/setup.bash
source ~/CS588-SP26/CS588-SP26/final_project/gem_ws/install/setup.bash
export VEHICLE_NAME=e4
```

### Step 1 – Bring up sensors

```bash
ros2 launch basic_launch sensor_init.launch.py vehicle_name:=e4
```

This starts: Ouster LiDAR, ZED2 camera, Septentrio GNSS, Lucid corner cameras, RViz.

### Step 2 – PACMod (drive-by-wire)

```bash
ros2 launch pacmod2 pacmod2.launch.xml
```

### Step 3 – Launch the full pipeline

Choose one mode (see [Section 7](#7-launch-configurations)):

```bash
# Full pipeline (YOLO + VLM + Safety + Planner)
ros2 launch gem_planner full_pipeline.launch.py

# YOLO-only (no VLM, safety watchdog ignores VLM)
ros2 launch gem_planner full_pipeline.launch.py use_vlm:=false

# Mock VLM (rule-based, no GPU required)
ros2 launch gem_planner full_pipeline.launch.py vlm_backend:=mock
```

### Step 4 (optional) – Joystick / manual override

```bash
ros2 launch basic_launch dbw_joystick.launch.py
```

---

## 8. Launch Configurations

All options are arguments to `full_pipeline.launch.py`.

### 7.1 Full VLM Pipeline (default)

Uses PaliGemma 2 on GPU. Requires model downloaded to HuggingFace cache.

```bash
ros2 launch gem_planner full_pipeline.launch.py \
  camera_topic:=/zed2/zed_node/rgb/image_rect_color \
  vlm_backend:=paligemma \
  vlm_model:=google/paligemma2-3b-ft-docci-448 \
  waypoint_mode:=cartesian \
  waypoint_file:=/path/to/track.csv \
  vehicle_name:=gem_e4
```

### 7.2 Mock VLM (rule-based, no GPU)

VLM node runs but derives its label from YOLO distances instead of running a neural network. Good for testing the full topic graph without GPU load.

```bash
ros2 launch gem_planner full_pipeline.launch.py \
  vlm_backend:=mock \
  waypoint_file:=/path/to/track.csv
```

### 7.3 YOLO-Only (no VLM node at all)

VLM node is not launched. Safety layer watchdog bypasses VLM health check. All decisions are made from YOLO detections alone.

```bash
ros2 launch gem_planner full_pipeline.launch.py \
  use_vlm:=false \
  waypoint_file:=/path/to/track.csv
```

### 7.4 Oval Simulator Waypoints (no CSV needed)

Uses a hard-coded oval loop centered at `(-17, -18)` for indoor/simulator use.

```bash
ros2 launch gem_planner full_pipeline.launch.py \
  use_vlm:=false \
  waypoint_mode:=oval_sim
```

### 7.5 moondream2 Backend

Alternative VLM backend (lighter weight). Requires Python ≥ 3.9.

```bash
ros2 launch gem_planner full_pipeline.launch.py \
  vlm_backend:=moondream \
  vlm_model:=vikhyatk/moondream2
```

---

## 9. Monitoring & Debugging

### Watch live action overrides

```bash
ros2 topic echo /safety/action_override
```

### Watch watchdog health

```bash
ros2 topic echo /safety/watchdog_status
# Values: OK | DEGRADED_YOLO | DEGRADED_VLM | CRITICAL
```

### Watch FSM state and target speed

```bash
ros2 topic echo /state_machine/state
ros2 topic echo /state_machine/target_speed
```

### Watch VLM output

```bash
ros2 topic echo /vlm/scene_label
ros2 topic echo /vlm/debug         # raw model text before parsing
```

### Watch YOLO detections

```bash
ros2 topic echo /yolo/detections   # JSON payload
```

### Watch the final Ackermann command

```bash
ros2 topic echo /ackermann_cmd
```

### Check which nodes are running

```bash
ros2 node list
```

### Check topic rates (health check)

```bash
ros2 topic hz /yolo/detections
ros2 topic hz /vlm/scene_label
ros2 topic hz /safety/action_override
```

### View annotated YOLO image in RViz

Add an **Image** display in RViz and set the topic to `/yolo/annotated_image`.

### Manually inject a perception signal (for testing)

```bash
# Force safety layer to see a STOP from VLM:
ros2 topic pub --once /vlm/scene_label std_msgs/String "data: 'STOP'"

# Inject a person detection 4 m away:
ros2 topic pub --once /yolo/detections std_msgs/String \
  "data: '{\"detections\":[{\"class\":\"person\",\"confidence\":0.9,\"distance_m\":4.0,\"bbox\":[320,240,80,160]}],\"stamp\":0}'"

# Inject an empty detection (clear):
ros2 topic pub --once /yolo/detections std_msgs/String \
  "data: '{\"detections\":[],\"stamp\":0}'"
```

### Run individual nodes directly (without launch file)

```bash
# Safety layer only (useful for unit testing logic)
ros2 run gem_safety safety_layer --ros-args -p use_vlm:=false

# YOLO node with a different model
ros2 run gem_yolo yolo_node --ros-args -p model:=yolov8n.pt -p confidence:=0.5

# VLM node in mock mode
ros2 run gem_vlm vlm_node --ros-args -p backend:=mock

# State machine only
ros2 run gem_planner state_machine

# Trajectory planner in oval-sim mode
ros2 run gem_planner trajectory_planner --ros-args -p waypoint_mode:=oval_sim
```

---

## 10. Simulator Testing (ROS1 / Gazebo)

> For the full scenario-by-scenario guide with pass/fail criteria see [SIMULATOR_PLAYBOOK.md](SIMULATOR_PLAYBOOK.md).

The simulator stack uses **ROS1 Noetic**. Source it separately from ROS2.

```bash
source ~/catkin_ws/devel/setup.bash
```

### Run a scenario

```bash
# Scenario 01: Stop sign
roslaunch gem_test_scenarios scenario_01_stop_sign.launch

# Scenario 02: Pedestrian crossing
roslaunch gem_test_scenarios scenario_02_pedestrian_crossing.launch

# Scenario 03: Worker wave (mock VLM → SLOW)
roslaunch gem_test_scenarios scenario_03_worker_wave_gesture.launch

# Scenario 04: Worker stop gesture (mock VLM → STOP → PROCEED)
roslaunch gem_test_scenarios scenario_04_worker_stop_gesture.launch

# Scenario 05: Full loop (all of the above per lap)
roslaunch gem_test_scenarios scenario_05_circular_loop_mixed.launch

# Headless (no Gazebo GUI, faster):
roslaunch gem_test_scenarios scenario_05_circular_loop_mixed.launch gui:=false
```

### Run the mock perception publisher standalone

```bash
rosrun gem_test_scenarios mock_perception_publisher.py \
  _scenario_type:=worker_wave \
  _trigger_delay:=3.0 \
  _loop:=true \
  _publish_rate:=2.0
```

Available `scenario_type` values: `stop_sign`, `pedestrian_crossing`, `worker_wave`, `worker_stop`, `circular_loop`.

### Monitor scenario phase

```bash
rostopic echo /test/scenario_phase
rostopic echo /yolo/detections
rostopic echo /vlm/scene_label
```

---

## 11. Safety Rules Reference

The safety layer (`gem_safety`) applies these rules in priority order. **Higher priority wins** (`STOP > SLOW > YIELD > PROCEED`).

| Rule | Trigger | Action |
|------|---------|--------|
| R1 | YOLO detects `stop_sign` | **STOP** |
| R2 | YOLO detects `person`, distance < 6 m | **STOP** |
| R3 | YOLO detects `person`, bbox area > 8000 px² | **STOP** |
| R4 | YOLO detects `person` at any distance | **SLOW** |
| R5 | VLM outputs `"STOP"` | **STOP** |
| R6 | VLM outputs `"SLOW"` | **SLOW** |
| R7 | VLM outputs `"YIELD"` | **YIELD** |
| R8 | YOLO silent > 3 s | **SLOW** (watchdog) |
| R9 | VLM silent > 3 s (only if `use_vlm:=true`) | **SLOW** (watchdog) |
| R10 | Both YOLO + VLM silent > 3 s | **STOP** (critical) |

---

## 12. ROS2 Topic Reference

| Topic | Type | Direction | Publisher | Description |
|-------|------|-----------|-----------|-------------|
| `/zed2/zed_node/rgb/image_rect_color` | `sensor_msgs/Image` | in | ZED driver | Camera frames |
| `/yolo/detections` | `std_msgs/String` | out | gem_yolo | JSON detection list |
| `/yolo/annotated_image` | `sensor_msgs/Image` | out | gem_yolo | Debug visualization |
| `/vlm/scene_label` | `std_msgs/String` | out | gem_vlm | `STOP\|SLOW\|YIELD\|PROCEED` |
| `/vlm/debug` | `std_msgs/String` | out | gem_vlm | Raw VLM text output |
| `/safety/action_override` | `std_msgs/String` | out | gem_safety | Fused action command |
| `/safety/watchdog_status` | `std_msgs/String` | out | gem_safety | `OK\|DEGRADED_YOLO\|DEGRADED_VLM\|CRITICAL` |
| `/safety/ackermann_override` | `ackermann_msgs/AckermannDrive` | out | gem_safety | Speed override |
| `/state_machine/state` | `std_msgs/String` | out | gem_planner | Current FSM state |
| `/state_machine/target_speed` | `std_msgs/Float32` | out | gem_planner | Target speed for planner |
| `/ackermann_cmd` | `ackermann_msgs/AckermannDrive` | out | gem_planner | Final steering + speed |
| `/localization/pose` | `geometry_msgs/PoseStamped` | in | GNSS driver | Vehicle pose (real car) |
| `/gazebo/model_states` | `gazebo_msgs/ModelStates` | in | Gazebo | Vehicle pose (simulator) |

---

## 13. Tunable Parameters

### gem_safety

| Parameter | Default | Description |
|-----------|---------|-------------|
| `use_vlm` | `true` | Set `false` to bypass VLM watchdog and VLM fusion |

Constants in `safety_layer_node.py` (edit to tune):

| Constant | Default | Description |
|----------|---------|-------------|
| `WATCHDOG_TIMEOUT` | `3.0` s | Silence before watchdog fires |
| `CLOSE_DIST` | `6.0` m | Person closer than this → STOP |
| `AREA_THRESH` | `8000` px² | Large bbox → person dangerously close |
| `SLOW_SPEED` | `1.0` m/s | Speed published when action = SLOW |
| `YIELD_SPEED` | `0.5` m/s | Speed published when action = YIELD |

### gem_yolo

| Parameter | Default | Description |
|-----------|---------|-------------|
| `camera_topic` | `/zed2/zed_node/rgb/image_rect_color` | Input image topic |
| `model` | `yolov8m.pt` | YOLOv8 model file |
| `confidence` | `0.45` | Detection confidence threshold |
| `image_h` / `image_w` | `720` / `1152` | Frame size for focal length calc |
| `hfov_rad` | `1.5708` | Camera horizontal FoV (rad) |
| `publish_vis` | `true` | Publish annotated image |

### gem_vlm

| Parameter | Default | Description |
|-----------|---------|-------------|
| `camera_topic` | `/zed2/zed_node/rgb/image_rect_color` | Input image topic |
| `backend` | `paligemma` | `paligemma \| moondream \| mock` |
| `model_id` | `google/paligemma2-3b-ft-docci-448` | HuggingFace model ID or local path |
| `max_new_tokens` | `5` | Limit VLM output length (keep inference fast) |
| `crop_padding` | `20` | Extra pixels around YOLO bbox when cropping |
| `gate_classes` | `person,stop_sign,bicycle` | Only trigger VLM for these classes |
| `publish_rate` | `2.0` | Max VLM queries per second |

### gem_planner – State Machine

| Parameter | Default | Description |
|-----------|---------|-------------|
| `speed_proceed` | `2.5` m/s | Speed in PROCEED state |
| `speed_slow` | `1.0` m/s | Speed in SLOW state |
| `speed_yield` | `0.5` m/s | Speed in YIELD state |
| `speed_stop` | `0.0` m/s | Speed in STOP state |
| `min_stop_hold_s` | `2.0` s | Min time to hold STOP before re-evaluating |
| `downgrade_hold_s` | `1.5` s | Action must persist this long to allow downgrade |

### gem_planner – Trajectory Planner

| Parameter | Default | Description |
|-----------|---------|-------------|
| `waypoint_mode` | `cartesian` | `cartesian \| gps \| oval_sim` |
| `waypoint_file` | `""` | Path to CSV file (x,y columns, no header) |
| `vehicle_name` | `gem_e4` | Gazebo model name for simulator pose |
| `wheelbase` | `1.75` m | Vehicle wheelbase |
| `lookahead_base` | `3.0` m | Pure-pursuit base lookahead distance |
| `lookahead_gain` | `0.5` | Lookahead scales with speed: `base + gain * speed` |
| `max_steer` | `0.5` rad | Maximum steering angle clamp |
| `plan_rate_hz` | `10.0` Hz | Planning and control loop frequency |

---

## 14. Known Issues & Workarounds

| Issue | Cause | Workaround |
|-------|-------|------------|
| Vehicle immediately SLOW after launch | VLM watchdog fires before VLM node is ready | Use `vlm_backend:=mock` or `use_vlm:=false` |
| VLM inference very slow | Running on CPU | Ensure CUDA is available; or use `backend:=mock` |
| `ultralytics` not found | Not installed in ROS env | `pip install ultralytics`; YOLO falls back to mock (empty detections) |
| No joystick found at VLM node startup | GNSS control node imports pygame | Only relevant to `gem_gnss_control`, not the VLM pipeline |
| `ackermann_msgs` import error | Package not installed | `sudo apt install ros-humble-ackermann-msgs` |
| Planner uses oval fallback | `waypoint_file` path wrong or empty | Pass absolute path; verify file exists |
| ROS1/ROS2 topic bridge needed | Simulator is ROS1; real car is ROS2 | Use `ros1_bridge` or test separately |
