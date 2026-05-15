# CS588 Team 6 – Final Project Plan
## VLM-Based Scene Understanding for Autonomous GEM e4

**Members**: Frank Xu (jx37) · Sam Qiu (zijieq2) · Ruize Gao (ruizeg2) · Hariprasad Yuvaraj (yuvaraj5)

---

## 1. Project Goal

Use a Vision-Language Model (VLM) to help the GEM e4 understand its surroundings—
focusing on gestures of construction workers, pedestrians, and cyclists—and translate
that understanding into real-time driving decisions (STOP, SLOW, YIELD, PROCEED).

---

## 2. System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                         GEM e4 Vehicle                          │
│                                                                 │
│  ┌──────────┐   bboxes   ┌──────────┐   scene label  ┌──────┐  │
│  │  YOLO    │──────────▶│   VLM    │───────────────▶│Safety│  │
│  │ (Sam)    │   crops    │ (Frank)  │                 │Layer │  │
│  └──────────┘            └──────────┘                 │(Hari)│  │
│       │                                               └──┬───┘  │
│  Camera/ZED                                             │      │
│                                               action override   │
│                                                         │      │
│  ┌────────────────────────────────────────────────────┐│      │
│  │  State Machine (Sam)  ←──────────────────────────── ┘      │
│  └──────────────────────────┬───────────────────────────────── │
│                             │ next_action_state                 │
│  ┌──────────────────────────▼───────────────────────────────── │
│  │  Frenet Trajectory Planner + Waypoint Controller (Ruize)    │
│  └──────────────────────────┬───────────────────────────────── │
│                             │ /ackermann_cmd                    │
│                    ┌────────▼───────┐                          │
│                    │  PACMod / DBW  │                          │
│                    └────────────────┘                          │
└─────────────────────────────────────────────────────────────────┘
```

---

## 3. Component Breakdown

### 3.1 Perception – YOLO Node (Sam)
**Package**: `gem_ws/src/vehicle_drivers/gem_yolo/`  
**ROS2 topics**:
- Sub: `/zed2/zed_node/rgb/image_rect_color` (sensor_msgs/Image)
- Pub: `/yolo/detections` (std_msgs/String, JSON) — **interim format**; migrate to `vision_msgs/Detection2DArray` once integrated

**Tasks**:
- [ ] Integrate pre-trained YOLOv8 with ZED camera topic in ROS2
- [ ] Detect: person, stop_sign, bicycle
- [ ] Publish bounding boxes + class + estimated distance
- [ ] Implement logic gate: only trigger VLM inference when relevant classes detected

### 3.2 Reasoning – VLM Node (Frank)
**Package**: `gem_ws/src/vehicle_drivers/gem_vlm/`  
**ROS2 topics**:
- Sub: `/yolo/detections` (std_msgs/String, JSON)
- Sub: `/zed2/zed_node/rgb/image_rect_color` (sensor_msgs/Image)
- Pub: `/vlm/scene_label` (std_msgs/String) — STOP | SLOW | YIELD | PROCEED

**Tasks**:
- [ ] Integrate PaliGemma 2 (or moondream2) in ROS2 Python node
- [ ] Crop region of interest from YOLO bbox before VLM inference
- [ ] Parse VLM text output → structured label (max_new_tokens=5 approach)
- [ ] Gate: skip VLM if no detections from YOLO (reduces latency)
- [ ] GPU inference on GEM e4 onboard computer

### 3.3 Safety Layer (Hari)
**Package**: `gem_ws/src/vehicle_drivers/gem_safety/`  
**ROS2 topics**:
- Sub: `/yolo/detections`, `/vlm/scene_label`
- Pub: `/safety/action_override`, `/safety/watchdog_status`, `/safety/ackermann_override`

**Hardcoded rules** (see `safety_layer_node.py`):
| Trigger | Action |
|---------|--------|
| YOLO: stop_sign | STOP |
| YOLO: person, dist < 6 m OR large bbox | STOP |
| YOLO: person visible | SLOW |
| VLM: "STOP" | STOP |
| VLM: "SLOW" | SLOW |
| VLM: "YIELD" | YIELD |
| YOLO silent > 3 s | SLOW (watchdog) |
| VLM silent > 3 s | SLOW (watchdog) |
| Both silent > 3 s | STOP (critical) |

**Tasks**:
- [x] Implement safety_layer_node.py with fusion logic and watchdog
- [ ] Define proper ROS2 message type once YOLO node is integrated
- [ ] Add unit tests (pytest) for each rule
- [ ] Tune thresholds on simulator data
- [ ] Verify latency < 100 ms (perception-to-action)

### 3.4 State Machine + Trajectory Planner (Sam + Ruize)
**Package**: `gem_ws/src/vehicle_drivers/gem_planner/`  
**ROS2 topics**:
- Sub: `/safety/action_override`, GNSS/odometry
- Pub: `/ackermann_cmd` (ackermann_msgs/AckermannDrive)

**Tasks**:
- [ ] State machine: PROCEED → SLOW → YIELD → STOP → PROCEED
- [ ] Frenet coordinate trajectory generator
- [ ] Pure-pursuit waypoint follower (adapt existing `gem_gnss_control`)
- [ ] Respect safety override: if safety says STOP, zero speed immediately

---

## 4. Repository Structure

```
final_project/
├── PROJECT_PLAN.md                     ← this file
├── Team 6 Mid Report-1.pdf
│
├── gem_ws/                             ROS2 workspace (real GEM e4)
│   └── src/
│       ├── basic_launch/               Sensor bring-up (ZED, Ouster, PACMod)
│       ├── hardware_drivers/           Camera/lidar/radar drivers
│       └── vehicle_drivers/
│           ├── gem_gnss_control/       Existing pure-pursuit controller
│           ├── gem_visualization/      RVIZ display
│           ├── gem_safety/             ← NEW: Hari's safety layer (ROS2)
│           ├── gem_yolo/               ← TODO: Sam's YOLO node (ROS2)
│           ├── gem_vlm/                ← TODO: Frank's VLM node (ROS2)
│           └── gem_planner/            ← TODO: Sam+Ruize planner (ROS2)
│
└── POLARIS_GEM_Simulator/              ROS1 (Noetic) + Gazebo Classic
    └── gem_simulator/
        ├── gem_description/            URDF models (e2, e4)
        ├── gem_gazebo/                 Worlds, models, control scripts
        ├── gem_launch/                 Simulator launch files
        └── gem_test_scenarios/         ← NEW: Test scenarios (Hari)
            ├── scenes/                 YAML: objects + agents per scenario
            ├── launch/                 One .launch per scenario
            └── scripts/
                └── mock_perception_publisher.py
```

---

## 5. Test Scenarios (Simulator)

| Scenario | World | Stimulus | Expected Response |
|----------|-------|----------|-------------------|
| `scenario_01_stop_sign` | track1 | Stop sign 20 m ahead | STOP |
| `scenario_02_pedestrian_crossing` | track1 | Pedestrian crosses road | STOP → PROCEED |
| `scenario_03_worker_wave_gesture` | track1 | Worker waving (mock VLM=SLOW) | SLOW |
| `scenario_04_worker_stop_gesture` | track1 | Worker blocks road (mock VLM=STOP) | STOP → PROCEED |
| `scenario_05_circular_loop_mixed` | highbay | All of the above per lap | Multi-step |

Run any scenario:
```bash
roslaunch gem_test_scenarios scenario_01_stop_sign.launch
```

---

## 6. Implementation Timeline

| Week | Target |
|------|--------|
| W1 (now) | Test scenarios + safety layer scaffold ✓ |
| W2 | YOLO node wired to ZED camera; publishes detections |
| W3 | VLM node wired to YOLO crops; publishes scene labels |
| W4 | Pipeline integration: YOLO→VLM→Safety→Planner in sim |
| W5 | Sim evaluation: run scenarios 01-05, fix failures |
| W6 | Transfer to real GEM e4; latency measurement |
| W7 | Final evaluation on real vehicle; report + video |

---

## 7. How to Run – Real Car (ROS2)

```bash
# Terminal 1 – sensors
source install/setup.bash
ros2 launch basic_launch sensor_init.launch.py

# Terminal 2 – PACMod
source install/setup.bash
ros2 launch pacmod2 pacmod2.launch.xml

# Terminal 3 – YOLO
source install/setup.bash
ros2 run gem_yolo yolo_node

# Terminal 4 – VLM
source install/setup.bash
ros2 run gem_vlm vlm_node

# Terminal 5 – Safety layer (Hari)
source install/setup.bash
ros2 run gem_safety safety_layer

# Terminal 6 – Planner
source install/setup.bash
ros2 run gem_planner state_machine
```

---

## 8. How to Run – Simulator (ROS1)

```bash
# Source workspace
source ~/catkin_ws/devel/setup.bash

# Scenario 01 (stop sign)
roslaunch gem_test_scenarios scenario_01_stop_sign.launch

# Scenario 05 (full integration loop)
roslaunch gem_test_scenarios scenario_05_circular_loop_mixed.launch gui:=false
```

---

## 9. Evaluation Metrics

| Metric | Target |
|--------|--------|
| Collision rate | 0 collisions per 10 runs |
| Correct action rate | ≥ 90% zones with correct action |
| Time-to-action (perception → response) | < 500 ms (goal: < 200 ms) |
| Failure rate per loop | ≤ 1 per 10 loops |
| Watchdog false-positive rate | 0 spurious SLOW when both nodes healthy |

---

## 10. Known Limitations / Mitigations

| Limitation | Mitigation |
|------------|------------|
| ROS1 sim ↔ ROS2 real car bridge needed | Use `ros1_bridge` or separate test harness |
| Gazebo Classic: no custom actor animations | `mock_perception_publisher.py` injects gesture signals |
| VLM inference slow on CPU | GPU on GEM e4 computer; PaliGemma 2 with max_new_tokens=5 |
| moondream2 requires Python ≥ 3.9, ROS Noetic uses 3.8 | Use PaliGemma 2 in ROS1; moondream2 only in ROS2 stack |
| ZED camera not available in sim | Use Gazebo camera plugin for sim; ZED SDK for real car |
