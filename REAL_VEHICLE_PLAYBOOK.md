# Real Vehicle Playbook — GEM e4 (ROS2 / Humble)
## CS588 Team 6 · VLM Autonomous Driving Pipeline

> This playbook is the authoritative step-by-step guide for operating the full
> pipeline on the physical GEM e4.  Follow every section in order on first run.
> Each subsequent run can start from **Step 3** once the environment is confirmed.

---

## Table of Contents

1. [Environment & One-Time Setup](#1-environment--one-time-setup)
2. [Pre-Flight Checklist](#2-pre-flight-checklist)
3. [Terminal Layout](#3-terminal-layout)
4. [Step-by-Step Startup](#4-step-by-step-startup)
5. [Launch Mode Reference](#5-launch-mode-reference)
6. [Health Verification After Launch](#6-health-verification-after-launch)
7. [Manual Injection Tests](#7-manual-injection-tests)
8. [Monitoring During a Run](#8-monitoring-during-a-run)
9. [Graceful Shutdown](#9-graceful-shutdown)
10. [Emergency Stop Procedure](#10-emergency-stop-procedure)
11. [Failure Diagnosis](#11-failure-diagnosis)
12. [Evaluation Checklist](#12-evaluation-checklist)

---

## 1. Environment & One-Time Setup

### 1.1 Source files — add to `~/.bashrc` on the vehicle computer

```bash
# ROS2 Humble
source /opt/ros/humble/setup.bash

# Workspace (built at ~/CS588-SP26/CS588-SP26/final_project/gem_ws)
source ~/CS588-SP26/CS588-SP26/final_project/gem_ws/install/setup.bash

# Vehicle identity — MUST match config directory name (e2 or e4)
export VEHICLE_NAME=e4
```

After editing, reload:
```bash
source ~/.bashrc
```

### 1.2 Build the workspace (first time or after code changes)

```bash
cd ~/CS588-SP26/CS588-SP26/final_project/gem_ws

# Build only the pipeline packages (fastest)
colcon build --packages-select gem_safety gem_yolo gem_vlm gem_planner

# Build everything (takes longer, needed if hardware drivers changed)
colcon build

# Always re-source after a build
source install/setup.bash
```

### 1.3 Install Python dependencies (once, on vehicle computer)

```bash
# YOLO
pip install ultralytics

# VLM backends (choose one or both)
pip install transformers accelerate          # PaliGemma 2
pip install transformers einops timm         # moondream2

# Image handling
pip install Pillow opencv-python

# ROS bridge deps
sudo apt install -y ros-humble-ackermann-msgs ros-humble-cv-bridge
```

### 1.4 Download VLM model weights (once, requires internet)

```bash
# PaliGemma 2 (primary — ~7 GB, needs HuggingFace token)
python3 -c "
from transformers import PaliGemmaProcessor, PaliGemmaForConditionalGeneration
PaliGemmaProcessor.from_pretrained('google/paligemma2-3b-ft-docci-448')
PaliGemmaForConditionalGeneration.from_pretrained('google/paligemma2-3b-ft-docci-448')
print('Downloaded.')
"

# moondream2 (alternative — lighter)
python3 -c "
from transformers import AutoModelForCausalLM, AutoTokenizer
AutoTokenizer.from_pretrained('vikhyatk/moondream2', trust_remote_code=True)
AutoModelForCausalLM.from_pretrained('vikhyatk/moondream2', trust_remote_code=True)
print('Downloaded.')
"
```

---

## 2. Pre-Flight Checklist

Complete before every run. ✓ each item physically.

### Physical / Hardware

- [ ] E-stop button is accessible and tested (press + release confirms PACMod disables/enables)
- [ ] All joystick axes are centred, no buttons stuck
- [ ] ZED2 camera power LED on (front-centre mount)
- [ ] Ouster LiDAR spinning (audible hum, orange ring)
- [ ] Septentrio GNSS antenna has clear sky view (no overhead obstruction)
- [ ] Vehicle CAN bus connected (SocketCAN USB dongle seated)
- [ ] Onboard computer is powered; SSH or monitor accessible
- [ ] Waypoint CSV file is on the vehicle at the correct path (note the path)
- [ ] Area is clear of pedestrians and vehicles

### Software

```bash
# Check ROS2 daemon is running
ros2 doctor

# Verify VEHICLE_NAME is set correctly
echo $VEHICLE_NAME        # should print: e4

# Confirm workspace is sourced
ros2 pkg list | grep gem  # should show gem_safety, gem_yolo, gem_vlm, gem_planner

# Check CAN interface is up
ip link show can0          # should show: UP RUNNING

# Check GPU is visible (if using VLM with GPU)
nvidia-smi                 # should list the GPU
```

---

## 3. Terminal Layout

Open **6 terminals** (or tmux panes) and label them:

| Terminal | Purpose |
|----------|---------|
| T1 | Sensors |
| T2 | PACMod |
| T3 | Pipeline (YOLO + VLM + Safety + Planner) |
| T4 | Monitor — action overrides |
| T5 | Monitor — watchdog + FSM state |
| T6 | Spare / manual injection |

In **every** terminal:
```bash
source /opt/ros/humble/setup.bash
source ~/CS588-SP26/CS588-SP26/final_project/gem_ws/install/setup.bash
export VEHICLE_NAME=e4
```

---

## 4. Step-by-Step Startup

### T1 — Sensors (start first, wait for all sensors to show ACTIVE)

```bash
ros2 launch basic_launch sensor_init.launch.py vehicle_name:=e4
```

**Wait for these log lines before proceeding:**
```
os_driver is active. Launching Lucid corner cameras...
[septentrio_gnss_driver]: INS initialized
[zed_wrapper]: ZED Camera opened successfully
```

Typical wait time: **20–40 seconds**.

### T2 — PACMod / Drive-by-Wire

```bash
ros2 launch pacmod2 pacmod2.launch.xml
```

**Expected output:**
```
[pacmod2]: PACMod system enabled
```

> If PACMod fails to start, check CAN bus: `candump can0` should show traffic.

### T3 — Main Pipeline

Choose exactly **one** of the launch modes from [Section 5](#5-launch-mode-reference).

Most common first run (YOLO-only, safest):
```bash
ros2 launch gem_planner full_pipeline.launch.py \
  use_vlm:=false \
  waypoint_mode:=cartesian \
  waypoint_file:=/path/to/your/track.csv
```

**Wait for these log lines:**
```
[yolo_node]: Subscribed to /zed2/zed_node/rgb/image_rect_color
[yolo_node]: YOLOv8 loaded: yolov8m.pt          # or "mock mode" if ultralytics missing
[safety_layer_node]: safety_layer_node started (use_vlm=False)
[state_machine_node]: state_machine_node started
[trajectory_planner_node]: Loaded N waypoints (mode=cartesian)
[trajectory_planner_node]: trajectory_planner_node started
```

### T4 — Monitor Action Overrides (open immediately after T3)

```bash
ros2 topic echo /safety/action_override
```

**Expected (healthy, no obstacles):** `data: PROCEED` repeating at ~10 Hz.

### T5 — Monitor Watchdog + FSM

```bash
ros2 topic echo /safety/watchdog_status &
ros2 topic echo /state_machine/state
```

**Expected:** `watchdog: OK`, `state: PROCEED`.

### T6 — Spare / Joystick (optional)

```bash
# Enable joystick manual override (keep a hand on it during first runs)
ros2 launch basic_launch dbw_joystick.launch.py
```

---

## 5. Launch Mode Reference

All modes use `ros2 launch gem_planner full_pipeline.launch.py` with different arguments.

### Mode A — YOLO-Only (recommended for initial tests)

No VLM, no GPU required. Safety decisions from YOLO geometry only.

```bash
ros2 launch gem_planner full_pipeline.launch.py \
  use_vlm:=false \
  waypoint_mode:=cartesian \
  waypoint_file:=/absolute/path/to/track.csv \
  vehicle_name:=gem_e4
```

Safety actions available: R1 stop_sign→STOP, R2/R3 person close→STOP, R4 person far→SLOW, R8 YOLO silent→SLOW.

### Mode B — Mock VLM (rule-based, no GPU, full topic graph active)

VLM node runs but derives its output from YOLO distances — no neural network, no model download.
Use this to exercise the complete pub/sub graph before enabling a real model.

```bash
ros2 launch gem_planner full_pipeline.launch.py \
  vlm_backend:=mock \
  waypoint_mode:=cartesian \
  waypoint_file:=/absolute/path/to/track.csv
```

### Mode C — Full VLM with PaliGemma 2 (production)

Requires GPU and model weights downloaded (see Section 1.4).

```bash
ros2 launch gem_planner full_pipeline.launch.py \
  use_vlm:=true \
  vlm_backend:=paligemma \
  vlm_model:=google/paligemma2-3b-ft-docci-448 \
  waypoint_mode:=cartesian \
  waypoint_file:=/absolute/path/to/track.csv
```

Expect VLM inference to take **0.2–1.0 s** per frame on GPU (rate-limited to 2 Hz by default).

### Mode D — Full VLM with moondream2 (lighter alternative)

```bash
ros2 launch gem_planner full_pipeline.launch.py \
  use_vlm:=true \
  vlm_backend:=moondream \
  vlm_model:=vikhyatk/moondream2 \
  waypoint_mode:=cartesian \
  waypoint_file:=/absolute/path/to/track.csv
```

### Mode E — Oval fallback (no CSV, indoor/lab use)

Uses a hard-coded 200-point oval. No waypoint file required.

```bash
ros2 launch gem_planner full_pipeline.launch.py \
  use_vlm:=false \
  waypoint_mode:=oval_sim
```

---

## 6. Health Verification After Launch

Run these checks in T6 **before moving the vehicle**.

### 6.1 All nodes present

```bash
ros2 node list
```

Expected (YOLO-only mode):
```
/yolo_node
/safety_layer_node
/state_machine_node
/trajectory_planner_node
```

Expected (full VLM mode — adds):
```
/vlm_node
```

### 6.2 Topics are publishing

```bash
ros2 topic hz /yolo/detections          # expect ~10–30 Hz
ros2 topic hz /safety/action_override   # expect ~10 Hz
ros2 topic hz /state_machine/state      # expect ~10 Hz
ros2 topic hz /ackermann_cmd            # expect ~10 Hz
```

If VLM is running:
```bash
ros2 topic hz /vlm/scene_label          # expect ~2 Hz
```

### 6.3 Watchdog is OK

```bash
ros2 topic echo /safety/watchdog_status --once
```

Must print `data: OK` (or `data: OK` for YOLO-only mode — VLM column is bypassed).

### 6.4 GNSS lock confirmed

```bash
ros2 topic echo /localization/pose --once
```

Position values should be non-zero and stable.

### 6.5 Ackermann commands flowing

```bash
ros2 topic echo /ackermann_cmd --once
```

Should show `speed: 0.0` (vehicle is stopped), `steering_angle: <some value>`.

### 6.6 No unexpected STOP/SLOW overrides

```bash
ros2 topic echo /safety/action_override --once
```

Must print `data: PROCEED` in a clear area. If it shows STOP or SLOW with nothing in front, diagnose before moving (see Section 11).

---

## 7. Manual Injection Tests

Use these in T6 to verify safety logic without needing actual obstacles.
Run with the vehicle **stationary**.

### 7.1 Inject a stop sign detection

```bash
ros2 topic pub --once /yolo/detections std_msgs/String \
  "data: '{\"detections\":[{\"class\":\"stop_sign\",\"confidence\":0.95,\"distance_m\":18.0,\"bbox\":[320,240,80,80]}],\"stamp\":0}'"
```

**Expected:** `/safety/action_override` → `STOP`, `/safety/watchdog_status` → `OK`.

### 7.2 Inject a close person (< 6 m)

```bash
ros2 topic pub --once /yolo/detections std_msgs/String \
  "data: '{\"detections\":[{\"class\":\"person\",\"confidence\":0.90,\"distance_m\":4.5,\"bbox\":[320,240,80,160]}],\"stamp\":0}'"
```

**Expected:** `/safety/action_override` → `STOP`.

### 7.3 Inject a far person (should only SLOW)

```bash
ros2 topic pub --once /yolo/detections std_msgs/String \
  "data: '{\"detections\":[{\"class\":\"person\",\"confidence\":0.85,\"distance_m\":10.0,\"bbox\":[320,240,40,80]}],\"stamp\":0}'"
```

**Expected:** `/safety/action_override` → `SLOW`.

### 7.4 Inject a VLM STOP label (only valid in VLM mode)

```bash
ros2 topic pub --once /vlm/scene_label std_msgs/String "data: 'STOP'"
```

**Expected:** `/safety/action_override` → `STOP`.

### 7.5 Clear all detections (restore PROCEED)

```bash
ros2 topic pub --once /yolo/detections std_msgs/String \
  "data: '{\"detections\":[],\"stamp\":0}'"
ros2 topic pub --once /vlm/scene_label std_msgs/String "data: 'PROCEED'"
```

**Expected:** `/safety/action_override` → `PROCEED` after `downgrade_hold_s` (1.5 s).

### 7.6 Simulate YOLO node failure (watchdog test)

Stop publishing to `/yolo/detections` for > 3 s (just stop sending — don't run the above).
**Expected after 3 s:** `/safety/watchdog_status` → `DEGRADED_YOLO`, `/safety/action_override` → `SLOW`.

---

## 8. Monitoring During a Run

Keep T4 and T5 visible at all times. Additional monitors to open:

### Full pipeline health at a glance

```bash
# One-liner: show action + watchdog + FSM + ackermann speed side by side
watch -n 0.5 "
  echo '--- Safety Action ---'; ros2 topic echo /safety/action_override --once 2>/dev/null
  echo '--- Watchdog      ---'; ros2 topic echo /safety/watchdog_status --once 2>/dev/null
  echo '--- FSM State     ---'; ros2 topic echo /state_machine/state    --once 2>/dev/null
  echo '--- Target Speed  ---'; ros2 topic echo /state_machine/target_speed --once 2>/dev/null
"
```

### VLM debug (when VLM is running)

```bash
ros2 topic echo /vlm/debug    # raw model text before parsing, e.g. "STOP" or "person gesturing stop"
```

### YOLO bounding box viewer

In RViz: add an **Image** display → topic `/yolo/annotated_image`.

### Latency measurement (perception → action)

```bash
# Compare timestamps: yolo publish vs safety publish
ros2 topic echo /yolo/detections | grep stamp &
ros2 topic echo /safety/action_override
```

Target: < 200 ms end-to-end.

---

## 9. Graceful Shutdown

Always shut down in reverse startup order.

```bash
# T3: Ctrl-C on the pipeline launch
# T2: Ctrl-C on PACMod
# T1: Ctrl-C on sensors

# Then clean up any lingering ROS2 processes:
ros2 daemon stop
pkill -f "ros2 launch"
pkill -f "ros2 run"
```

---

## 10. Emergency Stop Procedure

**Priority 1 — Physical E-Stop** (always fastest):
- Press the red E-stop mushroom button on the vehicle.
- PACMod cuts throttle and steering immediately.
- Press again or twist to release.

**Priority 2 — Software override via CLI:**
```bash
ros2 topic pub -r 10 /vlm/scene_label std_msgs/String "data: 'STOP'" &
ros2 topic pub -r 10 /yolo/detections std_msgs/String \
  "data: '{\"detections\":[{\"class\":\"stop_sign\",\"confidence\":1.0,\"distance_m\":1.0,\"bbox\":[0,0,1000,1000]}],\"stamp\":0}'"
```

This forces the safety layer to emit STOP at 10 Hz.

**Priority 3 — Kill the planner node:**
```bash
ros2 node kill /trajectory_planner_node
```

After any emergency stop, **do not restart** until the cause is understood and cleared.

---

## 11. Failure Diagnosis

### "Vehicle immediately goes SLOW after launch"

```bash
ros2 topic echo /safety/watchdog_status
```

- `DEGRADED_YOLO` → YOLO node not publishing. Check: `ros2 topic hz /yolo/detections`. If 0 Hz, check camera topic: `ros2 topic hz /zed2/zed_node/rgb/image_rect_color`.
- `DEGRADED_VLM` → VLM node not publishing. If running YOLO-only mode, confirm `use_vlm:=false` was passed. If using VLM mode, check `ros2 node list` for `/vlm_node`.

### "YOLO running in mock mode (empty detections)"

Log line: `ultralytics not installed – running in mock mode`
Fix: `pip install ultralytics` then restart the pipeline.

### "VLM fell back to mock"

Log line: `Could not load paligemma: ... – falling back to mock`
Most common causes:
- Model weights not downloaded → re-run Section 1.4.
- CUDA out of memory → reduce `max_new_tokens` or switch to `backend:=mock`.

### "trajectory_planner_node: using oval_sim fallback"

Log line: `waypoint_file not found – falling back to oval_sim`
Fix: pass an absolute path that exists on disk: `waypoint_file:=/absolute/path/to/track.csv`.

### "No ackermann_cmd publishing"

- Check `_ACKERMANN` flag: `ros2 node info /trajectory_planner_node` — look for `/ackermann_cmd` in publications.
- If missing: `sudo apt install ros-humble-ackermann-msgs && colcon build`.

### "ros2 topic hz shows 0 for /safety/action_override"

Safety node is not running. Check: `ros2 node list | grep safety`. If absent, check T3 launch output for errors.

### "State machine stuck in STOP"

The FSM requires `min_stop_hold_s` (default 2 s) before it will leave STOP. After 2 s it needs a clear signal for `downgrade_hold_s` (1.5 s). Total ~3.5 s is normal. If stuck longer:
```bash
ros2 topic echo /safety/action_override    # is it still STOP?
ros2 topic echo /yolo/detections           # still seeing an obstacle?
```

### "CAN bus error — PACMod won't start"

```bash
# Check CAN interface
ip link show can0
# Reset if needed
sudo ip link set can0 down
sudo ip link set can0 up type can bitrate 500000
candump can0    # should show traffic when PACMod is on
```

---

## 12. Evaluation Checklist

Run after every test session. Record in your lab notebook.

### Per-scenario pass/fail

| Test | Expected Action | Actual Action | Pass? | Notes |
|------|----------------|---------------|-------|-------|
| Stop sign @ 20 m | STOP within 20 m | | | |
| Person @ 4 m | STOP | | | |
| Person @ 10 m | SLOW | | | |
| Person @ 4 m → cleared | STOP → PROCEED (after ~3.5 s) | | | |
| VLM "SLOW" injected | SLOW | | | |
| VLM "STOP" injected | STOP | | | |
| YOLO silent 4 s | SLOW (watchdog) | | | |
| Both silent 4 s | STOP (watchdog) | | | |
| Clear road | PROCEED | | | |

### Metrics to record

| Metric | Target | Measured |
|--------|--------|----------|
| Collisions per 10 runs | 0 | |
| Correct action rate | ≥ 90% | |
| Perception → action latency | < 200 ms | |
| Watchdog false SLOW (both healthy) | 0 | |
| VLM inference time (GPU) | < 500 ms | |
