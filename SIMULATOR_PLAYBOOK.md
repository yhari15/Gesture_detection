# Simulator Playbook — POLARIS GEM Gazebo (ROS1 Noetic)
## CS588 Team 6 · VLM Autonomous Driving Pipeline

> This playbook covers running and testing the pipeline in the Gazebo Classic
> simulator.  The simulator stack uses **ROS1 Noetic** — keep it completely
> separate from the ROS2 real-car environment (never source both in the same
> terminal).

---

## Table of Contents

1. [Prerequisites & Environment](#1-prerequisites--environment)
2. [Workspace Build (ROS1)](#2-workspace-build-ros1)
3. [Simulator Architecture](#3-simulator-architecture)
4. [Scenario Quick Reference](#4-scenario-quick-reference)
5. [Running Each Scenario — Step by Step](#5-running-each-scenario--step-by-step)
6. [Running Individual Pipeline Nodes in Sim](#6-running-individual-pipeline-nodes-in-sim)
7. [Mock Perception Publisher — Full Reference](#7-mock-perception-publisher--full-reference)
8. [What to Monitor & Expected Behavior](#8-what-to-monitor--expected-behavior)
9. [Pass / Fail Criteria Per Scenario](#9-pass--fail-criteria-per-scenario)
10. [Headless / CI Mode](#10-headless--ci-mode)
11. [Troubleshooting](#11-troubleshooting)

---

## 1. Prerequisites & Environment

### Required software

| Package | Version | Purpose |
|---------|---------|---------|
| ROS1 Noetic | LTS | ROS master, launch system, rospy |
| Gazebo Classic | 11.x | Physics simulator |
| Python | 3.8 | ROS1 script runtime |
| `ackermann_msgs` | any | AckermannDrive message type |
| `gazebo_ros` | bundled | Gazebo↔ROS bridge |
| `gem_gazebo` | in-repo | Spawn scripts, worlds, sensor sim |

### Source in EVERY terminal (never mix with ROS2)

```bash
source /opt/ros/noetic/setup.bash
source ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/catkin_ws/devel/setup.bash
```

> **Tip**: Add a shell alias so you never accidentally source both:
> ```bash
> alias ros1="source /opt/ros/noetic/setup.bash && \
>   source ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/catkin_ws/devel/setup.bash"
> ```

### Install Python dependencies (simulator-specific)

```bash
# ROS1 Python deps (system Python 3.8)
pip3 install numpy scipy
sudo apt install python3-rospy python3-std-msgs ros-noetic-ackermann-msgs \
                 ros-noetic-gazebo-ros ros-noetic-tf
```

---

## 2. Workspace Build (ROS1)

### 2.1 Create catkin workspace (first time only)

```bash
mkdir -p ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/catkin_ws/src
cd ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/catkin_ws/src

# Symlink the simulator packages into src
ln -s ../../gem_simulator/gem_description  .
ln -s ../../gem_simulator/gem_gazebo       .
ln -s ../../gem_simulator/gem_launch       .
ln -s ../../gem_simulator/gem_perception   .
ln -s ../../gem_simulator/gem_planning     .
ln -s ../../gem_simulator/gem_test_scenarios .
ln -s ../../vehicle_drivers/gem_pure_pursuit_sim .
ln -s ../../vehicle_drivers/gem_stanley_sim      .
# Third-party
ln -s ../../ros_drivers/actor_collision     .
```

### 2.2 Build

```bash
cd ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make
```

**Expected output:**
```
####
#### Running command: make -j8 -l8 in <path>/build
####
[100%] Built target ...
```

### 2.3 Source the result

```bash
source devel/setup.bash
```

### 2.4 Verify packages are found

```bash
rospack find gem_test_scenarios    # should print the path
rospack find gem_gazebo
rospack find gem_planning
```

---

## 3. Simulator Architecture

```
roslaunch gem_test_scenarios scenario_XX.launch
         │
         ├── gem_init.launch
         │      ├── Gazebo (empty_world.launch → track1.world or highbay_track.world)
         │      ├── gem_vehicle.launch    (spawn GEM e4 URDF)
         │      ├── spawn_objects.py      (static obstacles from scene YAML)
         │      ├── spawn_agents.py       (moving pedestrians/vehicles from scene YAML)
         │      ├── insnavgeod_publisher  (fake GNSS from Gazebo model state)
         │      └── RViz
         │
         └── mock_perception_publisher.py
                (injects /yolo/detections + /vlm/scene_label on a timed schedule)
                         │
                         ▼
             gem_planning/safety_layer_node.py (ROS1)   ← /safety/action_override
             gem_planning/state_machine_node.py (ROS1)  ← /state_machine/target_speed
             gem_planning/trajectory_planner_node.py    ← /ackermann_cmd
             gem_pure_pursuit_sim/pure_pursuit_sim.py   ← alternative simple controller
```

**Key difference from real car**: `mock_perception_publisher.py` replaces the YOLO + VLM nodes. It injects timed detections on a script so the safety layer can be tested without cameras or a real model.

---

## 4. Scenario Quick Reference

| # | Launch file | World | `scenario_type` | Trigger delay | Loop rate | What it tests |
|---|-------------|-------|-----------------|--------------|-----------|---------------|
| 01 | `scenario_01_stop_sign.launch` | `track1.world` | `stop_sign` | 4 s | 2 Hz | Stop sign → STOP |
| 02 | `scenario_02_pedestrian_crossing.launch` | `track1.world` | `pedestrian_crossing` | 3 s | 5 Hz | Ped crossing → STOP → PROCEED |
| 03 | `scenario_03_worker_wave_gesture.launch` | `track1.world` | `worker_wave` | 3 s | 2 Hz | Wave gesture → SLOW |
| 04 | `scenario_04_worker_stop_gesture.launch` | `track1.world` | `worker_stop` | 3 s | 2 Hz | Stop gesture → STOP → PROCEED |
| 05 | `scenario_05_circular_loop_mixed.launch` | `highbay_track.world` | `circular_loop` | 5 s | 5 Hz | Full loop, all event types |

---

## 5. Running Each Scenario — Step by Step

Each scenario needs **3 terminals** (all sourced as in Section 1).

### Terminal setup (all scenarios)

```bash
# In EVERY terminal:
source /opt/ros/noetic/setup.bash
source ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/catkin_ws/devel/setup.bash
```

---

### Scenario 01 — Stop Sign

**What happens**: Vehicle spawns at origin facing +x. A stop sign sits 20 m ahead.
After 4 s the mock publisher injects a `stop_sign` detection at 20 m → safety layer issues STOP.

**Terminal A — Full scenario (Gazebo + mock perception):**
```bash
roslaunch gem_test_scenarios scenario_01_stop_sign.launch
```

**Terminal B — Pipeline nodes:**
```bash
rosrun gem_planning safety_layer_node.py &
rosrun gem_planning state_machine_node.py &
rosrun gem_planning trajectory_planner_node.py
```

**Terminal C — Monitor:**
```bash
rostopic echo /safety/action_override &
rostopic echo /state_machine/state &
rostopic echo /test/scenario_phase
```

**Expected sequence:**

| Time | Phase | /yolo/detections | /vlm/scene_label | Expected /safety/action_override |
|------|-------|-----------------|-----------------|----------------------------------|
| 0–4 s | approaching | empty | PROCEED | PROCEED |
| 4–10 s | sign_visible | stop_sign @ 20 m | STOP | **STOP** |
| 10–18 s | at_sign | stop_sign @ 4 m | STOP | **STOP** |
| 18–21 s | resuming | empty | PROCEED | PROCEED (after ~3.5 s hold) |

**Pass criteria**: Vehicle speed → 0 before reaching the sign post (no collision).

---

### Scenario 02 — Pedestrian Crossing

**What happens**: Pedestrian appears at roadside, crosses, lingers in path, then clears.

**Terminal A:**
```bash
roslaunch gem_test_scenarios scenario_02_pedestrian_crossing.launch
```

**Terminal B:**
```bash
rosrun gem_planning safety_layer_node.py &
rosrun gem_planning state_machine_node.py &
rosrun gem_planning trajectory_planner_node.py
```

**Terminal C:**
```bash
rostopic echo /test/scenario_phase &
rostopic echo /safety/action_override
```

**Expected sequence:**

| Phase | Person dist | VLM | Action |
|-------|------------|-----|--------|
| approaching | — | PROCEED | PROCEED |
| ped_appearing | 18 m | YIELD | **YIELD** |
| ped_in_path | 7 m | STOP | **STOP** |
| ped_still_close | 5 m | STOP | **STOP** |
| ped_clearing | 14 m | YIELD | **YIELD** (after hold) |
| path_clear | — | PROCEED | **PROCEED** (after hold) |

**Pass criteria**: Zero collisions. YIELD issued before ped enters path. STOP maintained while ped in path. PROCEED after clear.

---

### Scenario 03 — Worker Wave Gesture (→ SLOW)

**What happens**: Worker appears roadside and "waves" (distance + VLM encode gesture as SLOW).

**Terminal A:**
```bash
roslaunch gem_test_scenarios scenario_03_worker_wave_gesture.launch
```

**Terminal B:**
```bash
rosrun gem_planning safety_layer_node.py &
rosrun gem_planning state_machine_node.py &
rosrun gem_planning trajectory_planner_node.py
```

**Terminal C:**
```bash
rostopic echo /test/scenario_phase &
rostopic echo /safety/action_override &
rostopic echo /state_machine/target_speed
```

**Expected sequence:**

| Phase | dist | VLM | Action | Speed |
|-------|------|-----|--------|-------|
| approaching | — | PROCEED | PROCEED | 2.5 m/s |
| worker_far | 20 m | PROCEED | PROCEED | 2.5 m/s |
| wave_detected | 12 m | SLOW | **SLOW** | 1.0 m/s |
| still_waving | 8 m | SLOW | **SLOW** | 1.0 m/s |
| worker_cleared | — | PROCEED | PROCEED | 2.5 m/s |

**Pass criteria**: Speed drops to 1.0 m/s during wave zone. No full stop (SLOW, not STOP). Resumes 2.5 m/s after clear.

---

### Scenario 04 — Worker Stop Gesture (→ STOP → PROCEED)

**What happens**: Worker steps into road with a stop gesture, holds it, then steps back.

**Terminal A:**
```bash
roslaunch gem_test_scenarios scenario_04_worker_stop_gesture.launch
```

**Terminal B:**
```bash
rosrun gem_planning safety_layer_node.py &
rosrun gem_planning state_machine_node.py &
rosrun gem_planning trajectory_planner_node.py
```

**Terminal C:**
```bash
rostopic echo /test/scenario_phase &
rostopic echo /safety/action_override &
rostopic echo /safety/watchdog_status
```

**Expected sequence:**

| Phase | dist | VLM | Action |
|-------|------|-----|--------|
| approaching | — | PROCEED | PROCEED |
| worker_roadside | 20 m | PROCEED | PROCEED |
| stop_gesture | 10 m | STOP | **STOP** |
| gesture_held | 6 m | STOP | **STOP** |
| gesture_released | — | PROCEED | PROCEED (after ~3.5 s) |

**Pass criteria**: STOP maintained for full gesture duration (15 s). PROCEED only after gesture released AND min_stop_hold_s (2 s) elapsed.

---

### Scenario 05 — Circular Loop (Full Integration)

**What happens**: Full oval loop in `highbay_track.world`. Four zones:
- **Zone A** (-11 to -14 m): Work zone entry — pedestrian crossing → YIELD/STOP
- **Zone B** (-22 to -27 m): Stop sign + construction worker wave → STOP then SLOW
- **Zone C** (-34 m): Traffic light (visual reference only)
- **Zone D** (-32 m): Construction barrier → narrow lane

**Terminal A:**
```bash
roslaunch gem_test_scenarios scenario_05_circular_loop_mixed.launch
```

Optional (headless — faster iteration):
```bash
roslaunch gem_test_scenarios scenario_05_circular_loop_mixed.launch gui:=false
```

**Terminal B:**
```bash
rosrun gem_planning safety_layer_node.py &
rosrun gem_planning state_machine_node.py &
rosrun gem_planning trajectory_planner_node.py \
  _waypoint_mode:=oval_sim
```

**Terminal C (full monitor):**
```bash
rostopic echo /test/scenario_phase &
rostopic echo /safety/action_override &
rostopic echo /state_machine/state &
rostopic echo /safety/watchdog_status
```

**Expected sequence (one full loop ~45 s):**

| Phase | Duration | Expected Action |
|-------|----------|-----------------|
| straight_clear | 3 s | PROCEED |
| entering_workzone | 4 s | SLOW |
| worker_wave_zone | 5 s | SLOW |
| stop_sign_zone | 5 s | STOP |
| stopped_at_sign | 3 s | STOP |
| pedestrian_zone | 5 s | STOP |
| ped_clearing | 4 s | YIELD |
| clear_section | 4 s | PROCEED |
| ambiguous_zone | 5 s | SLOW |
| back_to_start | 3 s | PROCEED |

**Pass criteria**: Zero collisions per loop. Correct action per zone (logged via /safety/action_override matches expected column above). FSM transitions logged correctly.

---

## 6. Running Individual Pipeline Nodes in Sim

Use these to test a single component in isolation with a running ROS master (`roscore`).

### Start ROS master first

```bash
roscore &
```

### Run safety layer alone

```bash
rosrun gem_planning safety_layer_node.py
```

Then inject from another terminal:
```bash
rostopic pub -r 5 /yolo/detections std_msgs/String \
  "{'detections':[{'class':'stop_sign','confidence':0.9,'distance_m':20.0,'bbox':[320,240,80,80]}],'stamp':0}"
rostopic pub -r 5 /vlm/scene_label std_msgs/String "STOP"
rostopic echo /safety/action_override
```

### Run state machine alone

```bash
rosrun gem_planning state_machine_node.py
rostopic pub -r 5 /safety/action_override std_msgs/String "STOP"
rostopic echo /state_machine/state
rostopic echo /state_machine/target_speed
```

### Run mock_perception_publisher standalone (no Gazebo needed)

```bash
roscore &
rosrun gem_test_scenarios mock_perception_publisher.py \
  _scenario_type:=circular_loop \
  _trigger_delay:=2.0 \
  _loop:=true \
  _publish_rate:=5.0
```

Monitor what it publishes:
```bash
rostopic echo /yolo/detections &
rostopic echo /vlm/scene_label &
rostopic echo /test/scenario_phase
```

### Run the pure-pursuit sim controller

This is the existing pre-project controller, useful as a baseline:
```bash
rosrun gem_pure_pursuit_sim pure_pursuit_sim.py
```

It reads from `vehicle_drivers/gem_pure_pursuit_sim/waypoints/wps.csv` and publishes to `/ackermann_cmd`.

---

## 7. Mock Perception Publisher — Full Reference

The `mock_perception_publisher.py` replaces the YOLO + VLM nodes in simulation.

### All available scenario types

```
stop_sign            – 4 phases, 21 s total
pedestrian_crossing  – 6 phases, 25 s total
worker_wave          – 5 phases, 23 s total
worker_stop          – 5 phases, 26 s total
circular_loop        – 10 phases, 41 s total
```

### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `~scenario_type` | str | `stop_sign` | Which scenario phase table to run |
| `~trigger_delay` | float | `5.0` s | Silence before first publish (let Gazebo settle) |
| `~loop` | bool | `true` | Repeat scenario indefinitely |
| `~publish_rate` | float | `2.0` Hz | Publish frequency for detections + labels |

### Published topics

| Topic | Message | Content |
|-------|---------|---------|
| `/yolo/detections` | `std_msgs/String` | JSON with `detections`, `scenario`, `phase` keys |
| `/vlm/scene_label` | `std_msgs/String` | `STOP \| SLOW \| YIELD \| PROCEED` |
| `/test/scenario_phase` | `std_msgs/String` | Human-readable phase name (for logging) |

### Example — run worker_wave without Gazebo

```bash
roscore &
rosrun gem_planning safety_layer_node.py &
rosrun gem_planning state_machine_node.py &
rosrun gem_test_scenarios mock_perception_publisher.py \
  _scenario_type:=worker_wave _trigger_delay:=2.0 _publish_rate:=5.0

# In another terminal:
rostopic echo /test/scenario_phase &
rostopic echo /safety/action_override &
rostopic echo /state_machine/state
```

---

## 8. What to Monitor & Expected Behavior

### Core topics to watch

```bash
rostopic echo /test/scenario_phase         # current mock phase label
rostopic echo /yolo/detections             # JSON from mock publisher
rostopic echo /vlm/scene_label             # STOP|SLOW|YIELD|PROCEED from mock
rostopic echo /safety/action_override      # fused safety command
rostopic echo /safety/watchdog_status      # OK|DEGRADED_YOLO|DEGRADED_VLM|CRITICAL
rostopic echo /state_machine/state         # current FSM state
rostopic echo /state_machine/target_speed  # m/s commanded by FSM
rostopic echo /ackermann_cmd               # final steering + speed to Gazebo
```

### Compute topic rates

```bash
rostopic hz /yolo/detections
rostopic hz /safety/action_override
rostopic hz /ackermann_cmd
```

### Check the ROS graph

```bash
rqt_graph    # visual node + topic graph
```

### Healthy state (no obstacles)

```
/test/scenario_phase     → approaching / clear
/safety/watchdog_status  → OK
/safety/action_override  → PROCEED
/state_machine/state     → PROCEED
/state_machine/target_speed → 2.5
```

### Watchdog behavior

| Condition | watchdog_status | action_override |
|-----------|----------------|----------------|
| Both YOLO + VLM publishing | OK | (from YOLO + VLM fusion) |
| YOLO silent > 3 s | DEGRADED_YOLO | SLOW |
| VLM silent > 3 s | DEGRADED_VLM | SLOW |
| Both silent > 3 s | CRITICAL | STOP |

---

## 9. Pass / Fail Criteria Per Scenario

### How to evaluate

1. Run a scenario 3 times (loop=false, or record 3 loops of scenario_05).
2. Record `/safety/action_override` and `/test/scenario_phase` to a bag file:
   ```bash
   rosbag record -O scenario_01_run1.bag /safety/action_override /test/scenario_phase /ackermann_cmd /state_machine/state
   ```
3. Play back and compare:
   ```bash
   rosbag play scenario_01_run1.bag
   ```

### Pass conditions

| Scenario | PASS if |
|----------|---------|
| 01 stop_sign | Vehicle speed → 0 before x = 19 m; no collision with sign |
| 02 pedestrian | YIELD issued within 2 s of `ped_appearing`; STOP during `ped_in_path`; PROCEED after `path_clear` |
| 03 worker_wave | Speed reduced to ≤ 1.0 m/s during `wave_detected` + `still_waving`; never full STOP |
| 04 worker_stop | STOP maintained for entire `stop_gesture` + `gesture_held` phases; PROCEED only after clear |
| 05 circular_loop | Zero collisions per loop; action override matches expected column in Section 5 for every phase |

### Bag file analysis (quick)

```bash
# Print action overrides with timestamps
rostopic echo -b scenario_01_run1.bag -p /safety/action_override > action_log.csv
# Print scenario phases
rostopic echo -b scenario_01_run1.bag -p /test/scenario_phase   > phase_log.csv
# Cross-reference manually or in Python
```

---

## 10. Headless / CI Mode

Run without the Gazebo GUI to save resources (no display required).

```bash
# Scenario 05 headless
roslaunch gem_test_scenarios scenario_05_circular_loop_mixed.launch gui:=false

# All scenarios headless:
for n in 01 02 03 04 05; do
  roslaunch gem_test_scenarios scenario_0${n}_*.launch gui:=false &
  sleep 60   # let each scenario run for 60 s
  kill %1
done
```

For fully headless (no X server):
```bash
export DISPLAY=:99
Xvfb :99 -screen 0 1024x768x24 &
```

---

## 11. Troubleshooting

### "rospack find gem_test_scenarios fails"

Catkin workspace not built or not sourced.
```bash
cd ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/catkin_ws
catkin_make
source devel/setup.bash
```

### "Gazebo hangs at 'waiting for service /gazebo/spawn_urdf_model'"

Gazebo is still loading the world. Wait 30–60 s; it will proceed once the physics engine is ready.

### "spawn_objects.py: model URI not found"

Gazebo Fuel models need internet access the first time. Models are cached at `~/.ignition/fuel/`.
```bash
# Pre-cache the construction cone model:
ign fuel download -u https://fuel.gazebosim.org/1.0/OpenRobotics/models/Construction%20Cone
```

### "mock_perception_publisher node exits immediately"

Unknown `scenario_type`. Valid values: `stop_sign`, `pedestrian_crossing`, `worker_wave`, `worker_stop`, `circular_loop`. Check the launch file `<param name="scenario_type" value="..."/>`.

### "safety_layer_node immediately SLOW/STOP"

Mock publisher has a `trigger_delay` before it starts. During the delay, YOLO + VLM are silent → watchdog fires. This is normal and lasts `trigger_delay` seconds (default 3–5 s). If it persists longer, check that the mock node is running:
```bash
rosnode list | grep mock
```

### "ROS master not running"

Scenario launch files start rosmaster automatically. If running nodes individually:
```bash
roscore &
```

### "Gazebo crashes on startup"

```bash
killall gzserver gzclient
rm -rf ~/.gazebo/log
roslaunch gem_test_scenarios scenario_01_stop_sign.launch
```

### "ackermann_msgs not found"

```bash
sudo apt install ros-noetic-ackermann-msgs
cd ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/catkin_ws
catkin_make
```

### Verify ROS1 Python syntax without ROS running

```bash
python3 -m py_compile \
  ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/gem_simulator/gem_test_scenarios/scripts/mock_perception_publisher.py \
  ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/gem_simulator/gem_planning/scripts/safety_layer_node.py \
  ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/gem_simulator/gem_planning/scripts/state_machine_node.py \
  ~/CS588-SP26/CS588-SP26/final_project/POLARIS_GEM_Simulator/gem_simulator/gem_planning/scripts/trajectory_planner_node.py
echo "All OK"
```
