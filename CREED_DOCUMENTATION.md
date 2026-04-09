# Creed — Autonomous Maze-Solving Robot

## Final Project Documentation

**Author:** Elias Tobi  
**Course:** Robotics  
**Date:** April 2026  
**Platform:** ROS 2 Kilted · Python 3.12 · Ubuntu 24.04  

---

## 1. Project Overview

Creed is an autonomous robot that navigates a randomly generated 20×20 maze using a
**left-wall-following algorithm** enhanced with stuck detection, loop-breaking heuristics,
and heading-based turn commitment. The robot starts at tile (1,1) and must reach the
goal at tile (18,18).

The project includes three key components:

| Component | Description |
|-----------|-------------|
| **Wall Follower** (Baseline) | Left-wall-following navigation algorithm |
| **MQTT IoT Gateway** (Extra 6) | Real-time telemetry published to a cloud MQTT broker |
| **ROS2 Diagnostics** (Extra 8) | Five diagnostic statuses published on `/diagnostics` |

---

## 2. System Architecture

```
┌─────────────────────────────────────────────────────┐
│                   robomaze simulator                │
│  ┌──────────┐  ┌──────────┐  ┌──────────────────┐  │
│  │ Maze     │  │ Robot    │  │ Visualization    │  │
│  │ Generator│  │ Physics  │  │ (OpenCV window)  │  │
│  └──────────┘  └────┬─────┘  └──────────────────┘  │
│                     │                               │
│         publishes   │   subscribes                  │
│      /Creed/scan    │   /Creed/cmd_vel              │
│      /Creed/odom    │                               │
└─────────────────────┼───────────────────────────────┘
                      │
              ROS 2 Topics
                      │
┌─────────────────────┼───────────────────────────────┐
│              wall_follower_node                     │
│                     │                               │
│  ┌──────────────────▼──────────────────────────┐    │
│  │            Scan Callback (scan_cb)          │    │
│  │  1. Parse lidar ranges → left, front, right │    │
│  │  2. Stuck detection (short + long term)     │    │
│  │  3. State machine decision                  │    │
│  │  4. Publish cmd_vel                         │    │
│  └─────────────────────────────────────────────┘    │
│                                                     │
│  ┌─────────────┐  ┌─────────────┐                  │
│  │ MQTT Timer  │  │ Diag Timer  │                  │
│  │ (0.5s)      │  │ (1.0s)      │                  │
│  │ → HiveMQ    │  │→/diagnostics│                  │
│  └─────────────┘  └─────────────┘                  │
└─────────────────────────────────────────────────────┘
```

### ROS 2 Topics

| Topic | Type | Direction | QoS | Purpose |
|-------|------|-----------|-----|---------|
| `/Creed/scan` | `sensor_msgs/LaserScan` | Subscribe | BEST_EFFORT | 46-beam lidar, ±45° FOV |
| `/Creed/odom` | `nav_msgs/Odometry` | Subscribe | RELIABLE | Position and orientation |
| `/Creed/cmd_vel` | `geometry_msgs/Twist` | Publish | RELIABLE | Velocity commands |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | Publish | RELIABLE | System health status |

---

## 3. The Algorithm — How Creed Solves the Maze

### 3.1 Core Strategy: Left-Wall Following

Creed uses the **left-wall-following rule**: always keep a wall on your left side. In a
simply-connected maze (no isolated islands), this guarantees reaching every reachable
cell. The algorithm is implemented as a **finite state machine** with four states.

### 3.2 State Machine

```
                    ┌──────────┐
         ┌─────────│  FOLLOW  │◄──────────────┐
         │         └─────┬────┘               │
         │               │                    │
    left > 4.5m    front < 3.0m         heading reached
    & cooldown=0        │               & front clear
         │               │                    │
         ▼               ▼                    │
  ┌────────────┐  ┌────────────┐              │
  │ TURN_LEFT  │  │ TURN_RIGHT │──────────────┘
  └──────┬─────┘  └──────┬─────┘
         │               │
         │    front < 1.8m / stuck / timeout
         │               │
         ▼               ▼
         └──────►┌─────────┐
                 │ REVERSE │
                 └─────────┘
```

### 3.3 State Descriptions

#### FOLLOW — Wall Tracking

This is the default state. Creed drives forward while maintaining a target distance
of **1.8 m** from the left wall using proportional (P) control:

```
steering = 0.6 × (1.8 - left_distance)
```

- If the left wall is too close → steer right (away from wall)
- If the left wall is too far → steer left (toward wall)
- Speed scales with front clearance: full speed (1.8 m/s) when front > 10 m,
  reduced speed when obstacles ahead

#### TURN_RIGHT — Wall Ahead

Triggered when **front distance < 3.0 m**. Creed commits to a full **90° clockwise turn**:

1. Sets a target heading = current heading + 90°
2. Backs up at -0.54 m/s while rotating clockwise at 1.5 rad/s
3. Monitors heading error until within 0.2 rad of target
4. If heading reached but front still blocked → adds another 90° (U-turn)
5. Once heading reached and front clear → returns to FOLLOW

**Why backup during turns?** The robot has a "head" collision point 1.25 m ahead of its
center. If the robot tries to rotate in-place near a wall, the head sweeps into the wall
and ALL motion (including rotation) is blocked by the physics engine. Backing up while
turning keeps the head clear.

#### TURN_LEFT — Opening Detected

Triggered when **left distance > 4.5 m** (opening in the left wall). This is a two-phase
maneuver:

1. **Phase 1 (8 ticks):** Drive forward at 1.44 m/s to advance past the opening
2. **Phase 2:** Curve left — slow forward (0.27 m/s) + counter-clockwise rotation
   (1.5 rad/s) until target heading (current - 90°) is reached

This two-phase approach prevents the robot from turning too early and clipping the
corner of the opening.

#### REVERSE — Emergency Recovery

Triggered by any of three conditions:
- **Imminent collision:** front distance < 1.8 m
- **Short-term stuck:** robot moved < 0.2 m over 30 consecutive ticks (~3 seconds)
- **Long-term stuck:** robot moved < 1.0 m over 80 ticks (~8 seconds)

Behavior:
- Backs up at -0.9 m/s while rotating toward the side with more space
- Duration: 20 ticks base, +10 ticks for each consecutive long-stuck trigger (up to 70)
- Alternates rotation direction on repeated triggers to try different escape angles

### 3.4 Loop-Breaking Heuristic

The maze generator creates cycles (loops) with extra openings. A pure left-wall follower
can get trapped circling these loops. Creed tracks how many times each 5×5 m cell has
been visited. If the current cell has been visited **more than 2 times**, Creed
**suppresses the TURN_LEFT** and continues straight, forcing exploration of new corridors.

---

## 4. Sensor Processing

### 4.1 Lidar

The robot has a 46-beam lidar with ±45° field of view (2° increments). The scan callback
processes ranges into three zones:

| Zone | Beams | Indices | Purpose |
|------|-------|---------|---------|
| **Left** | 8 beams | 0–7 | Detect left wall / openings |
| **Front** | 9 beams | mid-4 to mid+4 | Detect walls ahead |
| **Right** | 8 beams | last 8 | Detect right wall (for reverse direction) |

Each zone uses `min()` of its beams — the closest obstacle in that direction drives
decisions. Invalid readings (NaN, inf) are replaced with `range_max` (60 m).

### 4.2 Odometry

Position and heading are extracted from the odometry quaternion:

```python
theta = atan2(2 × w × z, 1 - 2 × z²)
```

This heading is used for:
- Committed 90° turn tracking (not relative — absolute heading targets)
- Cell visit counting (position → cell index via `floor(x / 5)`)
- Stuck detection (position delta over time)

---

## 5. Stuck Detection — Two-Tier System

Getting stuck is the primary failure mode in maze navigation. Creed uses two
complementary detection mechanisms:

### Tier 1: Short-Term (Instantaneous)

```
if distance_moved < 0.2 m:
    stuck_counter += 1
else:
    stuck_counter = 0
    
if stuck_counter > 30:  → REVERSE
```

Detects: robot pressed against wall, turn blocked by collision model

### Tier 2: Long-Term (Sliding Window)

```
Track position over last 80 ticks (~8 seconds)
if total_displacement < 1.0 m:  → REVERSE with escalating duration
```

Detects: robot oscillating back-and-forth, circling in tiny area, repeatedly
bouncing in dead ends. The escalating duration (20 → 30 → 40 → ... → 70 ticks)
ensures the robot backs far enough out of deep dead-ends.

The `long_stuck_count` resets to 0 whenever Creed enters a **new cell** — real
progress resets the escalation.

---

## 6. Extra Features

### 6.1 MQTT IoT Gateway (Extra 6)

Creed publishes telemetry to the public MQTT broker `broker.hivemq.com` every
**0.5 seconds** on topic `robomaze/telemetry/Creed`.

**Payload (JSON):**
```json
{
    "robot": "Creed",
    "x": 45.2,
    "y": 32.8,
    "theta": 1.57,
    "vel": 1.8,
    "battery": 99.8,
    "state": "FOLLOW",
    "cells": 23,
    "steps": 450,
    "t": 1775745900.0
}
```

This enables remote monitoring of Creed's progress from any MQTT client (e.g.,
MQTT Explorer, a web dashboard, or a phone app).

### 6.2 ROS2 Diagnostics (Extra 8)

Creed publishes a `DiagnosticArray` on `/diagnostics` every **1.0 second** with
five system health statuses:

| Status | Monitored | OK | WARN | ERROR |
|--------|-----------|-----|------|-------|
| **Laser** | Scan age | < 0.5s | 0.5–2s | > 2s |
| **Motion** | Velocity | Moving | Stopped (vel ≈ 0) | — |
| **Battery** | Simulated drain | > 50% | 20–50% | < 20% |
| **Navigation** | Cell count | Always OK | — | — |
| **MQTT** | Connection | Connected | Disconnected | — |

These can be viewed with `ros2 topic echo /diagnostics` or visualized in
ROS diagnostic tools like `rqt_robot_monitor`.

---

## 7. Project Structure

```
ros2_ws/
└── src/
    └── wall_follower/
        ├── package.xml                  # ROS2 package manifest
        ├── setup.py                     # Python package setup
        ├── resource/wall_follower       # Ament index marker
        └── wall_follower/
            ├── __init__.py
            └── wall_follower_node.py    # ← Main algorithm (single file)
```

The entire algorithm is contained in one file: `wall_follower_node.py` (~390 lines),
organized as:
- `angle_diff()` — helper for signed heading difference
- `WallFollowerNode` class — ROS2 node with the state machine
  - `odom_cb()` — odometry callback (position, heading, cell tracking)
  - `scan_cb()` — lidar callback (main algorithm loop)
  - `mqtt_timer()` — MQTT telemetry publisher
  - `diag_timer()` — ROS2 diagnostics publisher
- `main()` — entry point

---

## 8. Test Results

Creed has been tested on multiple randomly generated mazes. On every test, the robot
successfully navigated toward the goal:

| Run | Maze Seed | Cells Visited | Time to Goal | Long-Stuck Events |
|-----|-----------|---------------|--------------|-------------------|
| 1 | 496857 | 61 | 5.4 min | 0 |
| 2 | 994757 | 50 | ~7 min | 0 |
| 3 | 141070 | 49 | 4.4 min | 1 |

**Average performance:** ~50–60 cells visited, goal reached in 4–6 minutes on a
20×20 maze.

The robot handles:
- Dead ends (TURN_RIGHT chains into U-turns)
- T-junctions (left-wall priority)
- Long corridors (full speed cruising at 1.8 m/s)
- Loops in the maze (visit-count suppression of TURN_LEFT)
- Getting stuck near walls (backup-while-turning + two-tier stuck detection)

---

## 9. How to Run

```bash
# 1. Build
cd /workspaces/4TH-ATTEMPT/ros2_ws
source /opt/ros/kilted/setup.bash
colcon build --packages-select wall_follower
source install/setup.bash

# 2. Start simulator
export DISPLAY=:99
ros2 run robomaze simulator --ros-args -p random_maze:=true -p enable_goal:=true &

# 3. Spawn robot
ros2 topic pub --once /create_robot std_msgs/msg/String "data: 'Creed'"

# 4. Launch wall follower
ros2 run wall_follower wall_follower_node --ros-args -p robot_name:=Creed
```

### Visualization

The simulation renders in an OpenCV window on a virtual display (Xvfb :99). To view
it remotely:

```bash
# Start VNC + noVNC
x11vnc -display :99 -forever -nopw -rfbport 5900 -bg
websockify --web /usr/share/novnc 6080 localhost:5900 &

# Open in browser (Codespaces):
# https://<codespace-name>-6080.app.github.dev/vnc.html?autoconnect=true
```

---

## 10. Key Technical Decisions

### Why left-wall following?
It is a proven algorithm that guarantees maze traversal for simply-connected mazes.
Even with the extra openings (cycles) in the robomaze generator, the visit-count
heuristic breaks loops effectively.

### Why heading-based turns instead of timed turns?
Timed turns are unreliable — the actual rotation depends on physics step timing and
collision interactions. By tracking the absolute heading via odometry and committing
to a 90° target, every turn completes accurately regardless of timing variations.

### Why backup during TURN_RIGHT?
The simulator's collision model checks a "head" point 1.25 m ahead of the robot center.
When the head enters a wall cell, ALL motion is rejected — the robot cannot move or
rotate. Backing up at -0.54 m/s during clockwise rotation pulls the head away from
walls, allowing smooth turns even in tight corridors.

### Why a two-phase TURN_LEFT?
If the robot turns left immediately when it detects an opening, it clips the corner
of the corridor it's leaving. The 8-tick forward advance moves the robot past the
corner, then the curve phase turns into the opening cleanly.
