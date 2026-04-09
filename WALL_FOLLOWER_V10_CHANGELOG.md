# Wall Follower V10 — Changelog & Technical Documentation

## Robot Name: **Creed**

---

## Summary

V10 is the version that **solved the maze**, reaching the goal tile (18,18) with 61 unique
cells visited in approximately 5.4 minutes. The breakthrough was fixing a fundamental
bug present in all versions from V8–V9.2: **the angular velocity signs for turning were
swapped**, causing the robot to turn the wrong direction at every junction.

---

## Critical Bug Fix: Swapped Angular Velocity Signs

### The Problem

In the robomaze simulator, the angular velocity convention is:
- **Positive `angular.z` (+W)** → Clockwise (CW) rotation → turns **RIGHT**
- **Negative `angular.z` (-W)** → Counter-clockwise (CCW) rotation → turns **LEFT**

In versions V8–V9.2, the code had these signs **backwards**:

| State | V8–V9.2 (WRONG) | V10 (CORRECT) |
|-------|------------------|---------------|
| TURN_LEFT  | `cmd.angular.z = +W` (actually turned RIGHT) | `cmd.angular.z = -W` (turns LEFT) |
| TURN_RIGHT | `cmd.angular.z = -W` (actually turned LEFT) | `cmd.angular.z = +W` (turns RIGHT) |

This meant the robot was effectively **anti-following** the left wall — turning right when
it should turn left and vice versa. Despite having all the correct logic for left-wall
following (detecting left openings, turning into them, following the left wall with
P-control), the physical rotation was inverted.

### The Fix

Every angular velocity command was corrected:

```python
# TURN_RIGHT (wall ahead → rotate CW)
# V9:  cmd.angular.z = -self.W      ← WRONG (was turning left)
# V10: cmd.angular.z = +self.W      ← CORRECT (turns right/CW)

# TURN_LEFT (left opening → rotate CCW)
# V9:  cmd.angular.z = +self.W      ← WRONG (was turning right)
# V10: cmd.angular.z = -self.W      ← CORRECT (turns left/CCW)
```

### Target Heading Signs Also Fixed

The target heading for committed 90° turns was correspondingly corrected:

```python
# TURN_RIGHT: target = current heading + π/2  (CW by 90°)
# V9:  self.target_heading = self.th - math.pi / 2  ← WRONG
# V10: self.target_heading = self.th + math.pi / 2  ← CORRECT

# TURN_LEFT: target = current heading - π/2  (CCW by 90°)
# V9:  self.target_heading = self.th + math.pi / 2  ← WRONG
# V10: self.target_heading = self.th - math.pi / 2  ← CORRECT

# TR+90 (extra 90° CW when heading reached but front still blocked)
# V9:  self.target_heading -= math.pi / 2  ← WRONG
# V10: self.target_heading += math.pi / 2  ← CORRECT
```

---

## Second Fix: TURN_RIGHT Backup Velocity

### The Problem

The robot has a **head collision model**: the simulator checks a point 1.25m ahead of the
robot's center (in the facing direction). If this "head" point is inside a wall,
**ALL motion is rejected** — the robot cannot move OR rotate.

When turning in-place or with very little backup near a wall, the head sweeps in a
1.25m arc and clips into the adjacent wall, freezing the robot completely.

V9 used `cmd.linear.x = -V * 0.03` (= -0.054 m/s) during TURN_RIGHT — essentially
zero backup. The head would immediately hit the wall on the first tick of rotation.

### The Fix

```python
# During TURN_RIGHT rotation:
# V9:  cmd.linear.x = -self.V * 0.03   ← Too small, head freezes in wall
# V10: cmd.linear.x = -self.V * 0.3    ← Significant backup, keeps head clear
```

At `-V * 0.3 = -0.54 m/s`, the robot backs up ~0.05m per tick while rotating. This pulls
the head away from walls and allows smooth CW rotation even in tight corridors.

---

## Third Fix: REVERSE Direction Logic

### The Problem

When entering REVERSE state (emergency backup), the robot would rotate toward the
**wrong** side — toward the wall instead of toward open space.

### The Fix

```python
# Choose reverse rotation toward open space:
# V9:  self.rev_dir = 1.0 if left > right else -1.0   ← WRONG
# V10: self.rev_dir = -1.0 if left > right else 1.0    ← CORRECT
# (positive W = CW = right, so if left is open, we want -W = CCW = left)
```

Similarly, TURN_LEFT emergency reverse and TURN_RIGHT timeout reverse were corrected
to rotate toward the open side.

---

## Complete List of Changes (V9.2 → V10)

### 1. Docstring updated
```
V9 → V10 header with explanation of the angular velocity fix
```

### 2. Robot name default changed
```python
# V9:  self.declare_parameter('robot_name', 'WallE')
# V10: self.declare_parameter('robot_name', 'Creed')
```

### 3. Version identifier updated
```python
# V9:  self.get_logger().info(f'=== Wall Follower V9 [{self.name}] ===')
# V10: self.get_logger().info(f'=== Wall Follower V10 [{self.name}] ===')
```

### 4. REVERSE emergency entry — rev_dir fix
```python
# When short-term stuck or long-term stuck triggers REVERSE:
# V9:  self.rev_dir = 1.0 if left > right else -1.0
# V10: self.rev_dir = -1.0 if left > right else 1.0
```

### 5. TURN_RIGHT — all angular/linear velocities fixed
```python
# Timeout fallback:
# V9:  rev_dir = -1.0; angular.z = -W*0.8
# V10: rev_dir = based on left vs right; angular.z = W*0.8*rev_dir

# Active rotation:
# V9:  linear.x = -V*0.03; angular.z = -W
# V10: linear.x = -V*0.3;  angular.z = +W

# Target heading for extra 90°:
# V9:  target_heading -= π/2
# V10: target_heading += π/2
```

### 6. TURN_LEFT — angular velocity and emergency reverse fixed
```python
# Emergency reverse inside TURN_LEFT:
# V9:  rev_dir = 1.0; angular.z = +W*0.8
# V10: rev_dir = -1.0; angular.z = -W*0.8

# Phase 2 curve:
# V9:  angular.z = +W  (was turning right!)
# V10: angular.z = -W  (correctly turns left)
```

### 7. Wall ahead → TURN_RIGHT entry
```python
# V9:  target_heading = th - π/2; linear.x = -V*0.03; angular.z = -W
# V10: target_heading = th + π/2; linear.x = -V*0.3;  angular.z = +W
```

### 8. Left opening → TURN_LEFT entry
```python
# V9:  target_heading = th + π/2
# V10: target_heading = th - π/2
```

---

## Algorithm Overview (V10 — Final Working Version)

### States

| State | Trigger | Behavior |
|-------|---------|----------|
| `FOLLOW` | Default | P-control on left wall distance (target 1.8m), speed scales with front clearance |
| `TURN_RIGHT` | Front < 3.0m | Back up at -0.54 m/s while rotating CW (+W), commit to 90° heading change |
| `TURN_LEFT` | Left > 4.5m + cooldown expired | Advance 8 ticks forward, then curve CCW (-W) toward target heading |
| `REVERSE` | Front < 1.8m, stuck > 30 ticks, or long-term stuck | Back up at -0.9 m/s while rotating toward open side, escalating duration |

### Key Parameters

| Parameter | Value | Purpose |
|-----------|-------|---------|
| `V` | 1.8 m/s | Cruise speed |
| `W` | 1.5 rad/s | Turn rate |
| `FRONT_DANGER` | 1.8m | Emergency stop / reverse threshold |
| `FRONT_STOP` | 3.0m | Start TURN_RIGHT threshold |
| `LEFT_OPEN` | 4.5m | Left opening detection threshold |
| `LEFT_WANT` | 1.8m | Target left wall distance for P-control |
| `STUCK_LIMIT` | 30 ticks | Short-term stuck detection (~3 seconds) |
| `REVERSE_DUR` | 20 ticks | Base reverse duration (~2 seconds) |
| `LEFT_ADV` | 8 ticks | Forward advance before left curve |
| `TURN_TIMEOUT` | 45 ticks | Max time in any turn before fallback |

### Stuck Detection

1. **Short-term**: If robot moves < 0.2m over 30 consecutive ticks → REVERSE
2. **Long-term**: Sliding window of 80 ticks (~8 seconds). If robot hasn't moved > 1.0m in
   that window → REVERSE with escalating duration (+10 ticks per consecutive trigger)
3. **Visit-count suppression**: If current cell visited > 2 times, skip TURN_LEFT to break
   maze loops and force exploration of new corridors

### Features

- **MQTT IoT Gateway**: Publishes telemetry (position, velocity, state, cells visited,
  battery) to `robomaze/telemetry/Creed` on `broker.hivemq.com` every 0.5 seconds
- **ROS2 Diagnostics**: Publishes 5 diagnostic statuses (Laser, Motion, Battery,
  Navigation, MQTT) to `/diagnostics` every 1 second

---

## Performance Results

| Version | Cells Visited | Time | Outcome |
|---------|--------------|------|---------|
| V8 | 16 | ~90s | Got stuck at corners (in-place rotation freeze) |
| V9 | 14 | ~5 min | Stuck cycling REVERSE in dead-end |
| V9.1 | 8 | 5 min | Looping in maze cycles |
| V9.2 | 3 | 1 min | Poor (all directions still wrong) |
| **V10** | **61** | **5.4 min** | **Reached goal tile (18,18)** |

---

## How to Run

```bash
# Terminal 1: Source environment and start simulator
cd /workspaces/4TH-ATTEMPT/ros2_ws
source /opt/ros/kilted/setup.bash
source install/setup.bash
export DISPLAY=:99
ros2 run robomaze simulator --ros-args -p random_maze:=true -p enable_goal:=true &

# Wait for simulator to start, then spawn robot
ros2 topic pub --once /create_robot std_msgs/msg/String "data: 'Creed'"

# Start wall follower
ros2 run wall_follower wall_follower_node --ros-args -p robot_name:=Creed

# To view real-time: open browser to port 6080 (noVNC)
# Or connect VNC client to port 5900
```

## How to Build

```bash
cd /workspaces/4TH-ATTEMPT/ros2_ws
source /opt/ros/kilted/setup.bash
rm -rf build/wall_follower install/wall_follower
colcon build --packages-select wall_follower
```
