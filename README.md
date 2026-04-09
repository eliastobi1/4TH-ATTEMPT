# Creed — Wall Follower for robomaze

## Quick Start

```bash
# 1. Copy this folder into your ROS 2 workspace src/
cp -r creed_wall_follower /path/to/your_ws/src/wall_follower

# 2. Build
cd /path/to/your_ws
source /opt/ros/kilted/setup.bash   # or your ROS 2 distro
colcon build --packages-select wall_follower
source install/setup.bash

# 3. Start the simulator (with random maze and goal enabled)
ros2 run robomaze simulator --ros-args -p random_maze:=true -p enable_goal:=true &

# 4. Create the robot
ros2 topic pub --once /create_robot std_msgs/msg/String "data: 'Creed'"

# 5. Launch Creed
ros2 run wall_follower wall_follower_node --ros-args -p robot_name:=Creed
```

## Optional: MQTT Telemetry

Install `paho-mqtt` for MQTT telemetry (Extra 6):

```bash
pip install paho-mqtt
```

Without it, the node runs fine — MQTT is simply disabled.

## Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `robot_name` | `Creed` | Robot name (must match the name used in `/create_robot`) |
| `mqtt_broker` | `broker.hivemq.com` | MQTT broker hostname |
| `mqtt_port` | `1883` | MQTT broker port |
| `mqtt_topic` | `robomaze/telemetry` | MQTT base topic |

## Algorithm

Left-wall following with four states: **FOLLOW**, **TURN_RIGHT**, **TURN_LEFT**, **REVERSE**.
See `CREED_DOCUMENTATION.md` for the full technical write-up.
