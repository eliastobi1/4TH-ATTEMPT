#!/usr/bin/env python3
"""
Creed — Left-Wall-Following Maze Navigator
===========================================
Authors: Elias Mezzifat, Stanislaus von Lattorff, Kacper Duduzik
Course:  Robotics — April 2026
Robot:   Creed

Algorithm:  Left-wall following with heading-based turns,
            two-tier stuck detection, and loop-breaking heuristics.

Extras implemented:
  - Extra 6: MQTT IoT Gateway  (telemetry → broker.hivemq.com)
  - Extra 8: ROS 2 Diagnostics (5 statuses on /diagnostics)

Usage:
  ros2 run wall_follower wall_follower_node --ros-args -p robot_name:=Creed
"""

import math
import time
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

# MQTT is optional — works without it
try:
    import paho.mqtt.client as mqtt
    _MQTT_AVAILABLE = True
except ImportError:
    _MQTT_AVAILABLE = False


# ─── Utility ────────────────────────────────────────────────────────

def angle_diff(a: float, b: float) -> float:
    """Signed shortest angular difference (a - b), result in [-pi, pi]."""
    d = a - b
    while d > math.pi:
        d -= 2 * math.pi
    while d < -math.pi:
        d += 2 * math.pi
    return d


# ─── Main Node ──────────────────────────────────────────────────────

class WallFollowerNode(Node):
    """
    Finite-state-machine wall follower for the robomaze simulator.

    States
    ------
    FOLLOW      Drive forward, P-control to keep left wall at LEFT_WANT m.
    TURN_RIGHT  Wall ahead — committed 90° CW turn with backup.
    TURN_LEFT   Opening on left — advance forward, then curve left 90°.
    REVERSE     Emergency backup triggered by stuck detection.
    """

    # ── Tuning constants ─────────────────────────────────────────────
    FRONT_DANGER = 1.8      # trigger REVERSE (metres)
    FRONT_STOP   = 3.0      # trigger TURN_RIGHT (metres)
    LEFT_OPEN    = 4.5      # trigger TURN_LEFT (metres)
    LEFT_WANT    = 1.8      # desired left-wall distance (metres)

    V = 1.8                 # base linear speed  (m/s)
    W = 1.5                 # base angular speed  (rad/s)

    STUCK_LIMIT  = 30       # ticks before short-term stuck (~3 s)
    REVERSE_DUR  = 20       # base reverse duration (ticks)
    LEFT_ADV     = 8        # forward ticks before left curve
    TURN_TIMEOUT = 45       # max ticks in any turn state

    # ── Initialisation ───────────────────────────────────────────────

    def __init__(self):
        super().__init__('wall_follower_node')

        # Parameters
        self.declare_parameter('robot_name', 'Creed')
        self.declare_parameter('mqtt_broker', 'broker.hivemq.com')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('mqtt_topic', 'robomaze/telemetry')

        self.name = self.get_parameter('robot_name').value
        self.get_logger().info(f'Creed wall follower starting [{self.name}]')

        # Publishers / subscribers
        self.cmd_pub = self.create_publisher(
            Twist, f'/{self.name}/cmd_vel', 10)
        self.diag_pub = self.create_publisher(
            DiagnosticArray, '/diagnostics', 10)
        self.create_subscription(
            LaserScan, f'/{self.name}/scan',
            self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, f'/{self.name}/odom',
            self.odom_cb, 10)

        # Odometry state
        self.px = self.py = self.th = self.vel = 0.0

        # State machine
        self.state = 'INIT'
        self.phase = 0
        self.target_heading = 0.0
        self.rev_dir = 1.0
        self.cooldown = 0

        # Stuck detection (short-term)
        self.step_n = 0
        self.prev_x = self.prev_y = 0.0
        self.stuck = 0

        # Stuck detection (long-term sliding window)
        self.pos_history = []
        self.HIST_WINDOW = 80       # ticks (~8 s)
        self.HIST_DIST = 1.0        # minimum displacement (m)
        self.long_stuck_count = 0   # escalation counter

        # Cell visit tracking (for loop breaking)
        self.visited = {}
        self.last_cell = None

        # Diagnostics
        self.battery = 100.0
        self.last_scan_t = time.time()

        # MQTT setup (optional)
        self.mqtt_client = None
        if _MQTT_AVAILABLE:
            try:
                self.mqtt_client = mqtt.Client(
                    mqtt.CallbackAPIVersion.VERSION2,
                    client_id=f'robomaze_{self.name}')
                broker = self.get_parameter('mqtt_broker').value
                port = self.get_parameter('mqtt_port').value
                self.mqtt_client.connect_async(broker, port, 60)
                self.mqtt_client.loop_start()
            except Exception as e:
                self.get_logger().warn(f'MQTT init failed: {e}')

        self.mqtt_topic = self.get_parameter('mqtt_topic').value

        # Timers
        self.create_timer(1.0, self._publish_diagnostics)
        self.create_timer(0.5, self._publish_mqtt)
        self.get_logger().info('Ready — waiting for scan data')

    # ── Odometry callback ────────────────────────────────────────────

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        self.px, self.py = p.x, p.y
        self.th = math.atan2(2.0 * o.w * o.z, 1.0 - 2.0 * o.z * o.z)
        self.vel = msg.twist.twist.linear.x

        # Track which 5 m × 5 m cell the robot occupies
        cell = (int(self.px // 5), int(self.py // 5))
        if cell != self.last_cell:
            self.visited[cell] = self.visited.get(cell, 0) + 1
            self.last_cell = cell
            self.long_stuck_count = 0       # new cell = real progress

    # ── Main algorithm (scan callback) ───────────────────────────────

    def scan_cb(self, msg):
        self.last_scan_t = time.time()
        self.step_n += 1
        self.battery = max(0.0, self.battery - 1e-5)

        # ---- Parse lidar ranges ----
        rr = list(msg.ranges)
        n = len(rr)
        if n == 0:
            return
        mx = msg.range_max
        for i in range(n):
            if math.isnan(rr[i]) or math.isinf(rr[i]) or rr[i] < msg.range_min:
                rr[i] = mx

        mid = n // 2
        front = min(rr[max(0, mid - 4):min(n, mid + 5)])   # central 9 beams
        left  = min(rr[0:8])                                 # leftmost 8 beams
        right = min(rr[-8:])                                 # rightmost 8 beams

        # ---- Short-term stuck detection ----
        dx = self.px - self.prev_x
        dy = self.py - self.prev_y
        if dx * dx + dy * dy < 0.04:        # moved < 0.2 m
            self.stuck += 1
        else:
            self.stuck = 0
            self.prev_x, self.prev_y = self.px, self.py

        # ---- Long-term stuck detection (sliding window) ----
        self.pos_history.append((self.step_n, self.px, self.py))
        while (self.pos_history
               and self.pos_history[0][0] < self.step_n - self.HIST_WINDOW):
            self.pos_history.pop(0)

        long_stuck = False
        if len(self.pos_history) >= self.HIST_WINDOW:
            ox, oy = self.pos_history[0][1], self.pos_history[0][2]
            hdx, hdy = self.px - ox, self.py - oy
            if hdx * hdx + hdy * hdy < self.HIST_DIST ** 2:
                long_stuck = True

        if self.cooldown > 0:
            self.cooldown -= 1

        cmd = Twist()
        prev_state = self.state

        # Reverse duration escalates with consecutive long-stuck events
        rev_dur = self.REVERSE_DUR + min(self.long_stuck_count, 5) * 10

        # ─────────────────────── STATE MACHINE ───────────────────────

        # ── REVERSE (in progress) ───────────────────────────────────
        if self.state == 'REVERSE':
            self.phase += 1
            cmd.linear.x = -self.V * 0.5
            cmd.angular.z = self.W * 0.8 * self.rev_dir
            if self.phase >= rev_dur:
                self.state = 'FOLLOW'
                self.phase = 0
                self.stuck = 0
                self.cooldown = 10
                self.pos_history.clear()

        # ── Emergency triggers → enter REVERSE ──────────────────────
        elif (front < self.FRONT_DANGER
              or self.stuck > self.STUCK_LIMIT
              or long_stuck):
            if long_stuck:
                self.long_stuck_count += 1
            self.state = 'REVERSE'
            self.phase = 0
            # Choose rotation direction: alternate on repeated long-stuck
            if self.long_stuck_count > 1:
                self.rev_dir = 1.0 if self.long_stuck_count % 2 == 0 else -1.0
            else:
                self.rev_dir = -1.0 if left > right else 1.0
            cmd.linear.x = -self.V * 0.5
            cmd.angular.z = self.W * 0.8 * self.rev_dir

        # ── TURN_RIGHT (in progress): CW rotation (positive ω) ─────
        elif self.state == 'TURN_RIGHT':
            self.phase += 1
            heading_err = angle_diff(self.target_heading, self.th)

            if self.phase > self.TURN_TIMEOUT:
                # Took too long → REVERSE
                self.state = 'REVERSE'
                self.phase = 0
                self.rev_dir = -1.0 if left > right else 1.0
                cmd.linear.x = -self.V * 0.5
                cmd.angular.z = self.W * 0.8 * self.rev_dir

            elif abs(heading_err) < 0.2:
                if front > self.FRONT_STOP:
                    # Turn complete, front clear → resume following
                    self.state = 'FOLLOW'
                    self.phase = 0
                    self.stuck = 0
                    self.cooldown = 12
                else:
                    # Front still blocked → add another 90° (U-turn)
                    self.target_heading += math.pi / 2
                    self.phase = 0
            else:
                # Rotate CW while backing up to keep head clear of walls
                cmd.linear.x = -self.V * 0.3
                cmd.angular.z = self.W         # positive = CW = right
                # Early exit if front opens up
                if self.phase > 5 and front > self.FRONT_STOP + 1.0:
                    self.state = 'FOLLOW'
                    self.phase = 0
                    self.stuck = 0
                    self.cooldown = 12

        # ── TURN_LEFT (in progress): advance then curve CCW ─────────
        elif self.state == 'TURN_LEFT':
            self.phase += 1

            if front < self.FRONT_DANGER:
                self.state = 'REVERSE'
                self.phase = 0
                self.rev_dir = -1.0
                cmd.linear.x = -self.V * 0.5
                cmd.angular.z = -self.W * 0.8

            elif self.phase > self.TURN_TIMEOUT:
                self.state = 'FOLLOW'
                self.phase = 0
                self.cooldown = 10

            elif self.phase <= self.LEFT_ADV:
                # Phase 1: drive forward past the opening
                cmd.linear.x = self.V * 0.8
                cmd.angular.z = 0.0

            else:
                # Phase 2: curve left (slow forward + CCW rotation)
                heading_err = angle_diff(self.target_heading, self.th)
                if abs(heading_err) < 0.2 and left < 3.0:
                    self.state = 'FOLLOW'
                    self.phase = 0
                    self.cooldown = 10
                else:
                    cmd.linear.x = self.V * 0.15
                    cmd.angular.z = -self.W    # negative = CCW = left

        # ── Trigger TURN_RIGHT: wall ahead ──────────────────────────
        elif front < self.FRONT_STOP:
            self.state = 'TURN_RIGHT'
            self.phase = 0
            self.target_heading = self.th + math.pi / 2
            cmd.linear.x = -self.V * 0.3
            cmd.angular.z = self.W

        # ── Trigger TURN_LEFT: opening on the left ──────────────────
        elif (left > self.LEFT_OPEN
              and self.cooldown <= 0
              and front > self.FRONT_STOP):
            cell = (int(self.px // 5), int(self.py // 5))
            visits = self.visited.get(cell, 0)
            if visits <= 2:
                # Normal left turn
                self.state = 'TURN_LEFT'
                self.phase = 0
                self.target_heading = self.th - math.pi / 2
                cmd.linear.x = self.V * 0.8
                cmd.angular.z = 0.0
            else:
                # Suppress left turn in over-visited cell (breaks loops)
                self.state = 'FOLLOW'
                self.cooldown = 20

        # ── FOLLOW: P-control on left wall ──────────────────────────
        else:
            self.state = 'FOLLOW'
            err = self.LEFT_WANT - left
            steer = max(-self.W * 0.5, min(self.W * 0.5, 0.6 * err))
            cmd.angular.z = steer

            if front > 10.0:
                cmd.linear.x = self.V
            elif front > self.FRONT_STOP:
                f = (front - self.FRONT_STOP) / (10.0 - self.FRONT_STOP)
                cmd.linear.x = self.V * max(0.4, f)
            else:
                cmd.linear.x = self.V * 0.3

        # ---- Logging (on state change or every 50 ticks) ----
        if self.state != prev_state or self.step_n % 50 == 0:
            self.get_logger().info(
                f'[{self.state:11s}] L={left:.1f} F={front:.1f} R={right:.1f}'
                f' ({self.px:.1f},{self.py:.1f})'
                f' cells={len(self.visited)}')

        self.cmd_pub.publish(cmd)

    # ── MQTT telemetry (Extra 6) ─────────────────────────────────────

    def _publish_mqtt(self):
        if not self.mqtt_client:
            return
        try:
            payload = json.dumps({
                'robot': self.name,
                'x': round(self.px, 2),
                'y': round(self.py, 2),
                'theta': round(self.th, 2),
                'vel': round(self.vel, 3),
                'battery': round(self.battery, 1),
                'state': self.state,
                'cells': len(self.visited),
                'steps': self.step_n,
                't': round(time.time(), 1),
            })
            self.mqtt_client.publish(
                f'{self.mqtt_topic}/{self.name}', payload, qos=0)
        except Exception:
            pass

    # ── ROS 2 Diagnostics (Extra 8) ──────────────────────────────────

    def _publish_diagnostics(self):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()

        scan_age = time.time() - self.last_scan_t
        OK = DiagnosticStatus.OK
        WARN = DiagnosticStatus.WARN
        ERROR = DiagnosticStatus.ERROR

        def _status(name, hw_id, level, message, kvs):
            s = DiagnosticStatus()
            s.name = f'{self.name}: {name}'
            s.hardware_id = hw_id
            s.level = level
            s.message = message
            s.values = [KeyValue(key=k, value=str(v)) for k, v in kvs.items()]
            return s

        arr.status = [
            _status('Laser', 'lidar',
                    OK if scan_age < 0.5 else WARN if scan_age < 2 else ERROR,
                    'ok' if scan_age < 0.5 else f'{scan_age:.1f}s',
                    {'age': f'{scan_age:.2f}'}),
            _status('Motion', 'drive',
                    WARN if abs(self.vel) < 0.01 else OK,
                    self.state,
                    {'vel': f'{self.vel:.2f}', 'state': self.state}),
            _status('Battery', 'battery',
                    OK if self.battery > 50 else WARN if self.battery > 20 else ERROR,
                    f'{self.battery:.0f}%',
                    {'pct': f'{self.battery:.1f}'}),
            _status('Navigation', 'nav', OK,
                    f'{len(self.visited)} cells',
                    {'cells': str(len(self.visited)),
                     'x': f'{self.px:.1f}', 'y': f'{self.py:.1f}'}),
            _status('MQTT', 'iot',
                    OK if self.mqtt_client else WARN,
                    'connected' if self.mqtt_client else 'off', {}),
        ]
        self.diag_pub.publish(arr)


# ─── Entry point ─────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = WallFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.mqtt_client:
            node.mqtt_client.loop_stop()
            node.mqtt_client.disconnect()
        node.cmd_pub.publish(Twist())   # stop the robot
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
