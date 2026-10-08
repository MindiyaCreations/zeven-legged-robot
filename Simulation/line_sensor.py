#!/usr/bin/env python3
"""
line_sensor.py - 8-Channel IR Line Following Sensor Array for Dog Quadruped.

Sensor Configuration:
    - 8 IR emitter/detector pairs
    - 1.1 cm (0.011 m) pitch between adjacent sensors
    - Total sensor span: 7.7 cm (from -3.85 cm to +3.85 cm)
    - Line width: 3.0 cm (detectable by 2-3 sensors simultaneously)
    - Track geometry: Two 200cm straight lines, two 200cm radius U-turns

Usage:
    python3 line_sensor.py              # Run live terminal sensor monitor
    python3 line_sensor.py --rate 30    # Run monitor at 30 Hz
"""

import sys
import time
import math
import argparse
import subprocess
import re

# 8 Sensor lateral offsets in meters relative to sensor bar center
# Spacing: 1.1 cm (0.011 m)
SENSOR_COUNT = 8
SENSOR_SPACING_M = 0.011
SENSOR_OFFSETS_M = [(-3.5 + i) * SENSOR_SPACING_M for i in range(SENSOR_COUNT)]
# [-0.0385, -0.0275, -0.0165, -0.0055, +0.0055, +0.0165, +0.0275, +0.0385]

# Track parameters (200 cm scale)
TRACK_R = 2.00          # 2.0 m radius U-turns
TRACK_L = 2.00          # 2.0 m straight length
LINE_WIDTH = 0.03       # 3.0 cm line width
LINE_HALF_WIDTH = LINE_WIDTH / 2.0  # 0.015 m (1.5 cm)
SENSOR_DETECTION_RANGE_M = 0.06     # 6.0 cm (60 mm) maximum sensor detection range


try:
    from gz import transport
    from gz.msgs.pose_v_pb2 import Pose_V
    GZ_NATIVE_AVAILABLE = True
except ImportError:
    GZ_NATIVE_AVAILABLE = False


class LineSensorArray:
    """
    Simulates and reads the 8-channel IR reflectance sensor array mounted
    at the front of the quadruped robot.
    """
    def __init__(self, sensor_x_offset_body: float = -0.050):
        # Sensor bar position relative to robot body center:
        # In body frame: X = -0.050 (in front of front legs), Y = -0.018 (down), Z = lateral
        self.sensor_x_offset = sensor_x_offset_body
        self.offsets = SENSOR_OFFSETS_M
        self.last_valid_error = 0.0
        self.latest_pose = (0.0, 2.0, 0.054, 0.0)

        if GZ_NATIVE_AVAILABLE:
            self.node = transport.Node()
            self.node.subscribe(Pose_V, "/world/dog_world/pose/info", self._on_pose)

    def _on_pose(self, msg):
        for p in msg.pose:
            if p.name == "dog_robot":
                x = p.position.x
                y = p.position.y
                z = p.position.z
                qx = p.orientation.x
                qy = p.orientation.y
                qz = p.orientation.z
                qw = p.orientation.w
                # Compute yaw from quaternion (rotation about Z)
                siny_cosp = 2.0 * (qw * qz + qx * qy)
                cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
                yaw = math.atan2(siny_cosp, cosy_cosp)
                self.latest_pose = (x, y, z, yaw)
                break

    def get_robot_pose_from_gazebo(self):
        """Fetches the real-time robot world pose (X, Y, Yaw) from Gazebo."""
        if GZ_NATIVE_AVAILABLE or self.latest_pose is not None:
            return self.latest_pose

        try:
            out = subprocess.check_output(
                ["gz", "topic", "-e", "-t", "/world/dog_world/pose/info", "-n", "1"],
                text=True, timeout=0.1
            )
            pattern = (
                r'name:\s*"dog_robot"[\s\S]*?position\s*\{\s*x:\s*([-\d\.e]+)\s*y:\s*([-\d\.e]+)\s*z:\s*([-\d\.e]+)'
                r'[\s\S]*?orientation\s*\{\s*x:\s*([-\d\.e]+)\s*y:\s*([-\d\.e]+)\s*z:\s*([-\d\.e]+)\s*w:\s*([-\d\.e]+)'
            )
            m = re.search(pattern, out)
            if m:
                x = float(m.group(1))
                y = float(m.group(2))
                z = float(m.group(3))
                qx = float(m.group(4))
                qy = float(m.group(5))
                qz = float(m.group(6))
                qw = float(m.group(7))
                siny_cosp = 2.0 * (qw * qz + qx * qy)
                cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
                yaw = math.atan2(siny_cosp, cosy_cosp)
                self.latest_pose = (x, y, z, yaw)
                return x, y, z, yaw
        except Exception:
            pass
        return self.latest_pose

    def distance_to_track_centerline(self, px: float, py: float) -> float:
        """
        Calculates the Euclidean distance from a point (px, py) to the nearest
        point on the line-following track centerline.
        Track geometry:
          - Top straight: y = +2.0m, x in [-1.0m, +1.0m]
          - Bottom straight: y = -2.0m, x in [-1.0m, +1.0m]
          - Right U-turn: circle around (+1.0m, 0.0m) with radius R = 2.0m, x >= 1.0m
          - Left U-turn: circle around (-1.0m, 0.0m) with radius R = 2.0m, x <= -1.0m
        """
        half_l = TRACK_L / 2.0  # 1.0 m
        r = TRACK_R             # 2.0 m

        # 1. Right U-turn region (x >= +1.0)
        if px >= half_l:
            dist_to_center = math.hypot(px - half_l, py)
            return abs(dist_to_center - r)

        # 2. Left U-turn region (x <= -1.0)
        elif px <= -half_l:
            dist_to_center = math.hypot(px - (-half_l), py)
            return abs(dist_to_center - r)

        # 3. Straight sections region (-1.0 < x < +1.0)
        else:
            # Nearest straight line is either top (y = +r) or bottom (y = -r)
            dist_top = abs(py - r)
            dist_bot = abs(py - (-r))
            return min(dist_top, dist_bot)

    def read_sensors_from_pose(self, rx: float, ry: float, yaw: float, rz: float = None):
        """
        Calculates the 8 IR sensor readings (0.0 to 1.0) given the robot's world pose.
        Detection range is 6.0 cm (0.06 m).
        1.0 = White line fully detected
        0.0 = Black floor / Out of detection range
        """
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        # Sensor bar center in world:
        # Front offset along robot forward heading
        # Robot forward is along body direction:
        bar_cx = rx + self.sensor_x_offset * cos_y
        bar_cy = ry + self.sensor_x_offset * sin_y

        # Lateral unit vector (perpendicular to forward): (-sin_y, cos_y)
        lat_x = -sin_y
        lat_y = cos_y

        # Height attenuation factor (sensor detection range: 6.0 cm)
        height_attenuation = 1.0
        if rz is not None:
            # Robot body roll is +pi/2, sensor mounted at Y=-0.018 in body frame
            z_sensor = max(0.0, rz - 0.018)
            if z_sensor > SENSOR_DETECTION_RANGE_M:
                return [0.0] * SENSOR_COUNT
            # Reflection drops off as sensor height approaches 6.0 cm
            height_attenuation = max(0.0, 1.0 - (z_sensor / SENSOR_DETECTION_RANGE_M) ** 2)

        readings = []
        for offset in self.offsets:
            # Sensor position in world:
            sx = bar_cx + offset * lat_x
            sy = bar_cy + offset * lat_y

            # Distance to line centerline
            dist = self.distance_to_track_centerline(sx, sy)

            # IR beam response model with 6.0 cm detection range:
            # Full reflection inside line half-width (1.5 cm)
            # Smooth optical rolloff from line edge (1.5 cm) up to 6.0 cm detection range
            # 0.0 outside 6.0 cm detection range
            if dist <= LINE_HALF_WIDTH:
                val = 1.0
            elif dist <= SENSOR_DETECTION_RANGE_M:
                val = max(0.0, 1.0 - (dist - LINE_HALF_WIDTH) / (SENSOR_DETECTION_RANGE_M - LINE_HALF_WIDTH))
            else:
                val = 0.0

            readings.append(val * height_attenuation)

        return readings

    def process_readings(self, readings):
        """
        Computes line detection status and lateral error (in mm).
        Returns:
            - readings: list of 8 floats [0.0..1.0]
            - error_mm: lateral offset error in mm (-38.5 to +38.5 mm)
            - on_line: bool (True if line is detected under sensor bar)
            - status_str: 'ON_LINE', 'LOST_LEFT', 'LOST_RIGHT'
        """
        total_weight = sum(readings)

        if total_weight < 0.15:
            # Line lost: remember last direction
            status = "LOST_LEFT" if self.last_valid_error < 0 else "LOST_RIGHT"
            return readings, self.last_valid_error, False, status

        # Weighted centroid error: sum(reading * offset) / sum(reading)
        weighted_sum = sum(r * off for r, off in zip(readings, self.offsets))
        error_m = weighted_sum / total_weight
        error_mm = error_m * 1000.0  # convert to mm
        self.last_valid_error = error_mm

        return readings, error_mm, True, "ON_LINE"

    def read(self):
        """Reads current pose and returns processed sensor data."""
        pose = self.get_robot_pose_from_gazebo()
        if pose is None:
            pose = (0.0, 2.0, 0.054, 0.0)
        rx, ry, rz, yaw = pose
        raw = self.read_sensors_from_pose(rx, ry, yaw, rz=rz)
        return self.process_readings(raw)

    def format_bar(self, readings) -> str:
        """Renders an ASCII visualization of the 8 sensors."""
        chars = []
        for r in readings:
            if r > 0.75:
                chars.append("██")
            elif r > 0.40:
                chars.append("▓▓")
            elif r > 0.15:
                chars.append("░░")
            else:
                chars.append("··")
        return "[" + " ".join(chars) + "]"


def main():
    parser = argparse.ArgumentParser(description="8-Channel IR Line Following Sensor Monitor")
    parser.add_argument("--rate", type=float, default=20.0, help="Refresh rate in Hz (default: 20)")
    args = parser.parse_args()

    sensor = LineSensorArray()
    dt = 1.0 / args.rate

    print("=" * 75)
    print("  8-Channel IR Line Following Sensor Array Monitor")
    print(f"  Sensors: 8 | Spacing: {SENSOR_SPACING_M*1000:.1f} mm | Span: {SENSOR_SPACING_M*7*1000:.1f} mm")
    print(f"  Detection Range: {SENSOR_DETECTION_RANGE_M*1000:.1f} mm (6.0 cm) | Line Width: {LINE_WIDTH*1000:.0f} mm")
    print("=" * 75)
    print("  S1    S2    S3    S4    S5    S6    S7    S8")
    print("-38.5 -27.5 -16.5  -5.5  +5.5 +16.5 +27.5 +38.5 mm\n")

    try:
        while True:
            readings, error_mm, on_line, status = sensor.read()
            bar = sensor.format_bar(readings)

            # Active diode indicators
            digits = " ".join(f"{int(round(r*9))}" for r in readings)

            sys.stdout.write(
                f"\r{bar}  Error: {error_mm:+5.1f} mm  Status: {status:<10} (Values: {digits})"
            )
            sys.stdout.flush()
            time.sleep(dt)

    except KeyboardInterrupt:
        print("\n\nSensor monitor stopped.")


if __name__ == "__main__":
    main()
