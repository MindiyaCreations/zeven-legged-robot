#!/usr/bin/env python3
"""
move_links.py - Control and oscillate robot links in Gazebo Sim.

Moves each link (or all links) back and forth by a specified angle (default 90 degrees)
using Gazebo Transport topics.

Usage:
    python3 move_links.py                 # Move each link one by one by ±90°
    python3 move_links.py --mode all      # Move all 8 links simultaneously
    python3 move_links.py --link link1    # Move only link1
    python3 move_links.py --zero          # Reset all joints to 0°
"""

import sys
import time
import math
import argparse
import subprocess

# Try importing native Gazebo Transport
try:
    from gz import transport
    from gz.msgs.double_pb2 import Double
    GZ_TRANSPORT_AVAILABLE = True
except ImportError:
    GZ_TRANSPORT_AVAILABLE = False


# Joint and Link mapping
JOINTS_INFO = [
    {"joint": "left_front_1",  "link": "link1", "desc": "Front Left  - Motor 1 (link1)"},
    {"joint": "left_front_2",  "link": "link2", "desc": "Front Left  - Motor 2 (link2)"},
    {"joint": "left_back_1",   "link": "link3", "desc": "Back Left   - Motor 1 (link3)"},
    {"joint": "left_back_2",   "link": "link4", "desc": "Back Left   - Motor 2 (link4)"},
    {"joint": "right_front_1", "link": "link5", "desc": "Front Right - Motor 1 (link5)"},
    {"joint": "right_front_2", "link": "link6", "desc": "Front Right - Motor 2 (link6)"},
    {"joint": "right_back_1",  "link": "link7", "desc": "Back Right  - Motor 1 (link7)"},
    {"joint": "right_back_2",  "link": "link8", "desc": "Back Right  - Motor 2 (link8)"},
]

TOPIC_TEMPLATE = "/dog_robot/{joint}/cmd_pos"


class RobotJointController:
    def __init__(self):
        self.use_native = GZ_TRANSPORT_AVAILABLE
        self.publishers = {}

        if self.use_native:
            self.node = transport.Node()
            for item in JOINTS_INFO:
                topic = TOPIC_TEMPLATE.format(joint=item["joint"])
                self.publishers[item["joint"]] = self.node.advertise(topic, Double)
            print("✓ Connected to Gazebo Sim via native gz.transport")
        else:
            print("! gz.transport not found; falling back to CLI 'gz topic'")

    def set_joint_position(self, joint_name: str, angle_rad: float):
        """Send target position to a specific joint."""
        topic = TOPIC_TEMPLATE.format(joint=joint_name)
        if self.use_native and joint_name in self.publishers:
            msg = Double()
            msg.data = float(angle_rad)
            self.publishers[joint_name].publish(msg)
        else:
            subprocess.run([
                "gz", "topic", "-t", topic,
                "-m", "gz.msgs.Double",
                "-p", f"data: {angle_rad}"
            ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def set_all_positions(self, angle_rad: float):
        """Set all joints to the same angle."""
        for item in JOINTS_INFO:
            self.set_joint_position(item["joint"], angle_rad)

    def reset_all_zero(self):
        """Reset all joints to 0 position."""
        print("Resetting all joints to 0°...")
        self.set_all_positions(0.0)
        time.sleep(0.5)

    def sweep_joint(self, joint_name: str, desc: str, max_angle_deg: float = 90.0, cycles: int = 1, speed: float = 1.0):
        """
        Smoothly sweeps a single joint: 0 -> +max_angle -> -max_angle -> 0.
        Uses a sinusoidal trajectory for smooth physical acceleration.
        """
        max_rad = math.radians(max_angle_deg)
        steps_per_cycle = int(100 / speed)
        dt = 0.02  # 50 Hz control loop

        print(f"\n>>> Moving {desc} by ±{max_angle_deg:.1f}° for {cycles} cycle(s)...")

        for c in range(cycles):
            for step in range(steps_per_cycle):
                # Sine wave: 0 -> 1 -> 0 -> -1 -> 0
                t = 2.0 * math.pi * (step / float(steps_per_cycle))
                target = max_rad * math.sin(t)
                self.set_joint_position(joint_name, target)

                current_deg = math.degrees(target)
                bar_len = 20
                norm_pos = int((target / max_rad + 1.0) * (bar_len / 2.0))
                bar = ['-'] * bar_len
                norm_pos = max(0, min(bar_len - 1, norm_pos))
                bar[norm_pos] = '|'
                bar_str = "".join(bar)

                sys.stdout.write(f"\r  Cycle {c+1}/{cycles} [{bar_str}] Angle: {current_deg:+6.1f}°")
                sys.stdout.flush()
                time.sleep(dt)

        # Return to 0
        self.set_joint_position(joint_name, 0.0)
        sys.stdout.write(f"\r  Cycle {cycles}/{cycles} [Finished] Angle:    0.0°                \n")
        sys.stdout.flush()
        time.sleep(0.2)

    def sweep_all_joints(self, max_angle_deg: float = 90.0, cycles: int = 2, speed: float = 1.0):
        """Smoothly sweeps all joints simultaneously back and forth."""
        max_rad = math.radians(max_angle_deg)
        steps_per_cycle = int(100 / speed)
        dt = 0.02

        print(f"\n>>> Moving ALL 8 joints simultaneously by ±{max_angle_deg:.1f}° for {cycles} cycle(s)...")

        for c in range(cycles):
            for step in range(steps_per_cycle):
                t = 2.0 * math.pi * (step / float(steps_per_cycle))
                target = max_rad * math.sin(t)
                self.set_all_positions(target)

                current_deg = math.degrees(target)
                sys.stdout.write(f"\r  Cycle {c+1}/{cycles} Angle: {current_deg:+6.1f}°")
                sys.stdout.flush()
                time.sleep(dt)

        self.set_all_positions(0.0)
        sys.stdout.write(f"\r  Cycle {cycles}/{cycles} Angle:    0.0° (Done)\n")
        sys.stdout.flush()


def main():
    parser = argparse.ArgumentParser(description="Move Dog Quadruped links 90° back and forth in Gazebo Sim")
    parser.add_argument("--mode", choices=["each", "all"], default="each",
                        help="'each': move links one after the other; 'all': move all simultaneously")
    parser.add_argument("--angle", type=float, default=90.0,
                        help="Oscillation amplitude in degrees (default: 90.0)")
    parser.add_argument("--cycles", type=int, default=1,
                        help="Number of back-and-forth oscillations (default: 1 for 'each', 2 for 'all')")
    parser.add_argument("--speed", type=float, default=1.0,
                        help="Speed multiplier (default: 1.0, try 1.5 for faster, 0.5 for slower)")
    parser.add_argument("--link", type=str, default=None,
                        help="Move only a specific link (e.g. link1, link2, ..., link8 or joint name)")
    parser.add_argument("--zero", action="store_true",
                        help="Quickly reset all joints to 0° and exit")
    args = parser.parse_args()

    controller = RobotJointController()

    if args.zero:
        controller.reset_all_zero()
        return

    # If user specified a single link/joint
    if args.link:
        target_item = None
        for item in JOINTS_INFO:
            if args.link in (item["link"], item["joint"]):
                target_item = item
                break
        if not target_item:
            print(f"Error: Unknown link '{args.link}'. Valid choices: {[x['link'] for x in JOINTS_INFO]}")
            sys.exit(1)
        controller.sweep_joint(target_item["joint"], target_item["desc"], max_angle_deg=args.angle, cycles=args.cycles, speed=args.speed)
        return

    # Mode: 'all'
    if args.mode == "all":
        cycles = args.cycles if args.cycles > 1 else 2
        controller.sweep_all_joints(max_angle_deg=args.angle, cycles=cycles, speed=args.speed)
        return

    # Mode: 'each' (sequential)
    print("=" * 60)
    print(f" Moving each of the 8 links sequentially by ±{args.angle:.1f}°")
    print("=" * 60)
    for idx, item in enumerate(JOINTS_INFO, 1):
        print(f"\n[{idx}/8] Link: {item['link']} (Joint: {item['joint']})")
        controller.sweep_joint(item["joint"], item["desc"], max_angle_deg=args.angle, cycles=args.cycles, speed=args.speed)

    print("\n✓ Finished moving all links.")


if __name__ == "__main__":
    main()
