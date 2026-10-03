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

# Leg-to-Motor Pairs for the 5-Bar Mechanism
LEG_PAIRS = {
    "FL": {
        "name": "Front Left Leg (FL)",
        "m1_joint": "left_front_1",
        "m2_joint": "left_front_2",
        "m1_link": "link1",
        "m2_link": "link2",
    },
    "FR": {
        "name": "Front Right Leg (FR)",
        "m1_joint": "right_front_1",
        "m2_joint": "right_front_2",
        "m1_link": "link5",
        "m2_link": "link6",
    },
    "RL": {
        "name": "Rear Left Leg (RL)",
        "m1_joint": "left_back_1",
        "m2_joint": "left_back_2",
        "m1_link": "link3",
        "m2_link": "link4",
    },
    "RR": {
        "name": "Rear Right Leg (RR)",
        "m1_joint": "right_back_1",
        "m2_joint": "right_back_2",
        "m1_link": "link7",
        "m2_link": "link8",
    },
}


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
        """Smoothly sweeps all joints simultaneously back and forth in the SAME direction."""
        max_rad = math.radians(max_angle_deg)
        steps_per_cycle = int(100 / speed)
        dt = 0.02

        print(f"\n>>> Moving ALL 8 joints simultaneously (same direction) by ±{max_angle_deg:.1f}° for {cycles} cycle(s)...")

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

    def sweep_leg_opposite(self, leg_key: str, max_angle_deg: float = 45.0, cycles: int = 2, speed: float = 1.0):
        """
        Smoothly moves the two servo motors in the SAME leg in OPPOSITE (different) directions.
        Motor 1 moves +target while Motor 2 moves -target.
        This produces the scissor motion (opening/closing/extension/flexion) of the 5-bar linkage.
        """
        if leg_key not in LEG_PAIRS:
            print(f"Error: Unknown leg '{leg_key}'. Valid: {list(LEG_PAIRS.keys())}")
            return

        leg = LEG_PAIRS[leg_key]
        m1_j = leg["m1_joint"]
        m2_j = leg["m2_joint"]
        max_rad = math.radians(max_angle_deg)
        steps_per_cycle = int(100 / speed)
        dt = 0.02

        print(f"\n>>> Moving {leg['name']} ({leg['m1_link']} & {leg['m2_link']}) in OPPOSITE directions by ±{max_angle_deg:.1f}°...")
        print(f"    Motor 1 ({m1_j}):  +angle (rotates counter-clockwise)")
        print(f"    Motor 2 ({m2_j}):  -angle (rotates clockwise)")

        for c in range(cycles):
            for step in range(steps_per_cycle):
                t = 2.0 * math.pi * (step / float(steps_per_cycle))
                # Opposite directions: Motor 1 positive, Motor 2 negative
                target_m1 = max_rad * math.sin(t)
                target_m2 = max_rad * math.sin(t)

                self.set_joint_position(m1_j, target_m1)
                self.set_joint_position(m2_j, target_m2)

                d1 = math.degrees(target_m1)
                d2 = math.degrees(target_m2)
                sys.stdout.write(f"\r  Cycle {c+1}/{cycles} | Motor 1: {d1:+6.1f}° <---> Motor 2: {d2:+6.1f}° (Opposite)")
                sys.stdout.flush()
                time.sleep(dt)

        self.set_joint_position(m1_j, 0.0)
        self.set_joint_position(m2_j, 0.0)
        sys.stdout.write(f"\r  Cycle {cycles}/{cycles} | Motor 1:    0.0° <---> Motor 2:    0.0° [Finished]\n")
        sys.stdout.flush()
        time.sleep(0.2)

    def sweep_all_legs_opposite(self, max_angle_deg: float = 40.0, cycles: int = 2, speed: float = 1.0):
        """
        Moves all 4 legs simultaneously with their two motors rotating in OPPOSITE directions.
        In each leg: Motor 1 is +angle, Motor 2 is -angle.
        Causes the quadruped to perform vertical scissor squat / crouching pulses.
        """
        max_rad = math.radians(max_angle_deg)
        steps_per_cycle = int(100 / speed)
        dt = 0.02

        print(f"\n>>> Moving ALL 4 legs with servos in OPPOSITE directions by ±{max_angle_deg:.1f}° for {cycles} cycle(s)...")
        print("    In each leg: Motor 1 rotates +angle, Motor 2 rotates -angle (Scissor / Squat)")

        for c in range(cycles):
            for step in range(steps_per_cycle):
                t = 2.0 * math.pi * (step / float(steps_per_cycle))
                target_m1 = max_rad * math.sin(t)
                target_m2 = -max_rad * math.sin(t)

                for leg in LEG_PAIRS.values():
                    self.set_joint_position(leg["m1_joint"], target_m1)
                    self.set_joint_position(leg["m2_joint"], target_m2)

                d1 = math.degrees(target_m1)
                d2 = math.degrees(target_m2)
                sys.stdout.write(f"\r  Cycle {c+1}/{cycles} | All M1: {d1:+6.1f}° <---> All M2: {d2:+6.1f}°")
                sys.stdout.flush()
                time.sleep(dt)

        # Reset all joints to 0
        self.reset_all_zero()
        sys.stdout.write(f"\r  Cycle {cycles}/{cycles} | All M1:    0.0° <---> All M2:    0.0° [Finished]\n")
        sys.stdout.flush()


def main():
    parser = argparse.ArgumentParser(description="Move Dog Quadruped links in Gazebo Sim (Same vs Different Directions)")
    parser.add_argument("--mode", choices=["opposite", "leg-by-leg", "each", "all"], default="opposite",
                        help="'opposite': move servos of each leg in DIFFERENT directions (default); "
                             "'leg-by-leg': move each leg's two servos in opposite directions sequentially; "
                             "'each': move joints one by one; "
                             "'all': move all joints simultaneously in same direction")
    parser.add_argument("--leg", choices=["FL", "FR", "RL", "RR", "all"], default=None,
                        help="Select a specific leg to move its two servos in opposite directions (FL, FR, RL, RR, or all)")
    parser.add_argument("--angle", type=float, default=45.0,
                        help="Oscillation amplitude in degrees (default: 45.0 for opposite, 90.0 for each)")
    parser.add_argument("--cycles", type=int, default=2,
                        help="Number of back-and-forth oscillations (default: 2)")
    parser.add_argument("--speed", type=float, default=1.0,
                        help="Speed multiplier (default: 1.0, try 1.5 for faster, 0.5 for slower)")
    parser.add_argument("--link", type=str, default=None,
                        help="Move only a single specific link (e.g. link1, link2, ..., link8 or joint name)")
    parser.add_argument("--zero", action="store_true",
                        help="Quickly reset all joints to 0° and exit")
    args = parser.parse_args()

    controller = RobotJointController()

    if args.zero:
        controller.reset_all_zero()
        return

    # Specific single link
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

    # Specific leg selected via --leg
    if args.leg:
        if args.leg == "all":
            controller.sweep_all_legs_opposite(max_angle_deg=args.angle, cycles=args.cycles, speed=args.speed)
        else:
            controller.sweep_leg_opposite(args.leg, max_angle_deg=args.angle, cycles=args.cycles, speed=args.speed)
        return

    # Mode: 'opposite' (default: all 4 legs move their two servos in different directions simultaneously)
    if args.mode == "opposite":
        controller.sweep_all_legs_opposite(max_angle_deg=args.angle, cycles=args.cycles, speed=args.speed)
        return

    # Mode: 'leg-by-leg' (each leg one by one with opposite servo motion)
    if args.mode == "leg-by-leg":
        print("=" * 70)
        print(f" Moving each leg sequentially with its 2 servos in OPPOSITE directions")
        print("=" * 70)
        for idx, leg_key in enumerate(["FL", "FR", "RL", "RR"], 1):
            print(f"\n[{idx}/4] {LEG_PAIRS[leg_key]['name']}")
            controller.sweep_leg_opposite(leg_key, max_angle_deg=args.angle, cycles=args.cycles, speed=args.speed)
        print("\n✓ Finished moving all legs.")
        return

    # Mode: 'all' (all 8 joints in same direction)
    if args.mode == "all":
        angle = args.angle if args.angle != 45.0 else 90.0
        controller.sweep_all_joints(max_angle_deg=angle, cycles=args.cycles, speed=args.speed)
        return

    # Mode: 'each' (sequential 1 by 1)
    if args.mode == "each":
        angle = args.angle if args.angle != 45.0 else 90.0
        print("=" * 60)
        print(f" Moving each of the 8 links sequentially by ±{angle:.1f}°")
        print("=" * 60)
        for idx, item in enumerate(JOINTS_INFO, 1):
            print(f"\n[{idx}/8] Link: {item['link']} (Joint: {item['joint']})")
            controller.sweep_joint(item["joint"], item["desc"], max_angle_deg=angle, cycles=args.cycles, speed=args.speed)
        print("\n✓ Finished moving all links.")
        return


if __name__ == "__main__":
    main()
