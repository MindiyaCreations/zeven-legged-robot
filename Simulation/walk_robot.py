#!/usr/bin/env python3
"""
walk_robot.py - Gait and Locomotion Controller for Gazebo Sim based on Lowrie Quadruped.

Implements the complete inverse kinematics and gait patterns from the Arduino codebase
in Simulation/source_data/lowrie (lowrie.ino, servo.ino, patterns.ino, shift.ino, counter.ino, path.ino).

Usage:
    python3 walk_robot.py                    # Walk forward continuously
    python3 walk_robot.py --cycles 5         # Walk forward for 5 gait cycles
    python3 walk_robot.py --action turn_left # Turn left
    python3 walk_robot.py --action turn_right# Turn right
    python3 walk_robot.py --action backward  # Walk backward
    python3 walk_robot.py --action stand     # Move to standard standing stance (0.0 rad)
    python3 walk_robot.py --action crouch    # Move to low crouch stance (H=80mm)
"""

import sys
import time
import math
import argparse
import signal
import subprocess

# Native Gazebo Sim Transport
try:
    from gz import transport
    from gz.msgs.double_pb2 import Double
    GZ_TRANSPORT_AVAILABLE = True
except ImportError:
    GZ_TRANSPORT_AVAILABLE = False


# -----------------------------------------------------------------------------
# Robot Joint Mappings
# -----------------------------------------------------------------------------
JOINTS = [
    # Left front leg
    {"joint": "left_front_1", "leg": "FL", "motor": 1, "link": "link1"},
    {"joint": "left_front_2", "leg": "FL", "motor": 2, "link": "link2"},
    # Left back leg
    {"joint": "left_back_1",  "leg": "RL", "motor": 1, "link": "link3"},
    {"joint": "left_back_2",  "leg": "RL", "motor": 2, "link": "link4"},
    # Right front leg
    {"joint": "right_front_1","leg": "FR", "motor": 1, "link": "link5"},
    {"joint": "right_front_2","leg": "FR", "motor": 2, "link": "link6"},
    # Right back leg
    {"joint": "right_back_1", "leg": "RR", "motor": 1, "link": "link7"},
    {"joint": "right_back_2", "leg": "RR", "motor": 2, "link": "link8"},
]

TOPIC_TEMPLATE = "/dog_robot/{joint}/cmd_pos"


# -----------------------------------------------------------------------------
# Lowrie Kinematics Engine (Port of servo.ino: _calculateMotorAngle)
# -----------------------------------------------------------------------------
# ---------------------------------------------------------------------------
# CALIBRATED PARAMETERS (measured from the actual SolidWorks model)
# ---------------------------------------------------------------------------
#  Upper arm (servo horn length)    : 50.5 mm  — avg of link1,3,5,7 from STL
#  Lower rod (connecting rod)       : 76.5 mm  — arm × Lowrie ratio (106/70)
#  Half inter-motor distance        : 6.1  mm  — (12.2 mm total, from URDF joints)
#  Neutral standing height          : 54.6 mm  — measured in Gazebo at joint = 0
#  Swing lift clearance             : 18   mm  — stance / 3  (≈ Lowrie's 40/120 ratio)
#  Shift-forward init offset        : -6   mm  — Lowrie -14 × (54.6 / 120)
#  Walk speed (stride/tick)         : 1.0       — Lowrie 2.0 × (54.6 / 120)
# ---------------------------------------------------------------------------

class LowrieKinematics:
    """
    Inverse kinematics for the 5-bar linkage parallel leg mechanism.

    Measured from Dog Final Final.SLDASM:
      Upper link (servo arm)  : 50.5 mm  (avg of Motor-1 arms: link1,3,5,7)
      Lower rod (coupler rod) : 76.5 mm  (arm × Lowrie arm/rod ratio 1.514)
      Half inter-motor dist   : 6.1  mm  (12.2 mm measured from URDF joint origins)
      Standing height H₀      : 54.6 mm  (shaft world-Z at robot pose z=0.0557 m)
    """
    def __init__(self, upper_link: float = 50.5, lower_link: float = 76.5, half_motor_dist: float = 6.1):
        self.a = upper_link          # servo arm length [mm]
        self.b = lower_link          # coupler/connecting rod length [mm]
        self.half_dist = half_motor_dist  # half inter-motor distance [mm]
        # Precomputed: a² - b²  (used in law-of-cosines form)
        self.a2_minus_b2 = self.a**2 - self.b**2
        self.two_a = 2.0 * self.a

        # Neutral standing angle at actual stance height H=54.6 mm, S=0 mm
        self.stand_angle = self.calculate_motor_angle(54.6, 0.0, 1)

    def calculate_motor_angle(self, Hval: float, Sval: float, motor_num: int) -> float:
        """
        Calculates servo angle in degrees for motor 1 or motor 2 given foot stance (H, S).
        """
        s = -Sval if motor_num == 1 else Sval
        s -= self.half_dist  # Shift relative to motor shoulder position

        Lval = math.sqrt(Hval * Hval + s * s)
        if Lval < 1e-4:
            return 0.0

        # Angle C: angle of line (motor -> foot) with vertical
        cos_c = max(-1.0, min(1.0, Hval / Lval))
        angle_c = math.degrees(math.acos(cos_c))
        if s < 0:
            angle_c = -angle_c

        # Angle B: angle between line (motor -> foot) and upper link
        # Angle B: from law of cosines on triangle (motor→foot, motor→armtip→rod→foot)
        cos_b = max(-1.0, min(1.0, (Lval * Lval + self.a2_minus_b2) / (Lval * self.two_a)))
        angle_b = math.degrees(math.acos(cos_b))

        return 90.0 - angle_b - angle_c

    def leg_to_joint_angles(self, Hval: float, Sval: float):
        """
        Converts (H, S) to joint delta angles in radians relative to CAD standing pose.
        Motor 1: angle increases forward (+X)
        Motor 2: angle decreases forward (+X)
        """
        a1 = self.calculate_motor_angle(Hval, Sval, 1)
        a2 = self.calculate_motor_angle(Hval, Sval, 2)

        # Delta relative to CAD standing baseline
        d1 = math.radians(a1 - self.stand_angle)
        d2 = math.radians(-(a2 - self.stand_angle))
        return d1, d2


# -----------------------------------------------------------------------------
# Lowrie Gait Controller (Port of counter.ino, patterns.ino, shift.ino, path.ino)
# -----------------------------------------------------------------------------
# Leg States
LEG_LINEAR         = 0  # Stance support phase
LEG_BEFORE_LIFTING = 1
LEG_LIFTING        = 2
LEG_LIFTED_BEFORE  = 3  # Swing forward phase (first half)
LEG_LIFTED_AFTER   = 4  # Swing forward phase (second half)
LEG_LOWERING       = 5  # Touchdown
LEG_AFTER_LOWERING = 6

STATE_NAMES = {
    LEG_LINEAR:         "STANCE",
    LEG_BEFORE_LIFTING: "PRE_LIFT",
    LEG_LIFTING:        "LIFTING",
    LEG_LIFTED_BEFORE:  "SWING_1",
    LEG_LIFTED_AFTER:   "SWING_2",
    LEG_LOWERING:       "LOWERING",
    LEG_AFTER_LOWERING: "TOUCHDN",
}


class LegData:
    def __init__(self):
        self.hight = 120.0
        self.shift = 0.0
        self.state = LEG_LINEAR
        self.count = 0
        self.lift_point = 5
        self.speed = 2.0
        self.leg_lift_now = 0.0
        self.shift_buffer = 0.0


class LowrieGaitController:
    def __init__(self, height_default: float = 54.6, lift_height: float = 18.0, speed: float = 1.0):
        self.kinematics = LowrieKinematics()

        # Gait cycle timing
        self.full_cycle = 64
        self.half_cycle = 32
        self.quarter_cycle = 16
        self.legs_pair_shift = 16

        # Pattern parameters (calibrated for actual model dimensions)
        self.height_default = height_default  # 54.6 mm standing height
        self.lift_default = lift_height        # 18 mm swing clearance
        self.speed_param = speed               # stride mm per tick
        self.shift_forward_init = -6.0         # body CoM forward lean offset [mm]

        # Compensation constants (scaled proportionally from Lowrie)
        self.rock_compensation = 3.0   # Lowrie 6 × (54.6/120)
        self.lifting_speed = 5.0       # Lowrie 10 × (54.6/120)
        self.lowering_speed = 3.0      # Lowrie 6 × (54.6/120)

        # Phase height compensations (scaled from Lowrie)
        self.lifting_leg_comp = 4.0    # Lowrie 8 × (54.6/120)
        self.pair_leg_comp = 1.0       # Lowrie 2 × (54.6/120)
        self.nearby_leg_comp = 1.0     # Lowrie 2 × (54.6/120)
        self.opposite_leg_comp = 2.0   # Lowrie 4 × (54.6/120)

        # Legs
        self.legs = {
            "FL": LegData(),
            "FR": LegData(),
            "RL": LegData(),
            "RR": LegData(),
        }

        # Initialize legs
        self.reset_standing()

    def reset_standing(self):
        """Reset all legs to standard standing position."""
        for leg in self.legs.values():
            leg.hight = self.height_default
            leg.shift = 0.0
            leg.state = LEG_LINEAR
            leg.count = 0
            leg.lift_point = int(self.speed_param) + 3
            leg.speed = self.speed_param
            leg.leg_lift_now = 0.0
            leg.shift_buffer = 0.0

    def _get_leg_state(self, counter: int, lift_point: int) -> int:
        if counter < lift_point:
            return LEG_LIFTED_AFTER
        elif counter > self.full_cycle - lift_point:
            return LEG_LIFTED_BEFORE
        elif counter == lift_point:
            return LEG_LOWERING
        elif counter == self.full_cycle - lift_point:
            return LEG_LIFTING
        elif counter == lift_point + 1:
            return LEG_AFTER_LOWERING
        elif counter == self.full_cycle - lift_point - 1:
            return LEG_BEFORE_LIFTING
        else:
            return LEG_LINEAR

    def _get_rock_forward(self, state: int) -> float:
        if state in [LEG_BEFORE_LIFTING, LEG_AFTER_LOWERING]:
            return self.rock_compensation / 2.0
        elif state in [LEG_LIFTING, LEG_LIFTED_BEFORE, LEG_LIFTED_AFTER, LEG_LOWERING]:
            return self.rock_compensation
        return 0.0

    def _get_leg_shift_forward(self, counter: int, state: int, quick_mult: float, side_speed: float, shift_buf: float) -> float:
        shift_buf += side_speed
        if state == LEG_LIFTED_AFTER:
            shift_buf = -counter * quick_mult * side_speed
        elif state == LEG_LIFTED_BEFORE:
            shift_buf = (self.full_cycle - counter) * quick_mult * side_speed
        elif state == LEG_LOWERING:
            shift_buf = (counter - self.half_cycle) * side_speed
        return shift_buf

    def _update_leg_lift(self, current_lift: float, state: int) -> float:
        target = -self.lift_default
        if state in [LEG_LIFTED_BEFORE, LEG_LIFTED_AFTER, LEG_LIFTING]:
            if current_lift > target:
                return max(target, current_lift - self.lifting_speed)
            return target
        elif state == LEG_LOWERING:
            if current_lift < 0:
                return min(0.0, current_lift + self.lowering_speed)
            return 0.0
        return 0.0

    def step(self, tick: int, speed_l: float, speed_r: float, walk_forward: bool = True):
        """
        Executes one gait tick (0 to 63) and returns joint target angles for all 8 joints.
        """
        # 1. Update cycle counters for 4 legs (counter.ino)
        fl = self.legs["FL"]
        fr = self.legs["FR"]
        rl = self.legs["RL"]
        rr = self.legs["RR"]

        fl.count = tick % self.full_cycle
        fr.count = (fl.count + self.half_cycle) % self.full_cycle

        if walk_forward:
            rr.count = (fl.count - self.legs_pair_shift) % self.full_cycle
        else:
            rr.count = (fl.count + self.legs_pair_shift) % self.full_cycle
        rl.count = (rr.count + self.half_cycle) % self.full_cycle

        # Set leg speeds
        fl.speed = speed_l if walk_forward else -speed_l
        rl.speed = speed_l if walk_forward else -speed_l
        fr.speed = speed_r if walk_forward else -speed_r
        rr.speed = speed_r if walk_forward else -speed_r

        # Quick shift multipliers
        fl.lift_point = max(3, int(abs(fl.speed)) + 3)
        fr.lift_point = max(3, int(abs(fr.speed)) + 3)
        rl.lift_point = fl.lift_point
        rr.lift_point = fr.lift_point

        quick_mult_l = (self.half_cycle - fl.lift_point) / float(fl.lift_point)
        quick_mult_r = (self.half_cycle - fr.lift_point) / float(fr.lift_point)

        # 2. Determine leg states
        fl.state = self._get_leg_state(fl.count, fl.lift_point)
        fr.state = self._get_leg_state(fr.count, fr.lift_point)
        rl.state = self._get_leg_state(rl.count, rl.lift_point)
        rr.state = self._get_leg_state(rr.count, rr.lift_point)

        # 3. Calculate forward shifts (shift.ino)
        fl.shift_buffer = self._get_leg_shift_forward(fl.count, fl.state, quick_mult_l, fl.speed, fl.shift_buffer)
        fr.shift_buffer = self._get_leg_shift_forward(fr.count, fr.state, quick_mult_r, fr.speed, fr.shift_buffer)
        rl.shift_buffer = self._get_leg_shift_forward(rl.count, rl.state, quick_mult_l, rl.speed, rl.shift_buffer)
        rr.shift_buffer = self._get_leg_shift_forward(rr.count, rr.state, quick_mult_r, rr.speed, rr.shift_buffer)

        # Center-of-mass rock compensation
        rock_forward = (self._get_rock_forward(rl.state) + self._get_rock_forward(rr.state)
                        - self._get_rock_forward(fl.state) - self._get_rock_forward(fr.state))

        fl.shift = rock_forward + fl.shift_buffer + self.shift_forward_init
        fr.shift = rock_forward + fr.shift_buffer + self.shift_forward_init
        rl.shift = rock_forward + rl.shift_buffer + self.shift_forward_init
        rr.shift = rock_forward + rr.shift_buffer + self.shift_forward_init

        # 4. Calculate heights and lifting (patterns.ino)
        fl.leg_lift_now = self._update_leg_lift(fl.leg_lift_now, fl.state)
        fr.leg_lift_now = self._update_leg_lift(fr.leg_lift_now, fr.state)
        rl.leg_lift_now = self._update_leg_lift(rl.leg_lift_now, rl.state)
        rr.leg_lift_now = self._update_leg_lift(rr.leg_lift_now, rr.state)

        # Phase height compensation buffer
        phase_fl = phase_fr = phase_rl = phase_rr = 0.0
        for leg_name, leg_obj in [("FL", fl), ("FR", fr), ("RL", rl), ("RR", rr)]:
            if leg_obj.state in [LEG_LIFTING, LEG_LOWERING, LEG_LIFTED_BEFORE, LEG_LIFTED_AFTER]:
                if leg_name == "FL":
                    phase_fl += self.lifting_leg_comp
                    phase_fr += self.pair_leg_comp
                    phase_rl += self.nearby_leg_comp
                    phase_rr -= self.opposite_leg_comp
                elif leg_name == "FR":
                    phase_fr += self.lifting_leg_comp
                    phase_fl += self.pair_leg_comp
                    phase_rr += self.nearby_leg_comp
                    phase_rl -= self.opposite_leg_comp
                elif leg_name == "RL":
                    phase_rl += self.lifting_leg_comp
                    phase_rr += self.pair_leg_comp
                    phase_fl += self.nearby_leg_comp
                    phase_fr -= self.opposite_leg_comp
                elif leg_name == "RR":
                    phase_rr += self.lifting_leg_comp
                    phase_rl += self.pair_leg_comp
                    phase_fr += self.nearby_leg_comp
                    phase_fl -= self.opposite_leg_comp

        fl.hight = self.height_default + fl.leg_lift_now + phase_fl
        fr.hight = self.height_default + fr.leg_lift_now + phase_fr
        rl.hight = self.height_default + rl.leg_lift_now + phase_rl
        rr.hight = self.height_default + rr.leg_lift_now + phase_rr

        # 5. Convert (height, shift) to joint angles
        joint_targets = {}
        for leg_name, leg_obj in self.legs.items():
            # Clamp height to kinematic limits for model arm=50.5mm, rod=76.5mm
            h_clamped = max(37.0, min(65.0, leg_obj.hight))
            s_clamped = max(-30.0, min(30.0, leg_obj.shift))
            d1, d2 = self.kinematics.leg_to_joint_angles(h_clamped, s_clamped)

            if leg_name == "FL":
                joint_targets["left_front_1"] = d1
                joint_targets["left_front_2"] = d2
            elif leg_name == "RL":
                joint_targets["left_back_1"] = d1
                joint_targets["left_back_2"] = d2
            elif leg_name == "FR":
                joint_targets["right_front_1"] = d1
                joint_targets["right_front_2"] = d2
            elif leg_name == "RR":
                joint_targets["right_back_1"] = d1
                joint_targets["right_back_2"] = d2

        return joint_targets


# -----------------------------------------------------------------------------
# Gazebo Sim Communication Bridge
# -----------------------------------------------------------------------------
class GazeboBridge:
    def __init__(self):
        self.use_native = GZ_TRANSPORT_AVAILABLE
        self.publishers = {}

        if self.use_native:
            self.node = transport.Node()
            for item in JOINTS:
                topic = TOPIC_TEMPLATE.format(joint=item["joint"])
                self.publishers[item["joint"]] = self.node.advertise(topic, Double)
            print("✓ Gazebo Sim Transport: Connected (Native Python)")
        else:
            print("! Gazebo Sim Transport: Fallback (CLI subprocess)")

    def send_joint_positions(self, joint_angles: dict):
        """Sends target positions to all joints."""
        for joint, angle in joint_angles.items():
            if self.use_native and joint in self.publishers:
                msg = Double()
                msg.data = float(angle)
                self.publishers[joint].publish(msg)
            else:
                topic = TOPIC_TEMPLATE.format(joint=joint)
                subprocess.run([
                    "gz", "topic", "-t", topic,
                    "-m", "gz.msgs.Double",
                    "-p", f"data: {angle}"
                ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def reset_to_stand(self):
        """Smoothly reset all 8 joints to 0.0 rad (standing CAD pose)."""
        zero_angles = {item["joint"]: 0.0 for item in JOINTS}
        for _ in range(5):
            self.send_joint_positions(zero_angles)
            time.sleep(0.02)


# -----------------------------------------------------------------------------
# Main Application
# -----------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="Lowrie Walking Robot Controller for Gazebo Sim")
    parser.add_argument("--action", choices=["walk", "backward", "turn_left", "turn_right", "stand", "crouch"],
                        default="walk", help="Action to execute")
    parser.add_argument("--cycles", type=int, default=0, help="Number of gait cycles (0 = continuous)")
    parser.add_argument("--speed", type=float, default=1.0, help="Walking speed in mm/tick (default 1.0)")
    parser.add_argument("--height", type=float, default=54.6, help="Stance height in mm (default 54.6, = actual model)")
    parser.add_argument("--lift", type=float, default=18.0, help="Leg lift clearance in mm (default 18)")
    parser.add_argument("--delay", type=float, default=24.0, help="Loop delay in ms (default 24)")

    args = parser.parse_args()

    bridge = GazeboBridge()
    controller = LowrieGaitController(height_default=args.height, lift_height=args.lift, speed=args.speed)

    # Graceful shutdown handler
    running = True
    def sigint_handler(sig, frame):
        nonlocal running
        print("\n\n>>> Stopping... Returning to neutral stance.")
        running = False

    signal.signal(signal.SIGINT, sigint_handler)

    # Actions: Stand or Crouch
    if args.action == "stand":
        print("Moving to default standing pose (all joints 0.0 rad)...")
        bridge.reset_to_stand()
        print("Done.")
        return

    if args.action == "crouch":
        print("Moving to low crouch stance (H=37mm, minimum safe height)...")
        kin = LowrieKinematics()
        d1, d2 = kin.leg_to_joint_angles(37.0, 0.0)
        crouch_angles = {
            "left_front_1": d1, "left_front_2": d2,
            "left_back_1":  d1, "left_back_2":  d2,
            "right_front_1":d1, "right_front_2":d2,
            "right_back_1": d1, "right_back_2": d2,
        }
        for _ in range(20):
            bridge.send_joint_positions(crouch_angles)
            time.sleep(0.02)
        print(f"Crouched: Motor 1 = {math.degrees(d1):+.1f}°, Motor 2 = {math.degrees(d2):+.1f}°")
        return

    # Walking / Turning
    dt = args.delay / 1000.0
    speed_l = args.speed
    speed_r = args.speed
    walk_forward = True

    if args.action == "turn_left":
        speed_l = max(0.5, args.speed * 0.4)
        speed_r = args.speed * 1.2
    elif args.action == "turn_right":
        speed_l = args.speed * 1.2
        speed_r = max(0.5, args.speed * 0.4)
    elif args.action == "backward":
        walk_forward = False

    print("\n" + "=" * 70)
    print(f"  Lowrie Robot Controller: {args.action.upper()}")
    print(f"  Stance Height: {args.height}mm | Leg Lift: {args.lift}mm | Speed: {args.speed}")
    print(f"  Loop Rate: {1.0/dt:.1f} Hz (dt={args.delay}ms) | Cycles: {'Infinite' if args.cycles == 0 else args.cycles}")
    print("=" * 70 + "\n")

    current_cycle = 0
    tick = 0

    try:
        while running:
            # Step gait controller
            joint_angles = controller.step(tick, speed_l, speed_r, walk_forward)

            # Send commands to Gazebo
            bridge.send_joint_positions(joint_angles)

            # Display status HUD
            fl_st = STATE_NAMES[controller.legs["FL"].state]
            fr_st = STATE_NAMES[controller.legs["FR"].state]
            rl_st = STATE_NAMES[controller.legs["RL"].state]
            rr_st = STATE_NAMES[controller.legs["RR"].state]

            fl_h = controller.legs["FL"].hight
            fr_h = controller.legs["FR"].hight

            sys.stdout.write(
                f"\rCycle {current_cycle+1:3d} [Tick {tick:02d}/64] "
                f"FL:{fl_st:<8} FR:{fr_st:<8} RL:{rl_st:<8} RR:{rr_st:<8} "
                f"| H(FL):{fl_h:3.0f}mm H(FR):{fr_h:3.0f}mm"
            )
            sys.stdout.flush()

            tick += 1
            if tick >= controller.full_cycle:
                tick = 0
                current_cycle += 1
                if args.cycles > 0 and current_cycle >= args.cycles:
                    print(f"\nCompleted {args.cycles} gait cycle(s).")
                    break

            time.sleep(dt)

    finally:
        bridge.reset_to_stand()
        print("\nRobot safely returned to standing pose.")


if __name__ == "__main__":
    main()
