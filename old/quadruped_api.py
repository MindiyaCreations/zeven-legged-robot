#!/usr/bin/env python3
"""
Quadruped 5-Bar Linkage Python Controller API
Controls all 12 joints (8 hip motors + 4 foot bearing joints) of the Q8 quadruped in Gazebo Sim.

Kinematic Tree (per leg):
  base_link
  ├── rear_upper_link  [fl_rear_hip_joint]   ← Motor 1 (actuated)
  │   └── rear_lower_link  [fl_rear_knee_joint]  ← Ball bearing at D (passive)
  │       └── front_lower_link  [fl_foot_joint]  ← Ball bearing at C (ACTIVE, IK-commanded)
  └── front_upper_link  [fl_front_hip_joint] ← Motor 2 (actuated, visually tracks B)

fl_foot_joint closes the 5-bar loop at the foot tip C without creating a
closed kinematic chain in the SDF tree. Its angle is derived analytically
from the IK solution geometry.
"""

import math
import time
import subprocess
from typing import Dict, Tuple, Optional

# Try importing native Gazebo Transport Python bindings
try:
    from gz import transport
    from gz.msgs.double_pb2 import Double
    GZ_TRANSPORT_AVAILABLE = True
except ImportError:
    GZ_TRANSPORT_AVAILABLE = False


class QuadrupedKinematics:
    """Analytical Kinematics solver for 5-bar linkage legs."""

    def __init__(self, L1: float = 25.0, L2: float = 40.0, L3: float = 19.5):
        self.L1 = float(L1)   # Upper crank length (mm)
        self.L2 = float(L2)   # Lower coupler length (mm)
        self.L3 = float(L3)   # Distance between the two motor axes (mm)
        self.R_max = self.L1 + self.L2
        self.R_min = abs(self.L2 - self.L1)

    def get_boundaries(self, Cy: float) -> Tuple[float, float, float]:
        """Returns (min_Cx, max_Cx, stride_length) for a given Cy (mm)."""
        abs_cy = abs(Cy)
        if abs_cy >= self.R_max:
            return 0.0, 0.0, 0.0
        reach = math.sqrt(self.R_max ** 2 - Cy ** 2)
        max_cx = reach - self.L3 / 2.0
        min_cx = -reach + self.L3 / 2.0
        return min_cx, max_cx, max_cx - min_cx

    def solve_ik(self, Cx: float, Cy: float, config: str = 'out') -> Optional[Tuple[float, float, float]]:
        """
        Solves Inverse Kinematics for a given foot coordinate (Cx, Cy) in mm.
        Returns (gz_beta, gz_theta, gz_foot) or None if out of reach.

        - gz_beta  : rear hip joint angle (Gazebo convention)
        - gz_theta : front hip joint angle (Gazebo convention)
        - gz_foot  : foot joint angle between rear_lower and front_lower at C
        """
        # --- Rear motor (A) at x = -L3/2 ---
        dx_rear = Cx + self.L3 / 2.0
        L_rear = math.hypot(dx_rear, Cy)
        if L_rear < self.R_min or L_rear > self.R_max:
            return None
        phi_rear = math.atan2(Cy, dx_rear)
        arg_rear = (self.L1**2 + L_rear**2 - self.L2**2) / (2.0 * self.L1 * L_rear)
        arg_rear = max(-1.0, min(1.0, arg_rear))
        alpha_rear = math.acos(arg_rear)

        # --- Front motor (B_motor) at x = +L3/2 ---
        dx_front = Cx - self.L3 / 2.0
        L_front = math.hypot(dx_front, Cy)
        if L_front < self.R_min or L_front > self.R_max:
            return None
        phi_front = math.atan2(Cy, dx_front)
        arg_front = (self.L1**2 + L_front**2 - self.L2**2) / (2.0 * self.L1 * L_front)
        arg_front = max(-1.0, min(1.0, arg_front))
        alpha_front = math.acos(arg_front)

        # Elbows-out configuration
        if config == 'out':
            beta = phi_rear - alpha_rear
            theta = phi_front + alpha_front
        else:
            beta = phi_rear + alpha_rear
            theta = phi_front - alpha_front

        # Convert to Gazebo convention (pitch down is positive around +Y)
        gz_beta = -beta
        gz_theta = -theta

        # --- Foot joint angle (fl_foot_joint: revolute at C in rear_lower_link frame) ---
        # Elbow D: tip of rear_upper_link in IK frame (A at -L3/2, 0)
        D_x = -self.L3 / 2.0 + self.L1 * math.cos(beta)
        D_y = self.L1 * math.sin(beta)

        # Elbow B_elbow: tip of front_upper_link in IK frame (B_motor at +L3/2, 0)
        B_x = self.L3 / 2.0 + self.L1 * math.cos(theta)
        B_y = self.L1 * math.sin(theta)

        # psi_rear: direction of rear_lower_link (D → C) in IK world frame
        psi_rear = math.atan2(Cy - D_y, Cx - D_x)

        # Direction from foot C toward elbow B (this is how front_lower_link points in world)
        dir_C_to_B = math.atan2(B_y - Cy, B_x - Cx)

        # Foot joint angle = angle of front_lower_link in rear_lower_link's local frame
        foot_angle = dir_C_to_B - psi_rear
        # Normalize to [-pi, pi]
        foot_angle = math.atan2(math.sin(foot_angle), math.cos(foot_angle))

        # Negate foot_angle: IK frame uses Y-up (standard math atan2),
        # but Gazebo R_y convention has positive pitch = nose DOWN (-Z direction).
        # So gz_foot = -foot_angle to correctly point front_lower_link toward B_elbow.
        gz_foot = -foot_angle
        return gz_beta, gz_theta, gz_foot


class QuadrupedAPI:
    """High-level Python API to control the 4-legged robot in Gazebo Sim."""

    LEGS = ['FL', 'FR', 'RL', 'RR']

    # 12 joint topics: 2 hip + 1 foot per leg
    JOINT_TOPICS = {
        'FL': {
            'rear':  '/q8_robot/fl_rear_hip/cmd_pos',
            'front': '/q8_robot/fl_front_hip/cmd_pos',
            'foot':  '/q8_robot/fl_foot/cmd_pos',
        },
        'FR': {
            'rear':  '/q8_robot/fr_rear_hip/cmd_pos',
            'front': '/q8_robot/fr_front_hip/cmd_pos',
            'foot':  '/q8_robot/fr_foot/cmd_pos',
        },
        'RL': {
            'rear':  '/q8_robot/rl_rear_hip/cmd_pos',
            'front': '/q8_robot/rl_front_hip/cmd_pos',
            'foot':  '/q8_robot/rl_foot/cmd_pos',
        },
        'RR': {
            'rear':  '/q8_robot/rr_rear_hip/cmd_pos',
            'front': '/q8_robot/rr_front_hip/cmd_pos',
            'foot':  '/q8_robot/rr_foot/cmd_pos',
        },
    }

    def __init__(self, L1: float = 25.0, L2: float = 40.0, L3: float = 19.5):
        self.kinematics = QuadrupedKinematics(L1, L2, L3)
        self.use_native_transport = GZ_TRANSPORT_AVAILABLE
        self.publishers = {}

        if self.use_native_transport:
            self.node = transport.Node()
            for leg, joints in self.JOINT_TOPICS.items():
                for j_type, topic in joints.items():
                    self.publishers[topic] = self.node.advertise(topic, Double)
            print("✓ Connected to Gazebo Sim via native gz.transport.")
        else:
            print("! Using CLI fallback (gz topic) for Gazebo communication.")

    def _publish_cmd(self, topic: str, position_rad: float):
        """Sends position command to a specific joint topic."""
        if self.use_native_transport and topic in self.publishers:
            msg = Double()
            msg.data = float(position_rad)
            self.publishers[topic].publish(msg)
        else:
            cmd = f"gz topic -t {topic} -m gz.msgs.Double -p 'data: {position_rad:.4f}'"
            subprocess.run(cmd, shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def set_leg_angles(self, leg: str, beta_rad: float, theta_rad: float,
                       foot_rad: Optional[float] = None):
        """Sets all motor angles directly for a specific leg."""
        target_legs = self.LEGS if leg.upper() == 'ALL' else [leg.upper()]
        for l in target_legs:
            if l in self.JOINT_TOPICS:
                self._publish_cmd(self.JOINT_TOPICS[l]['rear'],  beta_rad)
                self._publish_cmd(self.JOINT_TOPICS[l]['front'], theta_rad)
                if foot_rad is not None:
                    self._publish_cmd(self.JOINT_TOPICS[l]['foot'], foot_rad)

    def set_foot_position(self, leg: str, Cx_mm: float, Cy_mm: float,
                          config: str = 'out') -> bool:
        """
        Sets Cartesian foot position (Cx, Cy) in mm.
        Solves analytical IK and commands all 3 joints (rear_hip, front_hip, foot_joint).
        """
        sol = self.kinematics.solve_ik(Cx_mm, Cy_mm, config)
        if sol is None:
            print(f"⚠️  Target ({Cx_mm:.1f}, {Cy_mm:.1f}) mm for leg {leg} is out of reach!")
            return False
        gz_beta, gz_theta, gz_foot = sol
        self.set_leg_angles(leg, gz_beta, gz_theta, gz_foot)
        return True

    def stand(self, height_mm: float = -49.0):
        """Commands all 4 legs to stand at the specified foot height."""
        print(f"🤖 Standing all legs at Cy = {height_mm:.1f} mm...")
        for leg in self.LEGS:
            self.set_foot_position(leg, 0.0, height_mm)

    def crouch(self, height_mm: float = -35.0):
        """Commands all 4 legs to crouch."""
        print(f"🤖 Crouching at Cy = {height_mm:.1f} mm...")
        for leg in self.LEGS:
            self.set_foot_position(leg, 0.0, height_mm)

    def trot_gait(self, steps: int = 20, stride_length_mm: float = 25.0,
                  stance_height_mm: float = -49.0, lift_height_mm: float = 12.0,
                  step_rate_hz: float = 2.0):
        """
        Executes a dynamic quadruped trot gait (diagonal pairs: FL+RR and FR+RL).
        All 3 joints per leg are commanded every control step.
        """
        print(f"🐾 Starting Trot Gait ({steps} steps, Stride: {stride_length_mm} mm, "
              f"Height: {stance_height_mm} mm)...")
        dt = 0.01           # 100 Hz control loop (tighter than before)
        period = 1.0 / step_rate_hz
        t_start = time.time()

        while (time.time() - t_start) < (steps * period):
            t = time.time() - t_start
            phase = (t % period) / period  # 0.0 to 1.0

            for pair, legs in [(0, ['FL', 'RR']), (1, ['FR', 'RL'])]:
                leg_phase = (phase + pair * 0.5) % 1.0

                if leg_phase < 0.5:
                    # Swing phase
                    s = leg_phase / 0.5
                    cx = -stride_length_mm / 2.0 + s * stride_length_mm
                    cy = stance_height_mm + lift_height_mm * math.sin(math.pi * s)
                else:
                    # Stance phase
                    s = (leg_phase - 0.5) / 0.5
                    cx = stride_length_mm / 2.0 - s * stride_length_mm
                    cy = stance_height_mm

                for leg in legs:
                    self.set_foot_position(leg, cx, cy)

            time.sleep(dt)

        self.stand(stance_height_mm)
        print("✓ Trot gait complete.")


if __name__ == "__main__":
    robot = QuadrupedAPI()
    print("\n=======================================================")
    print("   Q8 Quadruped 5-Bar Linkage Controller Initialized   ")
    print("=======================================================\n")
    robot.stand(-49.0)
