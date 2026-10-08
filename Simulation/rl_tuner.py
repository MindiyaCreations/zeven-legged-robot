#!/usr/bin/env python3
"""
rl_tuner.py - Natural Evolution Strategies (NES) Reinforcement Learning Tuner
for Quadruped Line Following Controller (Gazebo Sim & Fast Kinematic Sim).

Tunes 7 Parameters:
    1. kp:           Proportional gain         [0.001, 0.080]
    2. ki:           Integral gain             [0.000, 0.030]
    3. kd:           Derivative gain           [0.000, 0.030]
    4. max_steering: Max differential ratio    [0.10,  0.90]
    5. speed:        Walking speed (Hz)        [0.15,  0.85]
    6. stride:       Base stride length (mm)   [25.0,  90.0]
    7. lift:         Foot swing clearance (mm) [10.0,  32.0]  (CONSTRAINT: min 10mm)

Cost Function Hierarchy:
    Priority 1 (Extreme):  Getting away from the line (T_off * 1000 + 5000 derail penalty)
    Priority 2 (High):     Sensor tracking error (25 * MAE + 15 * RMSE)
    Priority 3 (Moderate): Speed / Lap time (1.0 * T_lap + 3000 * (1 - progress))

Usage:
    python3 rl_tuner.py --duration-mins 30 --web   # Run full 30-minute Gazebo RL calibration
    python3 rl_tuner.py --episodes 40              # Run fixed 40 episodes
    python3 rl_tuner.py --dry-run --episodes 16    # Fast benchmark
"""

import os
import sys
import time
import math
import json
import argparse
import threading
from typing import Dict, List, Tuple, Any

import numpy as np

# Robot geometry & Kinematics from walk_robot
from walk_robot import (
    FiveBarLeg,
    GaitController,
    IKError,
    BASE_SEPARATION,
    L1,
    L2,
    GROUND_HEIGHT,
    GROUND_CLEARANCE,
    JOINTS,
    LEG_JOINTS,
    TOPIC_TEMPLATE,
    start_web,
    update_state,
    RL_STATE,
    RL_LOCK,
)
from line_sensor import LineSensorArray, TRACK_L, TRACK_R, LINE_WIDTH

try:
    from gz import transport
    from gz.msgs.pose_pb2 import Pose
    from gz.msgs.boolean_pb2 import Boolean
    from gz.msgs.double_pb2 import Double
    GZ_AVAILABLE = True
except ImportError:
    GZ_AVAILABLE = False


# -----------------------------------------------------------------------------
# Parameter Definitions & Bounds (Increased Ranges, lift min 10mm)
# -----------------------------------------------------------------------------
PARAM_SPECS = [
    {"name": "kp",           "label": "Kp (Proportional)",     "min": 0.001, "max": 0.080, "default": 0.012, "sigma": 0.008, "step": 0.001},
    {"name": "ki",           "label": "Ki (Integral)",         "min": 0.000, "max": 0.030, "default": 0.000, "sigma": 0.004, "step": 0.001},
    {"name": "kd",           "label": "Kd (Derivative)",       "min": 0.000, "max": 0.030, "default": 0.003, "sigma": 0.004, "step": 0.001},
    {"name": "max_steering", "label": "Max Differential",      "min": 0.10,  "max": 0.90,  "default": 0.50,  "sigma": 0.10,  "step": 0.05},
    {"name": "speed",        "label": "Walking Speed (Hz)",    "min": 0.15,  "max": 0.85,  "default": 0.35,  "sigma": 0.08,  "step": 0.02},
    {"name": "stride",       "label": "Base Stride (mm)",      "min": 25.0,  "max": 90.0,  "default": 60.0,  "sigma": 8.0,   "step": 2.0},
    {"name": "lift",         "label": "Swing Clearance (mm)", "min": 10.0,  "max": 32.0,  "default": 20.0,  "sigma": 4.0,   "step": 1.0},
]

# Track Checkpoints for full lap verification (13 gates, total ~16.57m circuit)
TRACK_CHECKPOINTS = [
    (-1.000,  2.000, "CP0_START"),
    (-2.414,  1.414, "CP1_LEFT_TURN_IN"),
    (-3.000,  0.000, "CP2_LEFT_TURN_APEX"),
    (-2.414, -1.414, "CP3_LEFT_TURN_OUT"),
    (-1.000, -2.000, "CP4_BOT_STRAIGHT_START"),
    ( 0.000, -2.000, "CP5_BOT_STRAIGHT_MID"),
    ( 1.000, -2.000, "CP6_BOT_STRAIGHT_END"),
    ( 2.414, -1.414, "CP7_RIGHT_TURN_IN"),
    ( 3.000,  0.000, "CP8_RIGHT_TURN_APEX"),
    ( 2.414,  1.414, "CP9_RIGHT_TURN_OUT"),
    ( 1.000,  2.000, "CP10_TOP_STRAIGHT_START"),
    ( 0.000,  2.000, "CP11_TOP_STRAIGHT_MID"),
    (-1.000,  2.000, "CP12_FINISH"),
]
TOTAL_CIRCUIT_LENGTH = 2.0 * TRACK_L + 2.0 * math.pi * TRACK_R  # ~16.566 m


# -----------------------------------------------------------------------------
# Parameter Mapping Utilities
# -----------------------------------------------------------------------------
def params_to_vector(params: Dict[str, float]) -> np.ndarray:
    return np.array([float(params[spec["name"]]) for spec in PARAM_SPECS], dtype=np.float64)


def vector_to_params(vec: np.ndarray) -> Dict[str, float]:
    d = {}
    for i, spec in enumerate(PARAM_SPECS):
        val = float(vec[i])
        val = max(spec["min"], min(spec["max"], val))
        if spec["name"] == "lift":
            val = max(10.0, val)  # Explicit constraint: min 10mm
        d[spec["name"]] = round(val, 4)
    return d


def normalize_vector(theta: np.ndarray) -> np.ndarray:
    """Maps parameter vector to [0, 1] scale."""
    z = np.zeros_like(theta)
    for i, spec in enumerate(PARAM_SPECS):
        span = spec["max"] - spec["min"]
        z[i] = (theta[i] - spec["min"]) / (span if span > 1e-9 else 1.0)
    return np.clip(z, 0.0, 1.0)


def denormalize_vector(z: np.ndarray) -> np.ndarray:
    """Maps [0, 1] normalized vector back to physical parameter space."""
    theta = np.zeros_like(z)
    for i, spec in enumerate(PARAM_SPECS):
        span = spec["max"] - spec["min"]
        val = spec["min"] + z[i] * span
        if spec["name"] == "lift":
            val = max(10.0, val)  # Enforce min 10mm
        theta[i] = np.clip(val, spec["min"], spec["max"])
    return theta


# -----------------------------------------------------------------------------
# Checkpoint Tracker for Lap Verification
# -----------------------------------------------------------------------------
class LapProgressTracker:
    def __init__(self, gate_radius: float = 0.65):
        self.gate_radius = gate_radius
        self.reset()

    def reset(self):
        self.current_gate_idx = 0
        self.lap_completed = False
        self.visited_gates = [False] * len(TRACK_CHECKPOINTS)
        self.visited_gates[0] = True

    def update(self, rx: float, ry: float) -> Tuple[float, bool]:
        """
        Updates gate progression given robot coordinates (rx, ry).
        Returns:
            progress_fraction (0.0 to 1.0), lap_completed (bool)
        """
        if self.lap_completed:
            return 1.0, True

        target_idx = self.current_gate_idx + 1
        if target_idx < len(TRACK_CHECKPOINTS):
            tx, ty, _ = TRACK_CHECKPOINTS[target_idx]
            dist = math.hypot(rx - tx, ry - ty)
            if dist <= self.gate_radius:
                self.current_gate_idx = target_idx
                self.visited_gates[target_idx] = True
                if target_idx == len(TRACK_CHECKPOINTS) - 1:
                    self.lap_completed = True
                    return 1.0, True

        progress = float(self.current_gate_idx) / (len(TRACK_CHECKPOINTS) - 1)
        return progress, self.lap_completed


# -----------------------------------------------------------------------------
# Cost Function Calculator
# -----------------------------------------------------------------------------
class CostEvaluator:
    """
    Computes cost based on user requirements:
      1. Extreme: Getting away from line (T_off_line * 1000 + 5000 derail penalty)
      2. High: Line following sensor error (25 * MAE + 15 * RMSE)
      3. Moderate: Speed / Lap completion time (1.0 * T_lap + 3000 * (1 - progress))
    """
    WEIGHT_OFF_LINE = 1000.0   # Extreme penalty per second off line
    WEIGHT_MAE      = 25.0     # High penalty per mm of mean absolute error
    WEIGHT_RMSE     = 15.0     # High penalty for oscillatory error swings
    WEIGHT_TIME     = 1.0      # Speed reward: faster lap = lower time cost
    PENALTY_DERAIL  = 5000.0   # Catastrophic penalty if robot abandons track or falls
    PENALTY_INCOMPL = 3000.0   # Penalty for timeout before finishing lap

    @classmethod
    def evaluate(cls,
                 lap_time: float,
                 t_off_line: float,
                 errors_mm: List[float],
                 lap_completed: bool,
                 progress: float,
                 derailed: bool) -> Dict[str, Any]:
        """
        Evaluates episode cost with complete breakdown.
        """
        # 1. Extreme: Off-Line Penalty
        cost_off_line = cls.WEIGHT_OFF_LINE * t_off_line
        cost_derail = cls.PENALTY_DERAIL if derailed else 0.0

        # 2. High: Tracking Error Penalty
        if errors_mm:
            arr_err = np.array(errors_mm, dtype=np.float64)
            mae = float(np.mean(np.abs(arr_err)))
            rmse = float(np.sqrt(np.mean(arr_err ** 2)))
        else:
            mae = 38.5
            rmse = 38.5
        cost_error = cls.WEIGHT_MAE * mae + cls.WEIGHT_RMSE * rmse

        # 3. Moderate: Speed / Lap Time Cost
        cost_time = cls.WEIGHT_TIME * lap_time
        cost_incomplete = cls.PENALTY_INCOMPL * max(0.0, 1.0 - progress) if not lap_completed else 0.0

        total_cost = cost_off_line + cost_derail + cost_error + cost_time + cost_incomplete

        return {
            "total_cost": round(total_cost, 2),
            "cost_off_line": round(cost_off_line, 2),
            "cost_derail": round(cost_derail, 2),
            "cost_error": round(cost_error, 2),
            "cost_time": round(cost_time, 2),
            "cost_incomplete": round(cost_incomplete, 2),
            "mae_mm": round(mae, 2),
            "rmse_mm": round(rmse, 2),
            "lap_time_s": round(lap_time, 2),
            "t_off_line_s": round(t_off_line, 2),
            "lap_completed": lap_completed,
            "progress": round(progress, 3),
            "derailed": derailed,
        }


# -----------------------------------------------------------------------------
# Simulated & Gazebo Evaluation Environment
# -----------------------------------------------------------------------------
class QuadrupedEpisodeRunner:
    """
    Executes a line-following episode with candidate parameters theta.
    Can run in two modes:
      - Live Gazebo Sim (via native gz.transport)
      - Fast Kinematic Sim (dry-run, for instant verification & development)
    """
    def __init__(self, dry_run: bool = False, max_episode_time: float = 90.0):
        self.dry_run = dry_run
        self.max_episode_time = max_episode_time
        self.sensor_array = LineSensorArray()
        self.tracker = LapProgressTracker()

        self.gz_node = None
        self.publishers = {}
        if GZ_AVAILABLE and not dry_run:
            self.gz_node = transport.Node()
            for item in JOINTS:
                topic = TOPIC_TEMPLATE.format(joint=item["joint"])
                self.publishers[item["joint"]] = self.gz_node.advertise(topic, Double)

    def reset_gazebo_pose(self):
        """Resets the robot to starting position (-1.0, 2.0, 0.0576) facing West."""
        if self.dry_run or not GZ_AVAILABLE or not self.gz_node:
            return

        # 1. Send zero motor angles first to settle joints
        zero_msg = Double()
        zero_msg.data = 0.0
        for j, pub in self.publishers.items():
            pub.publish(zero_msg)
        time.sleep(0.05)

        # 2. Reset base pose in Gazebo
        pose_msg = Pose()
        pose_msg.name = "dog_robot"
        pose_msg.position.x = -1.00
        pose_msg.position.y =  2.00
        pose_msg.position.z =  0.0576
        # Roll = +pi/2, Pitch = 0, Yaw = 0 (heading West)
        pose_msg.orientation.x = 0.7071068
        pose_msg.orientation.y = 0.0
        pose_msg.orientation.z = 0.0
        pose_msg.orientation.w = 0.7071068

        try:
            self.gz_node.request(
                "/world/dog_world/set_pose",
                pose_msg,
                Pose,
                Boolean,
                1000  # timeout ms
            )
        except Exception:
            pass

        # Settle physics for 0.3s
        time.sleep(0.3)

    def run_episode(self, params: Dict[str, float], status_callback=None) -> Dict[str, Any]:
        """
        Executes one evaluation round on the track with the specified parameters.
        Returns evaluation metrics dictionary.
        """
        self.reset_gazebo_pose()
        self.tracker.reset()

        kp = params["kp"]
        ki = params["ki"]
        kd = params["kd"]
        max_steering = params["max_steering"]
        speed = params["speed"]
        stride = params["stride"]
        lift = max(10.0, params["lift"])  # Min 10mm strictly enforced

        ctrl = GaitController(gait="trot", stride=stride, lift=lift, ground=GROUND_HEIGHT)

        # Tracking state
        t_wall_start = time.monotonic()
        t_wall_prev = t_wall_start
        phase = 0.0
        prev_err = 0.0
        i_accum = 0.0

        errors_mm = []
        t_off_line = 0.0
        consecutive_off_line_s = 0.0
        derailed = False
        dt_fixed = 0.02  # 50 Hz control rate

        # Simulation kinematic state: spawn at (-1.0, 2.0), yaw=0.0 (facing West along -X)
        sim_x, sim_y, sim_yaw = -1.0, 2.0, 0.0
        sim_elapsed = 0.0

        while True:
            if self.dry_run:
                sim_elapsed += dt_fixed
                elapsed = sim_elapsed
                dt = dt_fixed
            else:
                t_now = time.monotonic()
                elapsed = t_now - t_wall_start
                dt = max(0.001, t_now - t_wall_prev)
                t_wall_prev = t_now

            # 1. Sensor Readings & Current Pose
            if self.dry_run:
                readings = self.sensor_array.read_sensors_from_pose(sim_x, sim_y, sim_yaw, rz=0.0576)
                readings, ir_err, on_line, ir_status = self.sensor_array.process_readings(readings)
                rx, ry, rz = sim_x, sim_y, 0.0576
            else:
                readings, ir_err, on_line, ir_status = self.sensor_array.read()
                rx, ry, rz, yaw = self.sensor_array.latest_pose

            # 2. Progress along circuit
            progress, lap_completed = self.tracker.update(rx, ry)

            # 3. Off-Line Accumulator & Derail / Fall Detection
            if on_line:
                consecutive_off_line_s = 0.0
                errors_mm.append(ir_err)
            else:
                t_off_line += dt
                consecutive_off_line_s += dt
                errors_mm.append(ir_err)

            # Derail condition A: off line for >2.0s or distance to track centerline > 0.35m
            dist_to_center = self.sensor_array.distance_to_track_centerline(rx, ry)
            if consecutive_off_line_s > 2.0 or dist_to_center > 0.35:
                derailed = True
                break

            # Derail condition B: Robot collapsed to floor (z < 0.028m)
            if not self.dry_run and rz is not None and rz < 0.028:
                derailed = True
                break

            # Lap completed condition
            if lap_completed:
                break

            # Timeout condition
            if elapsed >= self.max_episode_time:
                break

            # 4. PID Steering Control
            if on_line:
                p_term = kp * ir_err
                i_accum += ir_err * dt
                max_i = 0.25
                if ki > 1e-6:
                    i_accum = max(-max_i / ki, min(max_i / ki, i_accum))
                    i_term = ki * i_accum
                else:
                    i_term = 0.0
                d_term = kd * ((ir_err - prev_err) / dt)
                prev_err = ir_err

                raw_steering = p_term + i_term + d_term
                steering = max(-max_steering, min(max_steering, raw_steering))
                scale_l = max(0.10, min(1.60, 1.0 + steering))
                scale_r = max(0.10, min(1.60, 1.0 - steering))
            else:
                i_accum = 0.0
                prev_err = ir_err
                if ir_status == "LOST_LEFT":
                    steering = -max_steering
                    scale_l, scale_r = max(0.10, 1.0 - max_steering), 1.0
                else:
                    steering = max_steering
                    scale_l, scale_r = 1.0, max(0.10, 1.0 - max_steering)

            # 5. Leg Kinematics & Gazebo / Kinematic Update
            phase = (phase + speed * dt) % 1.0
            joints, info = ctrl.targets(phase, scale_l, scale_r, direction=+1)

            # Stream telemetry to live web monitor
            update_state(
                action="follow_line", gait="trot", stride=stride, lift=lift,
                speed=speed, phase=phase,
                joints={j: float(a) for j, a in joints.items()},
                legs={l: {"x": v[0], "y": v[1], "stance": v[2], "stride": round(v[3], 1)} for l, v in info.items()},
                strides={l: round(info[l][3], 1) for l in ("FL", "FR", "RL", "RR")},
                ir={"readings": readings, "error_mm": ir_err, "on_line": on_line, "status": ir_status},
                pid={"kp": kp, "ki": ki, "kd": kd, "max_steering": max_steering,
                     "speed": speed, "stride": stride, "lift": lift, "action": "follow_line", "gait": "trot"},
                pid_telemetry={"error_mm": round(ir_err, 2), "p_term": round(p_term, 4),
                               "i_term": round(i_term, 4), "d_term": round(d_term, 4),
                               "steering": round(steering, 4), "scale_l": round(scale_l, 3),
                               "scale_r": round(scale_r, 3), "i_accum": round(i_accum, 3)}
            )

            if not self.dry_run and self.publishers:
                for joint, angle in joints.items():
                    if joint in self.publishers:
                        m = Double()
                        m.data = float(angle)
                        self.publishers[joint].publish(m)
            elif self.dry_run:
                # Advance simulated kinematic quadruped along heading
                v_fwd = (speed * stride * 1e-3) * 0.5 * (scale_l + scale_r)
                omega = (speed * stride * 1e-3 / 0.12) * (scale_r - scale_l)
                sim_yaw += omega * dt
                sim_x += -v_fwd * math.cos(sim_yaw) * dt
                sim_y += -v_fwd * math.sin(sim_yaw) * dt

            if not self.dry_run:
                time.sleep(dt_fixed)

        lap_time = elapsed
        result = CostEvaluator.evaluate(
            lap_time=lap_time,
            t_off_line=t_off_line,
            errors_mm=errors_mm,
            lap_completed=lap_completed,
            progress=progress,
            derailed=derailed
        )
        result["params"] = dict(params)
        return result


# -----------------------------------------------------------------------------
# Natural Evolution Strategies (NES) RL Calibration Engine
# -----------------------------------------------------------------------------
class NESCalibrationEngine:
    """
    Episodic Policy Optimization / Natural Evolution Strategies for Tuning
    7 Line-Following Controller Parameters.
    """
    def __init__(self,
                 dry_run: bool = False,
                 population_size: int = 4,   # 4 antithetic pairs = 8 episodes per generation
                 learning_rate: float = 0.08,
                 max_generations: int = 10,
                 duration_seconds: float = None,
                 save_path: str = "best_pid_params.json"):
        self.dry_run = dry_run
        self.population_size = population_size
        self.learning_rate = learning_rate
        self.max_generations = max_generations
        self.duration_seconds = duration_seconds
        self.save_path = save_path

        self.runner = QuadrupedEpisodeRunner(dry_run=dry_run)

        # Initial mean from parameter defaults
        init_theta = np.array([spec["default"] for spec in PARAM_SPECS], dtype=np.float64)
        self.mu_z = normalize_vector(init_theta)

        # Exploration std dev in normalized space [0, 1]
        self.sigma_z = np.array([
            spec["sigma"] / (spec["max"] - spec["min"])
            for spec in PARAM_SPECS
        ], dtype=np.float64)

        # Adam optimizer state
        self.m = np.zeros_like(self.mu_z)
        self.v = np.zeros_like(self.mu_z)
        self.beta1 = 0.90
        self.beta2 = 0.999
        self.eps = 1e-8

        # Tracking state
        self.best_params = vector_to_params(init_theta)
        self.best_cost = float("inf")
        self.best_result = None
        self.history = []
        self.is_running = False
        self.stop_requested = False
        self.current_episode = 0
        self.total_episodes = max_generations * (population_size * 2)

    def fitness_shaping(self, costs: List[float]) -> np.ndarray:
        """
        Logarithmic rank-based fitness shaping (invariant to cost scaling / outliers).
        """
        n = len(costs)
        ranks = np.argsort(np.argsort(costs))  # 0 is best (lowest cost), n-1 is worst
        utilities = np.maximum(0.0, np.log(n / 2.0 + 1.0) - np.log(ranks + 1.0))
        denom = np.sum(utilities)
        if denom > 1e-9:
            utilities = utilities / denom
        utilities -= (1.0 / n)
        return utilities

    def run_calibration(self, episode_callback=None, gen_callback=None) -> Dict[str, Any]:
        """
        Executes full NES optimization loop.
        """
        self.is_running = True
        self.stop_requested = False
        self.current_episode = 0

        t_calib_start = time.time()
        t_calib_end = t_calib_start + self.duration_seconds if self.duration_seconds else None

        print("=" * 80)
        print("  STARTING NATURAL EVOLUTION STRATEGIES (NES) RL CALIBRATION")
        print(f"  Mode: {'Fast Kinematic Sim (Dry Run)' if self.dry_run else 'Live Gazebo Sim Physics'}")
        if self.duration_seconds:
            print(f"  Duration: {self.duration_seconds / 60:.1f} minutes ({self.duration_seconds:.0f} seconds)")
        else:
            print(f"  Generations: {self.max_generations} | Episodes: {self.total_episodes}")
        print(f"  Population Size: {self.population_size * 2} per generation | Adam LR: {self.learning_rate}")
        print(f"  Constraint: Foot Clearance Lift >= 10.0mm Enforced")
        print(f"  Cost Hierarchy: 1. Extreme Off-Line -> 2. High Error -> 3. Moderate Speed")
        print("=" * 80)

        gen = 0
        while True:
            gen += 1
            if self.stop_requested:
                print("\n! Tuning stopped by request.")
                break

            if t_calib_end and time.time() >= t_calib_end:
                print(f"\n✓ Completed full target calibration time ({self.duration_seconds/60:.1f} mins).")
                break

            if not self.duration_seconds and gen > self.max_generations:
                break

            time_elapsed_s = time.time() - t_calib_start
            time_rem_str = ""
            if t_calib_end:
                rem_s = max(0, t_calib_end - time.time())
                time_rem_str = f" | Time: {int(time_elapsed_s//60):02d}m{int(time_elapsed_s%60):02d}s / {int(self.duration_seconds//60):02d}m00s (Rem: {int(rem_s//60):02d}m{int(rem_s%60):02d}s)"

            print(f"\n--- Generation {gen}{time_rem_str} ---")

            # 1. Sample antithetic perturbations
            eps_list = []
            candidates_z = []
            candidates_params = []

            for _ in range(self.population_size):
                eps = np.random.randn(len(PARAM_SPECS))
                eps_list.append(eps)
                eps_list.append(-eps)  # Antithetic counterpart

                # Positive perturbation
                z_plus = np.clip(self.mu_z + self.sigma_z * eps, 0.0, 1.0)
                theta_plus = denormalize_vector(z_plus)
                candidates_z.append(z_plus)
                candidates_params.append(vector_to_params(theta_plus))

                # Negative perturbation
                z_minus = np.clip(self.mu_z - self.sigma_z * eps, 0.0, 1.0)
                theta_minus = denormalize_vector(z_minus)
                candidates_z.append(z_minus)
                candidates_params.append(vector_to_params(theta_minus))

            # 2. Evaluate candidate population
            gen_costs = []
            gen_results = []

            for i, p in enumerate(candidates_params):
                if self.stop_requested:
                    break

                if t_calib_end and time.time() >= t_calib_end:
                    break

                self.current_episode += 1
                eval_res = self.runner.run_episode(p)
                cost = eval_res["total_cost"]
                gen_costs.append(cost)
                gen_results.append(eval_res)

                # Check for new global best
                if cost < self.best_cost:
                    self.best_cost = cost
                    self.best_params = dict(p)
                    self.best_result = dict(eval_res)
                    self.save_best()
                    star = " ★ [NEW BEST!]"
                else:
                    star = ""

                cur_elap = time.time() - t_calib_start
                status_str = f"[{int(cur_elap//60):02d}m{int(cur_elap%60):02d}s] Ep {self.current_episode:2d} (G{gen}) | Cost: {cost:7.1f} (Off:{eval_res['cost_off_line']:5.0f} Err:{eval_res['cost_error']:5.0f} T:{eval_res['lap_time_s']:4.1f}s Prog:{eval_res['progress']*100:3.0f}%){star}"
                print(f"  {status_str}")

                # Update live global RL state for web dashboard
                with RL_LOCK:
                    RL_STATE["running"] = True
                    RL_STATE["episode"] = self.current_episode
                    RL_STATE["generation"] = gen
                    RL_STATE["best_cost"] = self.best_cost
                    RL_STATE["best_params"] = dict(self.best_params)
                    RL_STATE["best_result"] = dict(self.best_result) if self.best_result else None
                    RL_STATE["current_cost"] = cost
                    RL_STATE["current_eval"] = eval_res

                if episode_callback:
                    episode_callback({
                        "episode": self.current_episode,
                        "generation": gen,
                        "current_cost": cost,
                        "best_cost": self.best_cost,
                        "eval": eval_res,
                        "best_params": self.best_params,
                    })

            if self.stop_requested or len(gen_costs) < len(candidates_params):
                break

            # 3. Fitness Shaping & Natural Gradient Computation
            utilities = self.fitness_shaping(gen_costs)
            grad = np.zeros_like(self.mu_z)
            for util, eps in zip(utilities, eps_list):
                grad += util * eps

            # 4. Adam Optimizer Step on Mean mu_z
            self.m = self.beta1 * self.m + (1.0 - self.beta1) * grad
            self.v = self.beta2 * self.v + (1.0 - self.beta2) * (grad ** 2)
            m_hat = self.m / (1.0 - (self.beta1 ** gen))
            v_hat = self.v / (1.0 - (self.beta2 ** gen))

            update_step = self.learning_rate * m_hat / (np.sqrt(v_hat) + self.eps)
            self.mu_z = np.clip(self.mu_z + update_step, 0.0, 1.0)

            # 5. Anneal exploration sigma gradually
            self.sigma_z = np.maximum(0.02, self.sigma_z * 0.95)

            # Record generation summary
            current_mean_params = vector_to_params(denormalize_vector(self.mu_z))
            gen_info = {
                "generation": gen,
                "best_cost_so_far": self.best_cost,
                "gen_mean_cost": float(np.mean(gen_costs)),
                "gen_min_cost": float(np.min(gen_costs)),
                "mean_params": current_mean_params,
            }
            self.history.append(gen_info)

            with RL_LOCK:
                RL_STATE["history"].append(gen_info)

            print(f"  >> Gen {gen} Complete | Best Cost: {self.best_cost:.1f} | Mean Cost: {gen_info['gen_mean_cost']:.1f}")
            print(f"     Mean Params: Kp={current_mean_params['kp']:.4f} Ki={current_mean_params['ki']:.4f} Kd={current_mean_params['kd']:.4f} Steer={current_mean_params['max_steering']:.2f} Spd={current_mean_params['speed']:.2f}Hz Str={current_mean_params['stride']:.1f}mm Lift={current_mean_params['lift']:.1f}mm")

            if gen_callback:
                gen_callback(gen_info)

        self.is_running = False
        with RL_LOCK:
            RL_STATE["running"] = False

        total_time_min = (time.time() - t_calib_start) / 60.0
        print("\n" + "=" * 80)
        print("  REINFORCEMENT LEARNING CALIBRATION COMPLETE")
        print(f"  Total Duration: {total_time_min:.2f} minutes | Evaluated Episodes: {self.current_episode}")
        print(f"  Best Cost Achieved: {self.best_cost:.2f}")
        print("  Optimal Parameters Found:")
        for k, v in self.best_params.items():
            print(f"    - {k:<15}: {v}")
        if self.best_result:
            print("  Best Performance Breakdown:")
            print(f"    - Lap Time:      {self.best_result.get('lap_time_s', 0):.2f} s")
            print(f"    - Time Off Line: {self.best_result.get('t_off_line_s', 0):.2f} s (Cost: {self.best_result.get('cost_off_line', 0):.1f})")
            print(f"    - Tracking Error: MAE {self.best_result.get('mae_mm', 0):.2f} mm | RMSE {self.best_result.get('rmse_mm', 0):.2f} mm")
            print(f"    - Lap Completed: {self.best_result.get('lap_completed', False)} (Progress: {self.best_result.get('progress', 0)*100:.1f}%)")
        print(f"  Saved to: {self.save_path}")
        print("=" * 80)

        return {
            "status": "complete",
            "best_cost": self.best_cost,
            "best_params": self.best_params,
            "best_result": self.best_result,
            "history": self.history,
        }

    def save_best(self):
        """Persists the best discovered parameters to JSON."""
        data = {
            "best_params": self.best_params,
            "best_cost": self.best_cost,
            "best_result": self.best_result,
            "timestamp": time.time(),
        }
        try:
            with open(self.save_path, "w") as f:
                json.dump(data, f, indent=2)
        except Exception as e:
            print(f"! Failed to save best params: {e}")

    def stop(self):
        self.stop_requested = True


# -----------------------------------------------------------------------------
# Main CLI Entrypoint
# -----------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="Quadruped Line-Following NES RL Tuner (30-Minute Calibration)")
    parser.add_argument("--duration-mins", type=float, default=None, help="Calibration duration in minutes (e.g. 30)")
    parser.add_argument("--duration-secs", type=float, default=None, help="Calibration duration in seconds (e.g. 1800)")
    parser.add_argument("--episodes", type=int, default=30, help="Total episodes to run if duration not set (default: 30)")
    parser.add_argument("--pop", type=int, default=4, help="Antithetic population pairs per generation (default: 4 = 8 per gen)")
    parser.add_argument("--lr", type=float, default=0.08, help="NES Adam learning rate (default: 0.08)")
    parser.add_argument("--dry-run", action="store_true", help="Run fast kinematic simulation without Gazebo")
    parser.add_argument("--web", action="store_true", help="Start live web dashboard server at port 8000")
    parser.add_argument("--port", type=int, default=8000, help="Web dashboard port (default: 8000)")
    parser.add_argument("--output", type=str, default="best_pid_params.json", help="Path to save best parameters")
    args = parser.parse_args()

    # Determine duration in seconds
    duration = None
    if args.duration_mins is not None:
        duration = args.duration_mins * 60.0
    elif args.duration_secs is not None:
        duration = args.duration_secs

    max_gens = max(1, math.ceil(args.episodes / (args.pop * 2)))

    if args.web:
        start_web(args.port)

    engine = NESCalibrationEngine(
        dry_run=args.dry_run,
        population_size=args.pop,
        learning_rate=args.lr,
        max_generations=max_gens,
        duration_seconds=duration,
        save_path=args.output
    )

    engine.run_calibration()


if __name__ == "__main__":
    main()
