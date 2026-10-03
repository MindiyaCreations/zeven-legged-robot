#!/usr/bin/env python3
"""
Interactive Robot Motor Control Script for Q8 Quadruped in Gazebo Sim
"""

import sys
import time
import argparse
from old.quadruped_api import QuadrupedAPI

def main():
    parser = argparse.ArgumentParser(description="Move Q8 Quadruped Motors in Gazebo Sim")
    parser.add_argument('--action', choices=['stand', 'crouch', 'walk', 'sweep', 'set_foot', 'set_angles'], 
                        default='stand', help="Action to execute")
    parser.add_argument('--height', type=float, default=-49.0, help="Standing/Stance height in mm (e.g. -49.0)")
    parser.add_argument('--steps', type=int, default=30, help="Number of steps for walking gait")
    parser.add_argument('--stride', type=float, default=25.0, help="Stride length in mm (e.g. 25.0)")
    parser.add_argument('--leg', default='FL', help="Target leg ('FL', 'FR', 'RL', 'RR', or 'ALL')")
    parser.add_argument('--cx', type=float, default=0.0, help="Foot Cx in mm")
    parser.add_argument('--cy', type=float, default=-49.0, help="Foot Cy in mm")
    parser.add_argument('--beta', type=float, default=2.26, help="Rear motor angle in radians")
    parser.add_argument('--theta', type=float, default=0.88, help="Front motor angle in radians")
    args = parser.parse_args()

    robot = QuadrupedAPI()

    if args.action == 'stand':
        print(f"[Action] Standing all 4 legs at Cy = {args.height:.1f} mm")
        robot.stand(args.height)

    elif args.action == 'crouch':
        print(f"[Action] Crouching all 4 legs at Cy = -35.0 mm")
        robot.crouch(-35.0)

    elif args.action == 'walk':
        print(f"[Action] Executing dynamic Trot Gait for {args.steps} steps...")
        robot.trot_gait(steps=args.steps, stride_length_mm=args.stride, stance_height_mm=args.height)

    elif args.action == 'sweep':
        print(f"[Action] Sweeping leg {args.leg} across horizontal ground line Cy = {args.height:.1f} mm...")
        bounds = robot.kinematics.get_boundaries(args.height)
        min_cx, max_cx, stride = bounds
        print(f"  Valid Stride: [{min_cx:.1f}, {max_cx:.1f}] mm (Total: {stride:.1f} mm)")
        
        # Smooth horizontal oscillation
        for _ in range(3):
            # Move from min_cx to max_cx
            for i in range(50):
                cx = min_cx + (i / 49.0) * stride * 0.9
                robot.set_foot_position(args.leg, cx, args.height)
                time.sleep(0.02)
            # Move from max_cx back to min_cx
            for i in range(50):
                cx = max_cx - (i / 49.0) * stride * 0.9
                robot.set_foot_position(args.leg, cx, args.height)
                time.sleep(0.02)
        robot.stand(args.height)

    elif args.action == 'set_foot':
        print(f"[Action] Setting {args.leg} foot to ({args.cx:.1f}, {args.cy:.1f}) mm")
        success = robot.set_foot_position(args.leg, args.cx, args.cy)
        if success:
            print("✓ Motor positions updated successfully.")

    elif args.action == 'set_angles':
        print(f"[Action] Setting {args.leg} motor angles to beta={args.beta:.3f} rad, theta={args.theta:.3f} rad")
        robot.set_leg_angles(args.leg, args.beta, args.theta)
        print("✓ Joint commands sent.")

if __name__ == "__main__":
    main()
