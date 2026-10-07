#!/usr/bin/env python3
"""
walk_robot.py - Gait controller for the Gazebo Sim quadruped, driven by the SAME
five-bar kinematics and foot trajectory as five-bar-leg-simulator.html.

Geometry (from the simulator, mm):
    motor base separation  Bx = 12.2   (motors D at x=-6.1, A at x=+6.1, y=0)
    proximal link          L1 = 44.62  (motor -> elbow)
    distal link            L2 = 64.0   (elbow -> foot)
    ground height          Cy = -54.4  (foot is 54.4 mm below the motor line)
    stride length          20 .. 100 mm
    ground clearance       20 mm  (swing foot peak lift)

Foot trajectory:
    phase 0.0-0.5  STANCE : foot pushes -S/2 -> +S/2 at ground height (propels body forward)
    phase 0.5-1.0  SWING  : foot returns +S/2 -> -S/2, y += lift*sin(pi*t)

Gait phase offsets (simulator's phaseOffsets()):
    trot : FL=0   RR=0    FR=0.5 RL=0.5
    pace : FL=0   RL=0    FR=0.5 RR=0.5
    walk : FL=0   RR=0.25 FR=0.5 RL=0.75

Joint angle convention
    joint_1 = delta of the LEFT  motor D (x=-Bx/2)  (theta_L - theta_L_stand)
    joint_2 = delta of the RIGHT motor A (x=+Bx/2)  (theta_R - theta_R_stand)
    "Elbow Out" configuration, angles in radians, 0.0 = standing pose
    (foot directly below the motor midpoint at ground height).
    Both deltas increase when the foot moves forward (+X), as in the previous
    controller.

Usage:
    python3 walk_robot.py                         # trot, stride 60 mm, forever
    python3 walk_robot.py --stride 100 --cycles 5
    python3 walk_robot.py --gait walk --speed 0.25
    python3 walk_robot.py --action backward
    python3 walk_robot.py --action turn_left
    python3 walk_robot.py --action stand | crouch
    python3 walk_robot.py --dry-run               # no Gazebo, print angles
"""

import sys
import time
import math
import argparse
import signal
import subprocess
import os
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from line_sensor import LineSensorArray

try:
    from gz import transport
    from gz.msgs.double_pb2 import Double
    GZ_TRANSPORT_AVAILABLE = True
except ImportError:
    GZ_TRANSPORT_AVAILABLE = False


# -----------------------------------------------------------------------------
# Robot geometry (mm) - from the simulator
# -----------------------------------------------------------------------------
BASE_SEPARATION = 12.2     # Bx
L1 = 44.62                 # proximal link
L2 = 64.0                  # distal link
GROUND_HEIGHT = 54.4       # foot depth below motor line  (Cy = -54.4)
GROUND_CLEARANCE = 20.0    # swing lift
STRIDE_MIN, STRIDE_MAX = 20.0, 100.0

JOINTS = [
    {"joint": "left_front_1",  "leg": "FL", "motor": 1, "link": "link1", "desc": "Front Left  - Motor 1 (link1)"},
    {"joint": "left_front_2",  "leg": "FL", "motor": 2, "link": "link2", "desc": "Front Left  - Motor 2 (link2)"},
    {"joint": "left_back_1",   "leg": "RL", "motor": 1, "link": "link3", "desc": "Back Left   - Motor 1 (link3)"},
    {"joint": "left_back_2",   "leg": "RL", "motor": 2, "link": "link4", "desc": "Back Left   - Motor 2 (link4)"},
    {"joint": "right_front_1", "leg": "FR", "motor": 1, "link": "link5", "desc": "Front Right - Motor 1 (link5)"},
    {"joint": "right_front_2", "leg": "FR", "motor": 2, "link": "link6", "desc": "Front Right - Motor 2 (link6)"},
    {"joint": "right_back_1",  "leg": "RR", "motor": 1, "link": "link7", "desc": "Back Right  - Motor 1 (link7)"},
    {"joint": "right_back_2",  "leg": "RR", "motor": 2, "link": "link8", "desc": "Back Right  - Motor 2 (link8)"},
]
LEG_JOINTS = {
    "FL": ("left_front_1", "left_front_2"),
    "RL": ("left_back_1", "left_back_2"),
    "FR": ("right_front_1", "right_front_2"),
    "RR": ("right_back_1", "right_back_2"),
}
TOPIC_TEMPLATE = "/dog_robot/{joint}/cmd_pos"


# -----------------------------------------------------------------------------
# Five-bar kinematics (port of solve2R from the simulator)
# -----------------------------------------------------------------------------
class IKError(Exception):
    pass


class FiveBarLeg:
    def __init__(self, bx=BASE_SEPARATION, l1=L1, l2=L2, ground=GROUND_HEIGHT):
        self.bx, self.l1, self.l2 = bx, l1, l2
        self.ground = ground
        # standing reference (foot at x=0, y=-ground)
        self.stand_l, self.stand_r = self._thetas(0.0, -ground)

    def _solve2r(self, px, py, cx, cy, sign):
        dx, dy = cx - px, cy - py
        d = math.hypot(dx, dy)
        if d == 0 or d > self.l1 + self.l2 or d < abs(self.l1 - self.l2):
            raise IKError(f"foot ({cx:.1f},{cy:.1f}) unreachable (d={d:.1f})")
        a = math.atan2(dy, dx)
        cos_alpha = (self.l1**2 + d**2 - self.l2**2) / (2 * self.l1 * d)
        alpha = math.acos(max(-1.0, min(1.0, cos_alpha)))
        return a + sign * alpha

    def _thetas(self, cx, cy):
        """Absolute motor angles (rad, +X axis, CCW). Elbow Out: L=-1, R=+1."""
        th_l = self._solve2r(-self.bx / 2, 0.0, cx, cy, -1)
        th_r = self._solve2r(+self.bx / 2, 0.0, cx, cy, +1)
        return th_l, th_r

    def reach_x(self, cy):
        """(min, max) reachable foot x at height cy."""
        lo = hi = None
        x = -150.0
        while x <= 150.0:
            try:
                self._thetas(x, cy)
                lo = x if lo is None else lo
                hi = x
            except IKError:
                pass
            x += 0.5
        return lo, hi

    def joint_deltas(self, cx, cy):
        """Foot (x, y) in mm -> (joint_1, joint_2) deltas in radians vs standing."""
        th_l, th_r = self._thetas(cx, cy)
        return th_l - self.stand_l, th_r - self.stand_r


# -----------------------------------------------------------------------------
# Gait (port of footTrajectory / phaseOffsets from the simulator)
# -----------------------------------------------------------------------------
PHASE_OFFSETS = {
    "trot": {"FL": 0.0, "RR": 0.0,  "FR": 0.5, "RL": 0.5},
    "pace": {"FL": 0.0, "RL": 0.0,  "FR": 0.5, "RR": 0.5},
    "walk": {"FL": 0.0, "RR": 0.25, "FR": 0.5, "RL": 0.75},
}


def foot_trajectory(phase, stride, lift, base_cy):
    """
    Forward walking foot trajectory.
    Robot coordinate frame: Front is -X, Back is +X.
    STANCE (phase 0.0 - 0.5):
        Foot is on ground (y = base_cy).
        Foot pushes from front (-stride/2) to back (+stride/2).
        Reaction force drives robot body forward (-X).
    SWING (phase 0.5 - 1.0):
        Foot lifts off ground (y = base_cy + lift * sin(pi * t)).
        Foot returns from back (+stride/2) to front (-stride/2) in the air.
    """
    p = phase % 1.0
    if p < 0.5:
        t = p / 0.5
        return -stride / 2 + t * stride, base_cy, True
    t = (p - 0.5) / 0.5
    return (stride / 2 - t * stride,
            base_cy + lift * math.sin(math.pi * t),
            False)


class GaitController:
    def __init__(self, gait="trot", stride=60.0, lift=GROUND_CLEARANCE,
                 ground=GROUND_HEIGHT):
        self.leg = FiveBarLeg(ground=ground)
        self.gait = gait
        self.stride = stride
        self.lift = lift
        self.base_cy = -ground
        self.offsets = PHASE_OFFSETS[gait]
        self._check_reach()

    def _check_reach(self):
        # worst cases: full stride at ground level, and mid-swing at peak lift
        for (x, y) in [(self.stride / 2, self.base_cy),
                       (-self.stride / 2, self.base_cy),
                       (0.0, self.base_cy + self.lift)]:
            self.leg.joint_deltas(x, y)   # raises IKError if unreachable

    def targets(self, t, stride_scale_l=1.0, stride_scale_r=1.0, direction=+1):
        """
        t: gait time in cycles (phase). direction=+1 forward, -1 backward.
        Returns (joint_targets dict, per-leg info dict).
        """
        joints, info = {}, {}
        for leg, off in self.offsets.items():
            scale = stride_scale_l if leg in ("FL", "RL") else stride_scale_r
            stride_mm = self.stride * scale
            x, y, stance = foot_trajectory(t + off,
                                           stride_mm,
                                           self.lift, self.base_cy)
            if direction < 0:
                x = -x  # mirror trajectory so the body moves backwards
            d1, d2 = self.leg.joint_deltas(x, y)
            j1, j2 = LEG_JOINTS[leg]
            joints[j1], joints[j2] = d1, d2
            info[leg] = (x, y, stance, stride_mm)
        return joints, info



# -----------------------------------------------------------------------------
# Live monitor web server: exposes exactly what is sent to Gazebo
# -----------------------------------------------------------------------------
STATE_LOCK = threading.Lock()
STATE = {"joints": {}, "legs": {}, "phase": 0.0, "ts": 0.0, "action": "idle"}


def update_state(**kw):
    with STATE_LOCK:
        STATE.update(kw)


class MonitorHandler(BaseHTTPRequestHandler):
    def _send(self, body, ctype):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/state"):
            with STATE_LOCK:
                body = json.dumps(STATE).encode()
            self._send(body, "application/json")
        elif self.path in ("/", "/index.html"):
            path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "robot_monitor.html")
            try:
                with open(path, "rb") as f:
                    self._send(f.read(), "text/html; charset=utf-8")
            except OSError:
                self.send_error(404, "robot_monitor.html not found next to walk_robot.py")
        else:
            self.send_error(404)

    def log_message(self, *a):
        pass


def start_web(port):
    srv = ThreadingHTTPServer(("127.0.0.1", port), MonitorHandler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"✓ Live monitor: http://localhost:{port}")

# -----------------------------------------------------------------------------
# Gazebo bridge
# -----------------------------------------------------------------------------
class GazeboBridge:
    def __init__(self, dry_run=False):
        self.dry_run = dry_run
        self.use_native = GZ_TRANSPORT_AVAILABLE and not dry_run
        self.publishers = {}
        if dry_run:
            print("! Dry run: nothing is sent to Gazebo")
        elif self.use_native:
            self.node = transport.Node()
            for item in JOINTS:
                topic = TOPIC_TEMPLATE.format(joint=item["joint"])
                self.publishers[item["joint"]] = self.node.advertise(topic, Double)
            print("✓ Gazebo Sim Transport: Connected (Native Python)")
        else:
            print("! Gazebo Sim Transport: Fallback (CLI subprocess)")

    def send(self, angles):
        update_state(joints={j: float(a) for j, a in angles.items()}, ts=time.time())
        if self.dry_run:
            return
        for joint, angle in angles.items():
            if self.use_native and joint in self.publishers:
                msg = Double()
                msg.data = float(angle)
                self.publishers[joint].publish(msg)
            else:
                subprocess.run(
                    ["gz", "topic", "-t", TOPIC_TEMPLATE.format(joint=joint),
                     "-m", "gz.msgs.Double", "-p", f"data: {angle}"],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def stand(self):
        zero = {item["joint"]: 0.0 for item in JOINTS}
        for _ in range(5):
            self.send(zero)
            time.sleep(0.02)


def smoothstep(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3 - 2 * x)


# -----------------------------------------------------------------------------
# Main
# -----------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="Five-bar quadruped walker (Gazebo Sim)")
    ap.add_argument("--action", default="walk",
                    choices=["walk", "backward", "turn_left", "turn_right", "stand", "crouch", "follow_line"])
    ap.add_argument("--gait", default="trot", choices=list(PHASE_OFFSETS))
    ap.add_argument("--stride", type=float, default=60.0,
                    help=f"stride length mm ({STRIDE_MIN:.0f}-{STRIDE_MAX:.0f}, default 60)")
    ap.add_argument("--lift", type=float, default=GROUND_CLEARANCE,
                    help="ground clearance mm (default 20)")
    ap.add_argument("--ground", type=float, default=GROUND_HEIGHT,
                    help="ground height mm (default 54.4)")
    ap.add_argument("--speed", type=float, default=0.35,
                    help="gait cycles per second (default 0.35, as in the simulator)")
    ap.add_argument("--cycles", type=int, default=0, help="0 = continuous")
    ap.add_argument("--rate", type=float, default=50.0, help="command rate Hz (default 50)")
    ap.add_argument("--ramp", type=float, default=1.0, help="seconds to ease into the gait")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--web", action="store_true", help="serve live monitor page")
    ap.add_argument("--port", type=int, default=8000, help="monitor port (default 8000)")
    args = ap.parse_args()

    if not (STRIDE_MIN <= args.stride <= STRIDE_MAX):
        ap.error(f"--stride must be between {STRIDE_MIN:.0f} and {STRIDE_MAX:.0f} mm")

    bridge = GazeboBridge(dry_run=args.dry_run)
    ref = FiveBarLeg(ground=args.ground)
    update_state(action=args.action, gait=args.gait, stride=args.stride, lift=args.lift,
                 ground=args.ground, speed=args.speed,
                 geometry={"bx": BASE_SEPARATION, "l1": L1, "l2": L2},
                 stand=[ref.stand_l, ref.stand_r],
                 joint_info=[{"joint": j["joint"], "leg": j["leg"], "link": j["link"], "desc": j["desc"]} for j in JOINTS])
    if args.web:
        start_web(args.port)

    if args.action == "stand":
        print("Standing (all joints 0.0 rad)")
        bridge.stand()
        return

    if args.action == "crouch":
        leg = FiveBarLeg(ground=35.0)
        # deltas relative to the normal standing pose (ground height args.ground)
        ref = FiveBarLeg(ground=args.ground)
        tl, tr = leg._thetas(0.0, -35.0)
        d1, d2 = tl - ref.stand_l, tr - ref.stand_r
        ang = {item["joint"]: (d1 if item["motor"] == 1 else d2) for item in JOINTS}
        for _ in range(20):
            bridge.send(ang)
            time.sleep(0.02)
        print(f"Crouched (foot depth 35 mm): j1={math.degrees(d1):+.1f}°  j2={math.degrees(d2):+.1f}°")
        return

    try:
        ctrl = GaitController(args.gait, args.stride, args.lift, args.ground)
    except IKError as e:
        sys.exit(f"Parameters not reachable by the linkage: {e}")

    scale_l = scale_r = 1.0
    direction = +1
    if args.action == "turn_left":
        scale_l, scale_r = 0.4, 1.0
    elif args.action == "turn_right":
        scale_l, scale_r = 1.0, 0.4
    elif args.action == "backward":
        direction = -1

    lo, hi = ctrl.leg.reach_x(-args.ground)
    print("=" * 70)
    print(f"  {args.action.upper()} | gait={args.gait} stride={args.stride:g}mm "
          f"lift={args.lift:g}mm ground={args.ground:g}mm")
    print(f"  L1={L1} L2={L2} Bx={BASE_SEPARATION} | speed={args.speed} Hz | "
          f"reachable Cx at ground: {lo:.1f}..{hi:.1f} mm")
    print("=" * 70)

    running = True

    def on_sigint(sig, frame):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, on_sigint)

    ir_sensor = LineSensorArray()

    dt = 1.0 / args.rate
    t0 = time.monotonic()
    last_print = 0.0
    try:
        while running:
            now = time.monotonic() - t0
            t = now * args.speed
            if args.cycles and t >= args.cycles:
                print(f"\nCompleted {args.cycles} gait cycle(s).")
                break

            ir_raw, ir_err, on_line, ir_status = ir_sensor.read()

            if args.action == "follow_line":
                if on_line:
                    kp = 0.015
                    steering = max(-0.6, min(0.6, kp * ir_err))
                    scale_l = max(0.25, min(1.25, 1.0 + steering))
                    scale_r = max(0.25, min(1.25, 1.0 - steering))
                else:
                    if ir_status == "LOST_LEFT":
                        scale_l, scale_r = 0.35, 1.05
                    else:
                        scale_l, scale_r = 1.05, 0.35

            joints, info = ctrl.targets(t, scale_l, scale_r, direction)
            k = smoothstep(now / args.ramp) if args.ramp > 0 else 1.0
            if k < 1.0:
                joints = {j: v * k for j, v in joints.items()}

            update_state(
                legs={l: {"x": v[0], "y": v[1], "stance": v[2], "stride": round(v[3], 1)} for l, v in info.items()},
                strides={l: round(info[l][3], 1) for l in ("FL", "FR", "RL", "RR")},
                phase=t % 1,
                ir={"readings": ir_raw, "error_mm": ir_err, "on_line": on_line, "status": ir_status}
            )
            bridge.send(joints)

            if now - last_print > 0.1:
                last_print = now
                s_strides = f"FL:{info['FL'][3]:.1f} FR:{info['FR'][3]:.1f} RL:{info['RL'][3]:.1f} RR:{info['RR'][3]:.1f}mm"
                bar = ir_sensor.format_bar(ir_raw)
                sys.stdout.write(f"\r[{t % 1:4.2f}] Strides:[{s_strides}] | IR:{bar} {ir_err:+5.1f}mm ({ir_status:<8})")
                sys.stdout.flush()
            time.sleep(dt)
    finally:
        print("\nReturning to standing pose.")
        bridge.stand()


if __name__ == "__main__":
    main()