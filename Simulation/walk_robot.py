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
# Live monitor web server: exposes exactly what is sent to Gazebo & PID tuning
# -----------------------------------------------------------------------------
STATE_LOCK = threading.Lock()
STATE = {"joints": {}, "legs": {}, "phase": 0.0, "ts": 0.0, "action": "idle"}

PID_LOCK = threading.Lock()
PID_SETTINGS = {
    "kp": 0.0256,
    "ki": 0.0072,
    "kd": 0.0017,
    "max_steering": 0.6226,
    "speed": 0.4926,
    "stride": 74.08,
    "lift": 20.65,
    "action": "follow_line",
    "gait": "trot",
    "reset_i": False,
}

# -----------------------------------------------------------------------------
# Reinforcement Learning State & Background Optimizer
# -----------------------------------------------------------------------------
RL_LOCK = threading.Lock()
RL_ENGINE_INSTANCE = None
RL_THREAD = None
RL_STATE = {
    "running": False,
    "episode": 0,
    "total_episodes": 30,
    "generation": 0,
    "best_cost": None,
    "best_params": None,
    "best_result": None,
    "current_cost": None,
    "current_eval": None,
    "history": [],
}

# Load previously saved best parameters if available
BEST_PARAMS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "best_pid_params.json")
if os.path.isfile(BEST_PARAMS_FILE):
    try:
        with open(BEST_PARAMS_FILE, "r") as f:
            _saved = json.load(f)
            if "best_params" in _saved:
                RL_STATE["best_params"] = _saved["best_params"]
                RL_STATE["best_cost"] = _saved.get("best_cost")
                RL_STATE["best_result"] = _saved.get("best_result")
                for k in ("kp", "ki", "kd", "max_steering", "speed", "stride", "lift"):
                    if k in _saved["best_params"]:
                        PID_SETTINGS[k] = float(_saved["best_params"][k])
    except Exception:
        pass


def update_state(**kw):
    with STATE_LOCK:
        STATE.update(kw)


class MonitorHandler(BaseHTTPRequestHandler):
    def _send(self, body, ctype):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self._send(b'{"status":"ok"}', "application/json")

    def do_POST(self):
        global RL_ENGINE_INSTANCE, RL_THREAD
        content_length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(content_length) if content_length > 0 else b"{}"
        try:
            data = json.loads(body.decode("utf-8")) if body else {}
        except Exception:
            data = {}

        if self.path in ("/tune", "/api/tune", "/set_pid"):
            try:
                with PID_LOCK:
                    for k in ("kp", "ki", "kd", "max_steering", "speed", "stride", "lift"):
                        if k in data and data[k] is not None:
                            val = float(data[k])
                            if k == "lift":
                                val = max(10.0, val)  # Strict constraint: min 10mm
                            PID_SETTINGS[k] = val
                    if "action" in data and data["action"] in (
                        "walk", "backward", "turn_left", "turn_right", "stand", "crouch", "follow_line"
                    ):
                        PID_SETTINGS["action"] = str(data["action"])
                    if "gait" in data and data["gait"] in PHASE_OFFSETS:
                        PID_SETTINGS["gait"] = str(data["gait"])
                    if data.get("reset_i"):
                        PID_SETTINGS["reset_i"] = True
                    current_copy = dict(PID_SETTINGS)
                resp = json.dumps({"status": "ok", "settings": current_copy}).encode("utf-8")
                self._send(resp, "application/json")
            except Exception as e:
                self.send_response(400)
                self.send_header("Content-Type", "application/json")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(json.dumps({"status": "error", "message": str(e)}).encode("utf-8"))

        elif self.path == "/rl/start":
            try:
                from rl_tuner import NESCalibrationEngine
                with RL_LOCK:
                    if RL_STATE["running"]:
                        self._send(json.dumps({"status": "already_running", "state": RL_STATE}).encode(), "application/json")
                        return

                    dry_run = bool(data.get("dry_run", False))
                    episodes = int(data.get("episodes", 24))
                    pop = int(data.get("pop", 4))
                    max_gens = max(1, math.ceil(episodes / (pop * 2)))

                    engine = NESCalibrationEngine(
                        dry_run=dry_run,
                        population_size=pop,
                        max_generations=max_gens,
                        save_path=BEST_PARAMS_FILE
                    )
                    RL_ENGINE_INSTANCE = engine
                    RL_STATE["running"] = True
                    RL_STATE["total_episodes"] = max_gens * (pop * 2)
                    RL_STATE["episode"] = 0
                    RL_STATE["generation"] = 0

                def _rl_worker():
                    def on_ep(info):
                        with RL_LOCK:
                            RL_STATE["episode"] = info["episode"]
                            RL_STATE["generation"] = info["generation"]
                            RL_STATE["current_cost"] = info["current_cost"]
                            RL_STATE["best_cost"] = info["best_cost"]
                            RL_STATE["current_eval"] = info["eval"]
                            RL_STATE["best_params"] = info["best_params"]

                    def on_gen(info):
                        with RL_LOCK:
                            RL_STATE["history"].append(info)

                    try:
                        res = engine.run_calibration(episode_callback=on_ep, gen_callback=on_gen)
                        with RL_LOCK:
                            RL_STATE["running"] = False
                            RL_STATE["best_cost"] = res["best_cost"]
                            RL_STATE["best_params"] = res["best_params"]
                            RL_STATE["best_result"] = res["best_result"]
                    except Exception as err:
                        with RL_LOCK:
                            RL_STATE["running"] = False
                            RL_STATE["error"] = str(err)

                RL_THREAD = threading.Thread(target=_rl_worker, daemon=True)
                RL_THREAD.start()

                self._send(json.dumps({"status": "started", "total_episodes": RL_STATE["total_episodes"]}).encode(), "application/json")
            except Exception as e:
                self.send_response(500)
                self.send_header("Content-Type", "application/json")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(json.dumps({"status": "error", "message": str(e)}).encode())

        elif self.path == "/rl/stop":
            with RL_LOCK:
                if RL_ENGINE_INSTANCE and RL_STATE["running"]:
                    RL_ENGINE_INSTANCE.stop()
                    RL_STATE["running"] = False
            self._send(b'{"status":"stopped"}', "application/json")

        elif self.path == "/rl/apply_best":
            with RL_LOCK:
                best = RL_STATE.get("best_params")
            if not best and os.path.isfile(BEST_PARAMS_FILE):
                try:
                    with open(BEST_PARAMS_FILE, "r") as f:
                        saved = json.load(f)
                        best = saved.get("best_params")
                except Exception:
                    pass

            if best:
                with PID_LOCK:
                    for k in ("kp", "ki", "kd", "max_steering", "speed", "stride", "lift"):
                        if k in best:
                            val = float(best[k])
                            if k == "lift":
                                val = max(10.0, val)
                            PID_SETTINGS[k] = val
                    PID_SETTINGS["reset_i"] = True
                    applied = dict(PID_SETTINGS)
                self._send(json.dumps({"status": "applied", "settings": applied}).encode(), "application/json")
            else:
                self.send_response(400)
                self.send_header("Content-Type", "application/json")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(b'{"status":"error","message":"No best parameters available to apply"}')
        else:
            self.send_error(404)

    def do_HEAD(self):
        self.do_GET()

    def do_GET(self):
        if self.path.startswith("/state"):
            with STATE_LOCK:
                body = json.dumps(STATE).encode()
            self._send(body, "application/json")
        elif self.path.startswith("/rl/state"):
            with RL_LOCK:
                body = json.dumps(RL_STATE).encode()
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
    srv = ThreadingHTTPServer(("0.0.0.0", port), MonitorHandler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"✓ Live monitor & PID tuner: http://localhost:{port}")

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
    ap.add_argument("--stride", type=float, default=PID_SETTINGS["stride"],
                    help=f"stride length mm (default {PID_SETTINGS['stride']:.1f})")
    ap.add_argument("--lift", type=float, default=PID_SETTINGS["lift"],
                    help=f"ground clearance mm (default {PID_SETTINGS['lift']:.1f}, min 10)")
    ap.add_argument("--ground", type=float, default=GROUND_HEIGHT,
                    help="ground height mm (default 54.4)")
    ap.add_argument("--speed", type=float, default=PID_SETTINGS["speed"],
                    help=f"gait cycles per second (default {PID_SETTINGS['speed']:.2f})")
    ap.add_argument("--kp", type=float, default=PID_SETTINGS["kp"], help=f"PID proportional gain (default {PID_SETTINGS['kp']})")
    ap.add_argument("--ki", type=float, default=PID_SETTINGS["ki"], help=f"PID integral gain (default {PID_SETTINGS['ki']})")
    ap.add_argument("--kd", type=float, default=PID_SETTINGS["kd"], help=f"PID derivative gain (default {PID_SETTINGS['kd']})")
    ap.add_argument("--max-steering", type=float, default=PID_SETTINGS["max_steering"], help=f"Max steering differential (default {PID_SETTINGS['max_steering']:.2f})")
    ap.add_argument("--cycles", type=int, default=0, help="0 = continuous")
    ap.add_argument("--rate", type=float, default=50.0, help="command rate Hz (default 50)")
    ap.add_argument("--ramp", type=float, default=1.0, help="seconds to ease into the gait")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--web", action="store_true", help="serve live monitor page")
    ap.add_argument("--port", type=int, default=8000, help="monitor port (default 8000)")
    args = ap.parse_args()

    args.lift = max(10.0, args.lift)
    if not (STRIDE_MIN <= args.stride <= STRIDE_MAX):
        ap.error(f"--stride must be between {STRIDE_MIN:.0f} and {STRIDE_MAX:.0f} mm")

    with PID_LOCK:
        PID_SETTINGS["kp"] = args.kp
        PID_SETTINGS["ki"] = args.ki
        PID_SETTINGS["kd"] = args.kd
        PID_SETTINGS["max_steering"] = args.max_steering
        PID_SETTINGS["speed"] = args.speed
        PID_SETTINGS["stride"] = args.stride
        PID_SETTINGS["lift"] = args.lift
        PID_SETTINGS["action"] = args.action
        PID_SETTINGS["gait"] = args.gait

    bridge = GazeboBridge(dry_run=args.dry_run)
    ref = FiveBarLeg(ground=args.ground)
    update_state(action=args.action, gait=args.gait, stride=args.stride, lift=args.lift,
                 ground=args.ground, speed=args.speed,
                 geometry={"bx": BASE_SEPARATION, "l1": L1, "l2": L2},
                 stand=[ref.stand_l, ref.stand_r],
                 joint_info=[{"joint": j["joint"], "leg": j["leg"], "link": j["link"], "desc": j["desc"]} for j in JOINTS],
                 pid=dict(PID_SETTINGS),
                 pid_telemetry={"error_mm": 0.0, "p_term": 0.0, "i_term": 0.0, "d_term": 0.0,
                                "steering": 0.0, "scale_l": 1.0, "scale_r": 1.0, "i_accum": 0.0})
    if args.web:
        start_web(args.port)

    if args.action == "stand" and not args.web:
        print("Standing (all joints 0.0 rad)")
        bridge.stand()
        return

    if args.action == "crouch" and not args.web:
        leg = FiveBarLeg(ground=35.0)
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
    t_prev = t0
    phase = 0.0
    last_print = 0.0
    prev_ir_err = 0.0
    i_accum = 0.0
    last_action = args.action

    current_stride = args.stride
    current_lift = args.lift
    current_gait = args.gait
    total_cycles = 0.0

    try:
        while running:
            t_now = time.monotonic()
            dt_actual = max(0.0001, t_now - t_prev)
            t_prev = t_now

            # Live settings lookup
            with PID_LOCK:
                kp = PID_SETTINGS["kp"]
                ki = PID_SETTINGS["ki"]
                kd = PID_SETTINGS["kd"]
                max_steering = PID_SETTINGS["max_steering"]
                speed = PID_SETTINGS["speed"]
                target_stride = PID_SETTINGS["stride"]
                target_lift = PID_SETTINGS["lift"]
                target_gait = PID_SETTINGS["gait"]
                action = PID_SETTINGS["action"]
                if PID_SETTINGS.get("reset_i"):
                    i_accum = 0.0
                    PID_SETTINGS["reset_i"] = False

            # Dynamically update GaitController if stride, lift, or gait changed
            if (target_stride != current_stride or target_lift != current_lift or target_gait != current_gait):
                try:
                    new_ctrl = GaitController(target_gait, target_stride, target_lift, args.ground)
                    ctrl = new_ctrl
                    current_stride = target_stride
                    current_lift = target_lift
                    current_gait = target_gait
                except IKError:
                    with PID_LOCK:
                        PID_SETTINGS["stride"] = current_stride
                        PID_SETTINGS["lift"] = current_lift
                        PID_SETTINGS["gait"] = current_gait

            if action != last_action:
                i_accum = 0.0
                last_action = action

            ir_raw, ir_err, on_line, ir_status = ir_sensor.read()

            direction = +1
            p_term = 0.0
            i_term = 0.0
            d_term = 0.0
            steering = 0.0
            scale_l = 1.0
            scale_r = 1.0

            if action == "stand":
                scale_l, scale_r = 0.0, 0.0
                zero = {item["joint"]: 0.0 for item in JOINTS}
                bridge.send(zero)
                update_state(
                    action=action, gait=current_gait, stride=current_stride, lift=current_lift,
                    speed=speed, phase=phase,
                    pid={"kp": kp, "ki": ki, "kd": kd, "max_steering": max_steering,
                         "speed": speed, "stride": current_stride, "lift": current_lift,
                         "action": action, "gait": current_gait},
                    pid_telemetry={"error_mm": ir_err, "p_term": 0.0, "i_term": 0.0, "d_term": 0.0,
                                   "steering": 0.0, "scale_l": 0.0, "scale_r": 0.0, "i_accum": 0.0},
                    ir={"readings": ir_raw, "error_mm": ir_err, "on_line": on_line, "status": ir_status}
                )
                time.sleep(dt)
                continue

            elif action == "follow_line":
                if on_line:
                    p_term = kp * ir_err
                    i_accum += ir_err * dt_actual
                    max_i_contrib = 0.25
                    if ki > 1e-6:
                        i_accum = max(-max_i_contrib / ki, min(max_i_contrib / ki, i_accum))
                        i_term = ki * i_accum
                    else:
                        i_accum = 0.0
                        i_term = 0.0

                    d_err = (ir_err - prev_ir_err) / dt_actual
                    prev_ir_err = ir_err
                    d_term = kd * d_err

                    raw_steering = p_term + i_term + d_term
                    steering = max(-max_steering, min(max_steering, raw_steering))

                    scale_l = max(0.20, min(1.40, 1.0 + steering))
                    scale_r = max(0.20, min(1.40, 1.0 - steering))
                else:
                    i_accum = 0.0
                    prev_ir_err = ir_err
                    p_term = 0.0
                    i_term = 0.0
                    d_term = 0.0
                    if ir_status == "LOST_LEFT":
                        steering = -max_steering
                        scale_l, scale_r = max(0.20, 1.0 - max_steering), 1.0
                    else:
                        steering = max_steering
                        scale_l, scale_r = 1.0, max(0.20, 1.0 - max_steering)

            elif action == "walk":
                scale_l, scale_r = 1.0, 1.0
                direction = +1
            elif action == "backward":
                scale_l, scale_r = 1.0, 1.0
                direction = -1
            elif action == "turn_left":
                scale_l, scale_r = 0.40, 1.0
                direction = +1
                steering = -0.60
            elif action == "turn_right":
                scale_l, scale_r = 1.0, 0.40
                direction = +1
                steering = +0.60
            elif action == "crouch":
                scale_l, scale_r = 0.0, 0.0
                leg_crouch = FiveBarLeg(ground=35.0)
                ref = FiveBarLeg(ground=args.ground)
                tl, tr = leg_crouch._thetas(0.0, -35.0)
                d1, d2 = tl - ref.stand_l, tr - ref.stand_r
                ang = {item["joint"]: (d1 if item["motor"] == 1 else d2) for item in JOINTS}
                bridge.send(ang)
                update_state(
                    action=action, gait=current_gait, stride=current_stride, lift=current_lift,
                    speed=speed, phase=phase,
                    pid={"kp": kp, "ki": ki, "kd": kd, "max_steering": max_steering,
                         "speed": speed, "stride": current_stride, "lift": current_lift,
                         "action": action, "gait": current_gait},
                    pid_telemetry={"error_mm": ir_err, "p_term": 0.0, "i_term": 0.0, "d_term": 0.0,
                                   "steering": 0.0, "scale_l": 0.0, "scale_r": 0.0, "i_accum": 0.0},
                    ir={"readings": ir_raw, "error_mm": ir_err, "on_line": on_line, "status": ir_status}
                )
                time.sleep(dt)
                continue

            # Advance gait phase smoothly
            phase = (phase + speed * dt_actual) % 1.0
            total_cycles += speed * dt_actual
            if args.cycles and total_cycles >= args.cycles:
                print(f"\nCompleted {args.cycles} gait cycle(s).")
                break

            joints, info = ctrl.targets(phase, scale_l, scale_r, direction)
            k = smoothstep((t_now - t0) / args.ramp) if args.ramp > 0 else 1.0
            if k < 1.0:
                joints = {j: v * k for j, v in joints.items()}

            update_state(
                action=action, gait=current_gait, stride=current_stride, lift=current_lift,
                speed=speed, phase=phase,
                legs={l: {"x": v[0], "y": v[1], "stance": v[2], "stride": round(v[3], 1)} for l, v in info.items()},
                strides={l: round(info[l][3], 1) for l in ("FL", "FR", "RL", "RR")},
                ir={"readings": ir_raw, "error_mm": ir_err, "on_line": on_line, "status": ir_status},
                pid={"kp": kp, "ki": ki, "kd": kd, "max_steering": max_steering,
                     "speed": speed, "stride": current_stride, "lift": current_lift,
                     "action": action, "gait": current_gait},
                pid_telemetry={"error_mm": round(ir_err, 2), "p_term": round(p_term, 4),
                               "i_term": round(i_term, 4), "d_term": round(d_term, 4),
                               "steering": round(steering, 4), "scale_l": round(scale_l, 3),
                               "scale_r": round(scale_r, 3), "i_accum": round(i_accum, 3)}
            )
            bridge.send(joints)

            if t_now - last_print > 0.1:
                last_print = t_now
                bar = ir_sensor.format_bar(ir_raw)
                s_strides = f"FL:{info['FL'][3]:.1f} FR:{info['FR'][3]:.1f} RL:{info['RL'][3]:.1f} RR:{info['RR'][3]:.1f}mm"
                sys.stdout.write(f"\r[{phase:4.2f}] PID:[P:{p_term:+.2f} I:{i_term:+.2f} D:{d_term:+.2f}] Steer:{steering:+.2f} | IR:{bar} {ir_err:+5.1f}mm ({ir_status:<8})")
                sys.stdout.flush()

            time.sleep(dt)
    finally:
        print("\nReturning to standing pose.")
        bridge.stand()


if __name__ == "__main__":
    main()