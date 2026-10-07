#!/usr/bin/env python3
"""
five_bar_ik.py -- kinematic closure of the 8 five-bar loops of the dog robot in Gazebo Sim.

DART cannot create loop-closing joints, so the SDF contains open chains only.  This node reads
the ACTUAL servo angles from /dog_robot/joint_states, solves each five-bar loop in closed form
and commands the passive elbow joints (/dog_robot/elbow_<N>/cmd_pos) so both distal links meet
at the foot pivot.

Usage:   python3 five_bar_ik.py [--rate 200]        (run after the simulation has started)
         python3 five_bar_ik.py --selftest          (no Gazebo needed)
"""
import argparse, importlib, math, sys, time

# ---- geometry extracted from model.sdf at the zero pose (model frame, metres, planar XY) ----
# A,E: servo axes   B0,D0: elbow pivots   P0: foot pivot (loop joint)   s*: +-1 = world-z sign of that joint axis
LOOPS = [
    {"name": "joint_loop_FL_1_3", "motor_p": "left_front_1", "motor_c": "left_front_2", "elbow_p": "1", "elbow_c": "3", "A": [-0.0239, -0.0011019], "E": [-0.0117, -0.0011019], "B0": [-0.059852, 0.0013756], "D0": [0.024277, -0.0031874], "P0": [-0.0188778, 0.042541], "sA": 1.0, "sE": 1.0, "sB": 1.0, "sD": 1.0},
    {"name": "joint_loop_FL_2_4", "motor_p": "left_front_1", "motor_c": "left_front_2", "elbow_p": "2", "elbow_c": "4", "A": [-0.0239, -0.0011019], "E": [-0.0117, -0.0011019], "B0": [-0.059928, -0.0019472], "D0": [0.023932, -0.0064931], "P0": [-0.0169254, -0.0478135], "sA": 1.0, "sE": 1.0, "sB": 1.0, "sD": 1.0},
    {"name": "joint_loop_BL_5_7", "motor_p": "left_back_1", "motor_c": "left_back_2", "elbow_p": "5", "elbow_c": "7", "A": [0.1065, -0.0011019], "E": [0.1187, -0.0011019], "B0": [0.070482, 7.46e-05], "D0": [0.154724, -0.0001048], "P0": [0.1161373, 0.0433086], "sA": 1.0, "sE": 1.0, "sB": -1.0, "sD": -1.0},
    {"name": "joint_loop_BL_6_8", "motor_p": "left_back_1", "motor_c": "left_back_2", "elbow_p": "6", "elbow_c": "8", "A": [0.1065, -0.0011019], "E": [0.1187, -0.0011019], "B0": [0.070526, -0.0032488], "D0": [0.154662, -0.0034278], "P0": [0.1090654, -0.0467191], "sA": 1.0, "sE": 1.0, "sB": -1.0, "sD": -1.0},
    {"name": "joint_loop_FR_9_11", "motor_p": "right_front_1", "motor_c": "right_front_2", "elbow_p": "9", "elbow_c": "11", "A": [-0.0239, -0.0011019], "E": [-0.0117, -0.0011019], "B0": [-0.059902, 0.0004867], "D0": [0.024331, -0.0004153], "P0": [-0.0207631, 0.0434026], "sA": 1.0, "sE": 1.0, "sB": 1.0, "sD": 1.0},
    {"name": "joint_loop_FR_10_12", "motor_p": "right_front_1", "motor_c": "right_front_2", "elbow_p": "10", "elbow_c": "12", "A": [-0.0239, -0.0011019], "E": [-0.0117, -0.0011019], "B0": [-0.059896, -0.0028369], "D0": [0.024241, -0.0037377], "P0": [-0.0148539, -0.0467081], "sA": 1.0, "sE": 1.0, "sB": 1.0, "sD": 1.0},
    {"name": "joint_loop_BR_13_15", "motor_p": "right_back_1", "motor_c": "right_back_2", "elbow_p": "13", "elbow_c": "15", "A": [0.1065, -0.0011019], "E": [0.1187, -0.0011019], "B0": [0.070486, 0.0002125], "D0": [0.154729, -0.0003239], "P0": [0.1163257, 0.0432505], "sA": 1.0, "sE": 1.0, "sB": -1.0, "sD": -1.0},
    {"name": "joint_loop_BR_14_16", "motor_p": "right_back_1", "motor_c": "right_back_2", "elbow_p": "14", "elbow_c": "16", "A": [0.1065, -0.0011019], "E": [0.1187, -0.0011019], "B0": [0.070519, -0.003111], "D0": [0.154648, -0.0036465], "P0": [0.108871, -0.0467465], "sA": 1.0, "sE": 1.0, "sB": -1.0, "sD": -1.0},
]

# ---- closed-form five-bar solver ----
def _wrap(a): return (a+math.pi)%(2*math.pi)-math.pi
def _rot(v,a):
    c,s=math.cos(a),math.sin(a); return (c*v[0]-s*v[1], s*v[0]+c*v[1])
def solve_loop(l,thA,thE):
    """Five-bar closure. l: loop geometry at the zero pose; thA/thE: actual motor angles.
    Returns (q_elbow_parent, q_elbow_child) or None if the pose is unreachable."""
    A,E,B0,D0,P0=l['A'],l['E'],l['B0'],l['D0'],l['P0']
    rB=_rot((B0[0]-A[0],B0[1]-A[1]),l['sA']*thA); B=(A[0]+rB[0],A[1]+rB[1])
    rD=_rot((D0[0]-E[0],D0[1]-E[1]),l['sE']*thE); D=(E[0]+rD[0],E[1]+rD[1])
    d1=math.hypot(P0[0]-B0[0],P0[1]-B0[1]); d2=math.hypot(P0[0]-D0[0],P0[1]-D0[1])
    vx,vy=D[0]-B[0],D[1]-B[1]; L=math.hypot(vx,vy)
    if L<1e-9: return None
    a=(d1*d1-d2*d2+L*L)/(2*L); h2=d1*d1-a*a
    if h2<0: return None
    h=math.sqrt(h2); ex,ey=vx/L,vy/L
    s0=1.0 if ((D0[0]-B0[0])*(P0[1]-B0[1])-(D0[1]-B0[1])*(P0[0]-B0[0]))>=0 else -1.0   # keep zero-pose branch
    P=(B[0]+a*ex-s0*h*ey, B[1]+a*ey+s0*h*ex)
    d_b=_wrap(math.atan2(P[1]-B[1],P[0]-B[0])-math.atan2(P0[1]-B0[1],P0[0]-B0[0]))
    d_d=_wrap(math.atan2(P[1]-D[1],P[0]-D[0])-math.atan2(P0[1]-D0[1],P0[0]-D0[0]))
    qB=l['sB']*_wrap(d_b-l['sA']*thA); qD=l['sD']*_wrap(d_d-l['sE']*thE)
    return qB,qD


def _import_gz():
    try:
        from gz.transport import Node
        from gz.msgs.model_pb2 import Model
        from gz.msgs.double_pb2 import Double
        return Node, Model, Double
    except ImportError:
        pass
    for t, m in ((13, 10), (14, 11), (15, 12), (12, 9)):
        try:
            tr = importlib.import_module(f"gz.transport{t}")
            model = importlib.import_module(f"gz.msgs{m}.model_pb2")
            dbl = importlib.import_module(f"gz.msgs{m}.double_pb2")
            return tr.Node, model.Model, dbl.Double
        except ImportError:
            continue
    sys.exit("Could not import gz-transport python bindings (gz.transport / gz-transport13+).")

def selftest():
    for l in LOOPS:
        q0 = solve_loop(l, 0.0, 0.0)
        q1 = solve_loop(l, 0.3, -0.2)
        print(f"{l['name']:20s} zero-pose elbows = ({q0[0]:+.1e}, {q0[1]:+.1e})  at (0.3,-0.2) -> "
              + ("unreachable" if q1 is None else f"({q1[0]:+.3f}, {q1[1]:+.3f}) rad"))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rate", type=float, default=200.0, help="max command rate in Hz")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--ns", default="/dog_robot")
    args = ap.parse_args()
    if args.selftest:
        return selftest()

    Node, Model, Double = _import_gz()
    node = Node()
    pubs = {}
    for l in LOOPS:
        for j in (l["elbow_p"], l["elbow_c"]):
            pubs[j] = node.advertise(f"{args.ns}/elbow_{j}/cmd_pos", Double)
    motor_names = [
        "left_front_1", "left_front_2", "left_back_1", "left_back_2",
        "right_front_1", "right_front_2", "right_back_1", "right_back_2"
    ]
    motor_pubs = {m: node.advertise(f"{args.ns}/{m}/cmd_pos", Double) for m in motor_names}
    
    # Track when an external walker last published a command; hold motors at 0.0 until then
    state = {"last": 0.0, "warned": set(), "last_ext": 0.0}
    period = 1.0 / args.rate
    HOLD_TIMEOUT = 0.5   # seconds of silence before re-asserting stand hold

    def _on_motor_cmd(m):
        """Called whenever walk_robot.py publishes to any motor topic."""
        def cb(msg):
            if abs(msg.data) > 0.015:
                state["last_ext"] = time.monotonic()
        return cb

    for m in motor_names:
        node.subscribe(Double, f"{args.ns}/{m}/cmd_pos", _on_motor_cmd(m))

    def on_state(msg):
        now = time.monotonic()
        if now - state["last"] < period:
            return
        state["last"] = now

        # Continuously hold motors at 0.0 rad when no external walker is active
        walker_active = (now - state["last_ext"]) < HOLD_TIMEOUT
        if not walker_active:
            zero_msg = Double()
            zero_msg.data = 0.0
            for mp in motor_pubs.values():
                mp.publish(zero_msg)

        pos = {j.name: j.axis1.position for j in msg.joint}
        for l in LOOPS:
            if l["motor_p"] not in pos or l["motor_c"] not in pos:
                continue
            thA = pos[l["motor_p"]]
            thE = pos[l["motor_c"]]
            q = solve_loop(l, thA, thE)
            if q is None:                       # out of reach: hold last command
                if l["name"] not in state["warned"]:
                    print(f"[warn] {l['name']}: servo angles unreachable, holding last elbow command")
                    state["warned"].add(l["name"])
                continue
            state["warned"].discard(l["name"])
            for j, v in ((l["elbow_p"], q[0]), (l["elbow_c"], q[1])):
                m = Double(); m.data = v
                pubs[j].publish(m)
        # finished updating joints

    topic = f"{args.ns}/joint_states"
    if not node.subscribe(Model, topic, on_state):
        sys.exit(f"Could not subscribe to {topic}")
    print(f"five_bar_ik running: {len(LOOPS)} loops, listening on {topic}, <= {args.rate:.0f} Hz. Ctrl-C to stop.")
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass

if __name__ == "__main__":
    main()
