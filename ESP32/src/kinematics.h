#pragma once
// =============================================================================
//  kinematics.h  –  Five-Bar Linkage IK + Gait Controller
//  Port of five-bar-leg-simulator.html / walk_robot.py
// =============================================================================
#include <cmath>
#include <array>

// --------------------------------------------------------------------------
// Joint index constants  (matches SERVO_PIN order in config.h)
// --------------------------------------------------------------------------
// 0  left_front_1   FL Motor 1
// 1  left_front_2   FL Motor 2
// 2  left_back_1    RL Motor 1
// 3  left_back_2    RL Motor 2
// 4  right_front_1  FR Motor 1
// 5  right_front_2  FR Motor 2
// 6  right_back_1   RR Motor 1
// 7  right_back_2   RR Motor 2

// Per-joint angle target (radians)
struct JointTargets {
    float angle[8] = {0};   // delta from standing pose
};

// Per-leg debug info
struct LegInfo {
    float x_mm   = 0;
    float y_mm   = 0;
    bool  stance  = false;
    float d1_deg  = 0;
    float d2_deg  = 0;
};

// Joystick input
struct JoyInput {
    float vx    = 0.0f;   // -1..+1  forward/backward
    float vz    = 0.0f;   // -1..+1  turn left/right
    bool  active = false;
};


// =============================================================================
//  Five-bar parallel linkage IK (Elbow-Out, all dims in mm)
// =============================================================================
class FiveBarLeg {
public:
    float bx, l1, l2, ground;
    float stand_l = 0, stand_r = 0;

    FiveBarLeg(float bx=12.2f, float l1=44.62f, float l2=64.0f, float gnd=54.4f)
        : bx(bx), l1(l1), l2(l2), ground(gnd)
    {
        // Compute standing reference angles
        auto [tl, tr] = thetas(0.0f, -gnd);
        stand_l = tl;
        stand_r = tr;
    }

    /**
     * Returns (delta_l, delta_r) in radians relative to the standing pose.
     * cx, cy : foot target position in mm (motor midpoint = origin, y down -)
     */
    std::pair<float,float> jointDeltas(float cx, float cy) const {
        auto [tl, tr] = thetas(cx, cy);
        return {tl - stand_l, tr - stand_r};
    }

private:
    float solve2R(float px, float py, float cx, float cy, float sign) const {
        float dx = cx - px, dy = cy - py;
        float d  = sqrtf(dx*dx + dy*dy);
        if (d < 1e-6f || d > l1+l2 || d < fabsf(l1-l2)) {
            // IK unreachable: return the standing reference angle so
            // jointDeltas produces 0 delta (no sudden jump).
            return (sign < 0) ? stand_l : stand_r;
        }
        float a         = atan2f(dy, dx);
        float cos_alpha = (l1*l1 + d*d - l2*l2) / (2*l1*d);
        cos_alpha       = fmaxf(-1.0f, fminf(1.0f, cos_alpha));
        return a + sign * acosf(cos_alpha);
    }

    std::pair<float,float> thetas(float cx, float cy) const {
        float tl = solve2R(-bx/2, 0, cx, cy, -1);
        float tr = solve2R(+bx/2, 0, cx, cy, +1);
        return {tl, tr};
    }
};


// =============================================================================
//  Foot trajectory
// =============================================================================
struct FootPose { float x, y; bool stance; };

inline FootPose footTrajectory(float phase, float stride, float lift, float base_cy) {
    float p = fmodf(phase, 1.0f);
    if (p < 0) p += 1.0f;
    if (p < 0.5f) {
        float t = p / 0.5f;
        return { -stride/2 + t*stride, base_cy, true };
    }
    float t = (p - 0.5f) / 0.5f;
    return { stride/2 - t*stride,
             base_cy + lift * sinf(M_PI * t),
             false };
}


// =============================================================================
//  Gait Controller
// =============================================================================
enum class Gait { TROT, PACE, WALK };
enum class Action { STOP, WALK_FWD, WALK_BWD, TURN_LEFT, TURN_RIGHT, JOY };

// Leg → (joint_idx_1, joint_idx_2) in SERVO_PIN array
//   FL=0,1   RL=2,3   FR=4,5   RR=6,7
struct LegMap { const char* name; int j1, j2; float offset[3]; };
// offsets: [TROT, PACE, WALK]
static const LegMap LEG_MAP[4] = {
    {"FL", 0, 1, {0.0f,  0.0f, 0.0f }},
    {"RL", 2, 3, {0.5f,  0.0f, 0.75f}},
    {"FR", 4, 5, {0.5f,  0.5f, 0.5f }},
    {"RR", 6, 7, {0.0f,  0.5f, 0.25f}},
};


class GaitController {
public:
    // Tunable params (updated live via web)
    float stride       = 60.0f;
    float lift         = 20.0f;
    float groundHeight = 54.4f;
    float strideTurnMin= 10.0f;
    float strideTurnMax= 100.0f;
    Gait  gait         = Gait::TROT;
    Action action      = Action::STOP;

    GaitController() {
        leg = FiveBarLeg(12.2f, 44.62f, 64.0f, groundHeight);
    }

    void rebuildLeg() {
        leg = FiveBarLeg(12.2f, 44.62f, 64.0f, groundHeight);
    }

    /**
     * Compute joint targets for gait phase t (0..1 cycle count).
     * strdL / strdR: per-side stride in mm (allows PID differential scaling).
     *   Defaults to strideTurnMax if not provided (backward-compatible).
     * FRONT/BACK: moves with given stride.
     * TURN LEFT/RIGHT: spot turning (one side forward, other backward).
     */
    void compute(float t, JointTargets& out, LegInfo legOut[4],
                 const JoyInput& joy = {},
                 float strdL = -1.0f, float strdR = -1.0f) const
    {
        float base_cy = -groundHeight;
        float dirL = +1.0f, dirR = +1.0f;
        // Use provided per-side strides, or fall back to strideTurnMax
        float effStrdL = (strdL > 0.0f) ? strdL : strideTurnMax;
        float effStrdR = (strdR > 0.0f) ? strdR : strideTurnMax;

        if (action == Action::STOP) {
            for (int i = 0; i < 8; i++) out.angle[i] = 0.0f;
            return;
        }

        // FRONT: All legs move forward with max stride
        if (action == Action::WALK_FWD) {
            dirL = +1.0f;
            dirR = +1.0f;
        }
        // BACK: All legs move backward with max stride
        else if (action == Action::WALK_BWD) {
            dirL = -1.0f;
            dirR = -1.0f;
        }
        // TURN LEFT: One leg forward (right side) and the other leg back (left side)
        else if (action == Action::TURN_LEFT) {
            dirL = -1.0f; // Left legs move backward
            dirR = +1.0f; // Right legs move forward
        }
        // TURN RIGHT: One leg forward (left side) and the other leg back (right side)
        else if (action == Action::TURN_RIGHT) {
            dirL = +1.0f; // Left legs move forward
            dirR = -1.0f; // Right legs move backward
        }
        else if (action == Action::JOY) {
            if (joy.vz > 0.3f) {
                // RIGHT button/key: Left forward, Right back
                dirL = +1.0f;
                dirR = -1.0f;
            } else if (joy.vz < -0.3f) {
                // LEFT button/key: Left back, Right forward
                dirL = -1.0f;
                dirR = +1.0f;
            } else if (joy.vx > 0.3f) {
                // FRONT: Both forward
                dirL = +1.0f;
                dirR = +1.0f;
            } else if (joy.vx < -0.3f) {
                // BACK: Both back
                dirL = -1.0f;
                dirR = -1.0f;
            } else {
                for (int i = 0; i < 8; i++) out.angle[i] = 0.0f;
                return;
            }
        }

        for (int li = 0; li < 4; li++) {
            const LegMap& lm = LEG_MAP[li];
            float off = gaitOffset(lm);
            bool isLeft = (li == 0 || li == 1); // FL=0, RL=1 are Left; FR=2, RR=3 are Right
            float legDir  = isLeft ? dirL : dirR;
            float legStrd = isLeft ? effStrdL : effStrdR;

            FootPose fp = footTrajectory(t + off, legStrd, lift, base_cy);
            float fx = fp.x * legDir;
            float fy = fp.y;

            auto [d1, d2] = leg.jointDeltas(fx, fy);

            out.angle[lm.j1] = d1;
            out.angle[lm.j2] = d2;

            legOut[li] = {fx, fy, fp.stance,
                          static_cast<float>(d1 * 180.0f / M_PI),
                          static_cast<float>(d2 * 180.0f / M_PI)};
        }
    }

private:
    FiveBarLeg leg;

    float gaitOffset(const LegMap& lm) const {
        int g = (int)gait;   // 0=TROT, 1=PACE, 2=WALK
        return lm.offset[g];
    }
};
