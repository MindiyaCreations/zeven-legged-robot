#pragma once
// =============================================================================
//  kinematics.h  -  Stable Gait Kinematics for EN2533 Zeven Quadruped
//
//  Ported directly from "Walking Robot Lowrie" (VN ROBOT INC 2023, GPLv3)
//  and main.cpp reference walking sketch.
//
//  Geometry: ARM_UPPER = 70 mm, ARM_LOWER = 112 mm, HALF_MOTOR_DIST = 12 mm
//  Foot coords: x = forward (+), z = lifted (+)
//
//  Two gaits:
//    TROT  (0) - diagonal pairs (FL+RR, FR+RL), faster
//    CREEP (1) - one leg at a time (FL->RR->FR->RL), CoM sway shift, very stable
// =============================================================================
#include <Arduino.h>
#include <cmath>
#include "config.h"

// -----------------------------------------------------------------------------
//  Types and Data Structures
// -----------------------------------------------------------------------------

// Absolute joint angles in degrees (0..180, 90 = neutral mid position)
struct JointTargets {
    float angle[8] = {90.0f, 90.0f, 90.0f, 90.0f, 90.0f, 90.0f, 90.0f, 90.0f};
};

// Per-leg debug info (for WebSocket telemetry)
struct LegInfo {
    float x_mm   = 0;   // foot x in mm (fwd +)
    float y_mm   = 0;   // foot z in mm (up  +), stored here as y for compat
    bool  stance = false;
    float d1_deg = 0;   // servo 1 angle delta from 90 (deg)
    float d2_deg = 0;   // servo 2 angle delta from 90 (deg)
};

// Joystick input
struct JoyInput {
    float vx     = 0.0f;   // -1..+1  forward/backward
    float vz     = 0.0f;   // -1..+1  turn left/right
    bool  active = false;
};

enum class Action { STOP, WALK_FWD, WALK_BWD, TURN_LEFT, TURN_RIGHT, JOY };

// -----------------------------------------------------------------------------
//  Hardware Channels & Robot Geometry
// -----------------------------------------------------------------------------
enum Channel {
    CH_FL1 = 0, CH_FL2 = 1,
    CH_RL1 = 2, CH_RL2 = 3,
    CH_FR1 = 4, CH_FR2 = 5,
    CH_RR1 = 6, CH_RR2 = 7,
};

struct LegDef {
    bool        left;
    uint8_t     ch1;
    uint8_t     ch2;
    const char* name;
};

// Order: FL, FR, RL, RR (matches gait offsets)
constexpr LegDef LEGS[4] = {
    {true,  CH_FL1, CH_FL2, "FL"},
    {false, CH_FR1, CH_FR2, "FR"},
    {true,  CH_RL1, CH_RL2, "RL"},
    {false, CH_RR1, CH_RR2, "RR"}
};

constexpr float HIGHT_LOW        = 80.0f;  // mm, start-up ramp only
constexpr float MOTOR_ANGLE      = 0.0f;   // deg, motor centre position down from horizontal

constexpr float ARM_UPPER        = 70.0f;
constexpr float ARM_LOWER        = 112.0f;
constexpr float HALF_MOTOR_DIST  = 12.0f;

constexpr float STEP_LENGTH_START    = 75.0f;  // mm, foot travel per step
constexpr float STEP_LENGTH_MIN      = 50.0f;
constexpr float STEP_LENGTH_MAX      = 150.0f;

constexpr float STEP_HEIGHT_START    = 25.0f;  // mm, foot lift height
constexpr float STEP_HEIGHT_MIN      = 10.0f;
constexpr float STEP_HEIGHT_MAX      = 45.0f;

constexpr float BODY_HEIGHT_START    = 100.0f; // mm, leg length standing
constexpr float BODY_HEIGHT_MIN      = 50.0f;
constexpr float BODY_HEIGHT_MAX      = 150.0f;
constexpr float BODY_HEIGHT_RATE     = 30.0f;  // mm per second

constexpr float BALANCE_START        = 8.0f;   // mm, bigger = more weight on front legs
constexpr float BALANCE_MIN          = -10.0f;
constexpr float BALANCE_MAX          = 30.0f;

constexpr float COM_SHIFT_START      = 15.0f;  // mm, creep CoM body sway
constexpr float COM_SHIFT_MIN        = 0.0f;
constexpr float COM_SHIFT_MAX        = 30.0f;
constexpr float SWAY_GAIN            = 2.0f;

constexpr uint32_t RAMP_MS           = 800;    // time to ramp step length / lift in or out

// -----------------------------------------------------------------------------
//  Gaits
// -----------------------------------------------------------------------------
enum GaitType { GAIT_TROT = 0, GAIT_CREEP = 1 };
using Gait = GaitType;

struct GaitDef {
    const char* name;
    float       swing;
    float       offset[4];
    uint16_t    cycleStart;
    uint16_t    cycleMin;
    uint16_t    cycleMax;
    uint16_t    cycleStep;
    bool        comShift;
};

constexpr GaitDef GAITS[2] = {
    // trot : diagonal pairs FL+RR and FR+RL together. Faster
    {"trot",  0.30f, {0.0f, 0.5f, 0.5f, 0.0f},   1000,  600, 2000,  50, false},
    // creep: one leg at a time, order FL -> RR -> FR -> RL. Very stable
    {"creep", 0.20f, {0.0f, 0.5f, 0.25f, 0.75f}, 2000, 1200, 4000, 100, true}
};

// -----------------------------------------------------------------------------
//  Math Helpers
// -----------------------------------------------------------------------------
static inline float clampf_k(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline float smoothStep_k(float v) {
    return v * v * (3.0f - 2.0f * v);
}

static inline float rampTo_k(float value, float target, float amount) {
    if (value < target) return fminf(value + amount, target);
    if (value > target) return fmaxf(value - amount, target);
    return value;
}

// -----------------------------------------------------------------------------
//  Leg Kinematics (from "Walking Robot Lowrie", GPLv3)
// -----------------------------------------------------------------------------
static inline float calcMotorAngle(float H, float S, uint8_t motorNum) {
    if (motorNum == 1) {
        S = -S; // first motor is mirrored
    }
    S -= HALF_MOTOR_DIST;
    float L = sqrtf(H * H + S * S);
    if (L < 1.0f) L = 1.0f;

    // Continuous atan2 angle (eliminates acos numerical spikes & gradient jumps near S=0)
    float angleC = atan2f(S, H) * (180.0f / (float)M_PI);

    float cosB = (L * L + ARM_UPPER * ARM_UPPER - ARM_LOWER * ARM_LOWER) / (2.0f * L * ARM_UPPER);
    if (cosB > 1.0f)  cosB = 1.0f;
    if (cosB < -1.0f) cosB = -1.0f;
    float angleB = acosf(cosB) * (180.0f / (float)M_PI);

    return 90.0f - angleB - angleC;
}

static inline void calcLegAngles(const LegDef &leg, float x, float z,
                                 float bodyHeight, float balanceShift,
                                 float &outAngle1, float &outAngle2) {
    float height = bodyHeight - z;
    float shift  = -x + balanceShift;
    float a1 = calcMotorAngle(height, shift, 1);
    float a2 = calcMotorAngle(height, shift, 2);
    if (leg.left) {
        outAngle1 = 90.0f - MOTOR_ANGLE + a1;
        outAngle2 = 90.0f + MOTOR_ANGLE - a2;
    } else {
        outAngle1 = 90.0f + MOTOR_ANGLE - a1;
        outAngle2 = 90.0f - MOTOR_ANGLE + a2;
    }
}

// -----------------------------------------------------------------------------
//  Foot Path (Hermite cubic swing + constant-speed stance)
// -----------------------------------------------------------------------------
static inline void footPath(float p, float swing, float S, float lift, float &x, float &z) {
    const float s = swing;
    const float a = S * 0.5f;

    if (p < s) {
        // Swing: foot in the air, cubic Hermite curve
        float u  = p / s;
        float u2 = u * u;
        float u3 = u2 * u;
        float h00 =  2.0f * u3 - 3.0f * u2 + 1.0f;
        float h10 =         u3 - 2.0f * u2 + u;
        float h01 = -2.0f * u3 + 3.0f * u2;
        float h11 =         u3 -        u2;
        float m   = -S * s / (1.0f - s);
        x = h00 * (-a) + h10 * m + h01 * a + h11 * m;
        z = lift * 0.5f * (1.0f - cosf(2.0f * (float)M_PI * u));
    } else {
        // Stance: constant speed on the ground
        x = a - S * (p - s) / (1.0f - s);
        z = 0.0f;
    }
}

// =============================================================================
//  GaitController  -  Complete gait and motion manager
// =============================================================================
class GaitController {
public:
    uint8_t  gaitNow          = GAIT_CREEP;
    Action   action           = Action::STOP;

    float    phase            = 0.0f;
    float    strideScale      = 0.0f;
    float    liftScale        = 0.0f;
    float    strideTarget     = 0.0f;
    float    liftTarget       = 0.0f;
    float    steerTarget      = 0.0f;
    float    steer            = 0.0f;   // -1.0 left .. +1.0 right
    uint16_t cycleMs          = 2000;
    bool     poseSent         = false;

    // Movement tuning values
    float    stepLength       = STEP_LENGTH_START;
    float    stepHeight       = STEP_HEIGHT_START;
    float    bodyHeightNow    = BODY_HEIGHT_START;
    float    bodyHeightTarget = BODY_HEIGHT_START;
    float    balanceShift     = BALANCE_START;
    float    comShiftAmp      = COM_SHIFT_START;

    // Smooth angle state (eliminates discrete stepping and servo buzz)
    float    currentAngles[8]  = {90.0f, 90.0f, 90.0f, 90.0f, 90.0f, 90.0f, 90.0f, 90.0f};
    bool     anglesInitialized = false;

    // Compatibility fields
    float    stride           = STEP_LENGTH_START;
    float    strideTurnMin    = 50.0f;
    float    strideTurnMax    = 150.0f;
    float    groundHeight     = BODY_HEIGHT_START;
    GaitType gait             = GAIT_CREEP;

    GaitController() = default;

    void rebuildLeg() {
        bodyHeightNow    = groundHeight;
        bodyHeightTarget = groundHeight;
        poseSent = false;
    }

    void standPose(JointTargets &out) {
        for (uint8_t i = 0; i < 4; i++) {
            calcLegAngles(LEGS[i], 0.0f, 0.0f, bodyHeightNow, balanceShift,
                          out.angle[LEGS[i].ch1], out.angle[LEGS[i].ch2]);
            currentAngles[LEGS[i].ch1] = out.angle[LEGS[i].ch1];
            currentAngles[LEGS[i].ch2] = out.angle[LEGS[i].ch2];
        }
        anglesInitialized = true;
    }

    void computeFeet(float x[4], float z[4]) {
        const GaitDef &g = GAITS[gaitNow];

        float strideEff = (strideScale < 0.0f ? -1.0f : 1.0f) * smoothStep_k(fabsf(strideScale));
        float liftEff   = smoothStep_k(liftScale);

        // Differential steering using Min Stride & Max Stride:
        // steer > 0: turn right (left forward, right backward)
        // steer < 0: turn left  (left backward, right forward)
        float strL, strR;
        if (fabsf(strideEff) < 0.08f) {
            // Spot turn (turning in place)
            strL = clampf_k(steer, -1.0f, 1.0f) * stepLength;
            strR = clampf_k(-steer, -1.0f, 1.0f) * stepLength;
        } else {
            // Walking with differential turning
            float absSteer = fabsf(steer);
            float outerStride = stepLength + absSteer * (strideTurnMax - stepLength);
            float innerStride = stepLength - absSteer * (stepLength - strideTurnMin);

            if (steer > 0.0f) {
                strL = strideEff * outerStride;
                strR = strideEff * innerStride;
            } else if (steer < 0.0f) {
                strL = strideEff * innerStride;
                strR = strideEff * outerStride;
            } else {
                strL = strideEff * stepLength;
                strR = strideEff * stepLength;
            }
        }

        // Smooth CoM sway (creep only): cubic soft-saturation eliminates jerky clamping corners
        float sway = 0.0f;
        if (g.comShift) {
            float c = cosf(4.0f * (float)M_PI * (phase - 0.5f * g.swing));
            // Cubic soft saturation: smooth S-curve without hard corner clamping
            float smoothCos = c * (1.5f - 0.5f * c * c);
            sway = -comShiftAmp * liftEff * smoothCos;
        }

        for (uint8_t i = 0; i < 4; i++) {
            float p = phase + g.offset[i];
            if (p >= 1.0f) p -= 1.0f;
            float S = LEGS[i].left ? strL : strR;
            footPath(p, g.swing, S, stepHeight * liftEff, x[i], z[i]);
            x[i] -= sway;
        }
    }

    void update(unsigned long dtMs, JointTargets &out, LegInfo legOut[4] = nullptr) {
        // Sync gait enum
        gaitNow = (uint8_t)gait;

        // Ramp amplitudes and body height
        float rampStep = (float)dtMs / (float)RAMP_MS;
        strideScale = rampTo_k(strideScale, strideTarget, rampStep);
        liftScale   = rampTo_k(liftScale,   liftTarget,   rampStep);
        steer       = rampTo_k(steer,       steerTarget,  rampStep);
        bodyHeightNow = rampTo_k(bodyHeightNow, bodyHeightTarget, BODY_HEIGHT_RATE * (float)dtMs / 1000.0f);

        bool atRest = (liftTarget == 0.0f) && (liftScale == 0.0f) && (strideScale == 0.0f) && (fabsf(steer) < 0.05f);
        if (atRest || action == Action::STOP) {
            if (!poseSent || bodyHeightNow != bodyHeightTarget) {
                standPose(out);
                if (bodyHeightNow == bodyHeightTarget) {
                    poseSent = true;
                }
            }
            if (legOut) {
                for (int i = 0; i < 4; i++) {
                    legOut[i] = {0.0f, 0.0f, true, out.angle[LEGS[i].ch1] - 90.0f, out.angle[LEGS[i].ch2] - 90.0f};
                }
            }
            return;
        }
        poseSent = false;

        // Advance gait phase with micro-step clamping (prevents sudden jumps if loop lags)
        float dPhase = (float)dtMs / (float)cycleMs;
        constexpr float MAX_DPHASE = 0.005f; // Max 0.5% phase jump per tick
        if (dPhase > MAX_DPHASE) dPhase = MAX_DPHASE;
        phase += dPhase;
        if (phase >= 1.0f) phase -= 1.0f;

        float x[4], z[4];
        computeFeet(x, z);

        // Maximum servo speed: 250 deg/sec = 0.25 deg/ms
        float maxStep = 0.25f * (float)dtMs;
        float alpha   = clampf_k((float)dtMs / 20.0f, 0.15f, 1.0f);

        for (uint8_t i = 0; i < 4; i++) {
            float raw1, raw2;
            calcLegAngles(LEGS[i], x[i], z[i], bodyHeightNow, balanceShift, raw1, raw2);

            uint8_t ch1 = LEGS[i].ch1;
            uint8_t ch2 = LEGS[i].ch2;

            if (!anglesInitialized) {
                currentAngles[ch1] = raw1;
                currentAngles[ch2] = raw2;
            } else {
                // Slew-rate limiter & exponential smoothing filter for channel 1
                float delta1 = clampf_k(raw1 - currentAngles[ch1], -maxStep, maxStep);
                currentAngles[ch1] += delta1 * alpha;

                // Slew-rate limiter & exponential smoothing filter for channel 2
                float delta2 = clampf_k(raw2 - currentAngles[ch2], -maxStep, maxStep);
                currentAngles[ch2] += delta2 * alpha;
            }

            out.angle[ch1] = currentAngles[ch1];
            out.angle[ch2] = currentAngles[ch2];

            if (legOut) {
                legOut[i] = {x[i], z[i], (z[i] == 0.0f), out.angle[ch1] - 90.0f, out.angle[ch2] - 90.0f};
            }
        }
        anglesInitialized = true;
    }

    // Overload for legacy callers: compute(dtMs, out, legOut)
    void compute(float dtMs, JointTargets &out, LegInfo legOut[4]) {
        update((unsigned long)(dtMs + 0.5f), out, legOut);
    }

    // High-level movement controls
    void walkForward() {
        strideTarget = 1.0f; liftTarget = 1.0f; steerTarget = 0.0f;
        action = Action::WALK_FWD;
        poseSent = false;
    }

    void walkBackward() {
        strideTarget = -1.0f; liftTarget = 1.0f; steerTarget = 0.0f;
        action = Action::WALK_BWD;
        poseSent = false;
    }

    void idle() {
        strideTarget = 0.0f; liftTarget = 1.0f; steerTarget = 0.0f;
        poseSent = false;
    }

    void stop() {
        strideTarget = 0.0f; liftTarget = 0.0f; steerTarget = 0.0f;
        action = Action::STOP;
    }

    void turnLeft() {
        strideTarget = 0.0f; liftTarget = 1.0f; steerTarget = -1.0f;
        action = Action::TURN_LEFT;
        poseSent = false;
    }

    void turnRight() {
        strideTarget = 0.0f; liftTarget = 1.0f; steerTarget = 1.0f;
        action = Action::TURN_RIGHT;
        poseSent = false;
    }

    void handleJoy(float vx, float vz) {
        if (fabsf(vx) < 0.12f && fabsf(vz) < 0.12f) {
            stop();
            return;
        }
        liftTarget   = 1.0f;
        strideTarget = clampf_k(vx, -1.0f, 1.0f);
        steerTarget  = clampf_k(vz, -1.0f, 1.0f);
        action = Action::JOY;
        poseSent = false;
    }

    void setGait(uint8_t newGait) {
        if (newGait > 1) return;
        gaitNow = newGait;
        gait = (GaitType)newGait;
        cycleMs = GAITS[gaitNow].cycleStart;
        phase = 0.0f;
        poseSent = false;
    }

    void tune(float &val, float delta, float lo, float hi) {
        val = clampf_k(val + delta, lo, hi);
        poseSent = false;
    }

    void printStatus() const {
        Serial.print(GAITS[gaitNow].name);
        Serial.print(F(" | stride "));
        Serial.print(strideTarget > 0 ? "forward" : (strideTarget < 0 ? "backward" : "none"));
        Serial.print(F(" | lift "));
        Serial.print(liftTarget > 0 ? "on" : "off");
        Serial.print(F(" | steer "));
        Serial.print(steer);
        Serial.print(F(" | cycle "));
        Serial.print(cycleMs);
        Serial.println(F(" ms"));
        Serial.print(F("  step "));
        Serial.print(stepLength);
        Serial.print(F(" mm | lift "));
        Serial.print(stepHeight);
        Serial.print(F(" mm | body "));
        Serial.print(bodyHeightTarget);
        Serial.print(F(" mm | balance "));
        Serial.print(balanceShift);
        Serial.print(F(" mm | CoM shift "));
        Serial.print(comShiftAmp);
        Serial.println(F(" mm"));
    }

    void printHelp() const {
        Serial.println(F("w/b walk fwd/back, i idle, s stand, a/d steer, +/- speed"));
        Serial.println(F("t trot, c creep (press s first)"));
        Serial.println(F("l/k step length, u/j lift height, h/g body height"));
        Serial.println(F("e/q weight front/rear, m/n CoM shift (creep), p status"));
    }

    void handleSerial() {
        while (Serial.available()) {
            char ch = Serial.read();
            const GaitDef &g = GAITS[gaitNow];
            switch (ch) {
                case 'w': case 'W': walkForward(); printStatus(); break;
                case 'b': case 'B': walkBackward(); printStatus(); break;
                case 'i': case 'I': idle(); printStatus(); break;
                case 's': case 'S': stop(); printStatus(); break;
                case 'a': case 'A': steer = fmaxf(steer - 0.25f, -1.0f); printStatus(); break;
                case 'd': case 'D': steer = fminf(steer + 0.25f,  1.0f); printStatus(); break;
                case '+': case '=':
                    cycleMs = (cycleMs >= g.cycleMin + g.cycleStep) ? cycleMs - g.cycleStep : g.cycleMin;
                    printStatus(); break;
                case '-': case '_':
                    cycleMs = (cycleMs + g.cycleStep <= g.cycleMax) ? cycleMs + g.cycleStep : g.cycleMax;
                    printStatus(); break;
                case 't': case 'T': setGait(GAIT_TROT); printStatus(); break;
                case 'c': case 'C': setGait(GAIT_CREEP); printStatus(); break;
                case 'l': case 'L': tune(stepLength,       5.0f, STEP_LENGTH_MIN, STEP_LENGTH_MAX); printStatus(); break;
                case 'k': case 'K': tune(stepLength,      -5.0f, STEP_LENGTH_MIN, STEP_LENGTH_MAX); printStatus(); break;
                case 'u': case 'U': tune(stepHeight,       5.0f, STEP_HEIGHT_MIN, STEP_HEIGHT_MAX); printStatus(); break;
                case 'j': case 'J': tune(stepHeight,      -5.0f, STEP_HEIGHT_MIN, STEP_HEIGHT_MAX); printStatus(); break;
                case 'h': case 'H': tune(bodyHeightTarget, 5.0f, BODY_HEIGHT_MIN, BODY_HEIGHT_MAX); printStatus(); break;
                case 'g': case 'G': tune(bodyHeightTarget,-5.0f, BODY_HEIGHT_MIN, BODY_HEIGHT_MAX); printStatus(); break;
                case 'e': case 'E': tune(balanceShift,     2.0f, BALANCE_MIN, BALANCE_MAX); printStatus(); break;
                case 'q': case 'Q': tune(balanceShift,    -2.0f, BALANCE_MIN, BALANCE_MAX); printStatus(); break;
                case 'm': case 'M': tune(comShiftAmp,      2.0f, COM_SHIFT_MIN, COM_SHIFT_MAX); printStatus(); break;
                case 'n': case 'N': tune(comShiftAmp,     -2.0f, COM_SHIFT_MIN, COM_SHIFT_MAX); printStatus(); break;
                case 'p': case 'P': printStatus(); break;
                case '?':           printHelp(); break;
                default: break;
            }
        }
    }
};
