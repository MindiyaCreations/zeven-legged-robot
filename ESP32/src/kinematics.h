#pragma once
// =============================================================================
//  kinematics.h  -  Stable Gait Kinematics for EN2533 Zeven Quadruped
//
//  Ported from "Walking Robot Lowrie" (VN ROBOT INC 2023, GPLv3)
//  and synced with the main.cpp reference walking sketch (creep / trot gait,
//  pivot turn on the spot, ball grab mechanism).
//
//  Geometry: ARM_UPPER = 70 mm, ARM_LOWER = 112 mm, HALF_MOTOR_DIST = 12 mm
//  Foot coords: x = forward (+), z = lifted (+)
//
//  Two gaits:
//    TROT  (0) - diagonal pairs (FL+RR, FR+RL), faster
//    CREEP (1) - one leg at a time (FL->RR->FR->RL), CoM sway shift, very
//    stable
//
//  Pivot turn: left legs forward / right legs backward (turn right) or reverse.
//
//  Ball grab (servo on channel 8, rests at 90 deg):
//    grab    : body lowers while the servo sweeps slowly 90 -> grabAngle,
//              small forward walk (GRAB_WALK_MM), wait,
//              body goes up while the servo sweeps slowly back to 90.
//    release : servo -> releaseAngle, wait, servo -> 90.
//  Both only start while the robot stands still. The sequences are non-blocking
//  and run inside GaitController::update().
//
//  JointTargets.angle[0..7] = leg servos, angle[8] = grab servo.
// =============================================================================
#include "config.h"
#include <Arduino.h>
#include <cmath>
#include <string.h>

// -----------------------------------------------------------------------------
//  Types and Data Structures
// -----------------------------------------------------------------------------

#define NUM_SERVOS 9

// Absolute joint angles in degrees (0..180, 90 = neutral mid position)
struct JointTargets {
  float angle[NUM_SERVOS] = {90.0f, 90.0f, 90.0f, 90.0f, 90.0f,
                             90.0f, 90.0f, 90.0f, 90.0f};
};

// Per-leg debug info (for WebSocket telemetry)
struct LegInfo {
  float x_mm = 0; // foot x in mm (fwd +)
  float y_mm = 0; // foot z in mm (up  +), stored here as y for compat
  bool stance = false;
  float d1_deg = 0; // servo 1 angle delta from 90 (deg)
  float d2_deg = 0; // servo 2 angle delta from 90 (deg)

  LegInfo() = default;
  LegInfo(float x, float y, bool s, float d1, float d2)
      : x_mm(x), y_mm(y), stance(s), d1_deg(d1), d2_deg(d2) {}
};

// Joystick input
struct JoyInput {
  float vx = 0.0f; // -1..+1  forward/backward
  float vz = 0.0f; // -1..+1  turn left/right
  bool active = false;
};

enum class Action { STOP, WALK_FWD, WALK_BWD, TURN_LEFT, TURN_RIGHT, JOY };

// -----------------------------------------------------------------------------
//  Hardware Channels & Robot Geometry
// -----------------------------------------------------------------------------
enum Channel {
  CH_FL1 = 0,
  CH_FL2 = 1,
  CH_RL1 = 2,
  CH_RL2 = 3,
  CH_FR1 = 4,
  CH_FR2 = 5,
  CH_RR1 = 6,
  CH_RR2 = 7,
  CH_GRAB = 8
};

struct LegDef {
  bool left;
  uint8_t ch1;
  uint8_t ch2;
  const char *name;
};

// Order: FL, FR, RL, RR (matches gait offsets)
constexpr LegDef LEGS[4] = {{true, CH_FL1, CH_FL2, "FL"},
                            {false, CH_FR1, CH_FR2, "FR"},
                            {true, CH_RL1, CH_RL2, "RL"},
                            {false, CH_RR1, CH_RR2, "RR"}};

constexpr float HIGHT_LOW = 80.0f; // mm, start-up ramp only
constexpr float MOTOR_ANGLE =
    0.0f; // deg, motor centre position down from horizontal

constexpr float ARM_UPPER = 70.0f;
constexpr float ARM_LOWER = 112.0f;
constexpr float HALF_MOTOR_DIST = 12.0f;

// ---- Movement range (start values, changeable at runtime, always clamped)
// ----
constexpr float STEP_LENGTH_START = 50.0f; // mm, foot travel per step
constexpr float STEP_LENGTH_MIN = 10.0f;
constexpr float STEP_LENGTH_MAX = 80.0f;

constexpr float STEP_HEIGHT_START = 25.0f; // mm, foot lift height
constexpr float STEP_HEIGHT_MIN = 10.0f;
constexpr float STEP_HEIGHT_MAX = 45.0f;

constexpr float BODY_HEIGHT_START =
    120.0f; // mm, leg length standing. Lower = more stable
constexpr float BODY_HEIGHT_MIN = 100.0f;
constexpr float BODY_HEIGHT_MAX = 140.0f;
constexpr float BODY_HEIGHT_RATE = 30.0f; // mm per second

constexpr float BALANCE_START = 8.0f; // mm, bigger = more weight on front legs
constexpr float BALANCE_MIN = -10.0f;
constexpr float BALANCE_MAX = 30.0f;

constexpr float COM_SHIFT_START = 15.0f; // mm, creep CoM body sway
constexpr float COM_SHIFT_MIN = 0.0f;
constexpr float COM_SHIFT_MAX = 30.0f;
constexpr float SWAY_GAIN = 2.0f; // creep: reach full sway sooner

constexpr float TURN_STEP_FACTOR =
    0.6f; // pivot turn uses this fraction of the step length

constexpr uint32_t RAMP_MS =
    500; // time to ramp step length / lift in or out (soft-start prevents current surges)

// ---- Ball grab mechanism ----
constexpr float GRAB_HOME_ANGLE = 75.0f; // deg, rest position of the grab servo
constexpr float GRAB_ANGLE_START = 20.0f; // deg, servo angle while grabbing
constexpr float RELEASE_ANGLE_START =
    140.0f;                             // deg, servo angle while releasing
constexpr float GRAB_ANGLE_STEP = 5.0f; // deg per key press
constexpr float GRAB_ANGLE_MIN = 0.0f;
constexpr float GRAB_ANGLE_MAX = 180.0f;
constexpr float GRAB_BODY_DROP =
    35.0f; // mm, body lowered by this while grabbing
constexpr uint32_t GRAB_WAIT_MS = 2000; // ms, wait while grabbing / releasing
constexpr float GRAB_SWEEP_DPS = 30.0f; // deg per second, slow grab servo sweep
constexpr float GRAB_WALK_MM =
    5.0f; // mm, small forward walk while the body is low
constexpr float GRAB_WALK_STEP_MM =
    10.0f; // mm, step length for this small walk
constexpr float GRAB_WALK_LIFT_MM = 10.0f; // mm, foot lift for this small walk

// -----------------------------------------------------------------------------
//  Gaits
// -----------------------------------------------------------------------------
enum GaitType { GAIT_TROT = 0, GAIT_CREEP = 1 };
using Gait = GaitType;

struct GaitDef {
  const char *name;
  float swing;
  float offset[4];
  uint16_t cycleStart;
  uint16_t cycleMin;
  uint16_t cycleMax;
  uint16_t cycleStep;
  bool comShift;
};

constexpr GaitDef GAITS[2] = {
    // trot : diagonal pairs FL+RR and FR+RL together. Blazing fast (down to
    // 300ms cycle = theoretical max)
    {"trot", 0.30f, {0.0f, 0.5f, 0.5f, 0.0f}, 800, 300, 2000, 50, false},
    // creep: one leg at a time, order FL -> RR -> FR -> RL. Stable
    {"creep", 0.20f, {0.0f, 0.5f, 0.25f, 0.75f}, 1600, 600, 4000, 100, true}};

enum GrabState {
  GRAB_IDLE = 0,
  GRAB_LOWER,
  GRAB_WALK,
  GRAB_WALK_STOP,
  GRAB_HOLD,
  GRAB_RAISE,
  RELEASE_WAIT
};

// -----------------------------------------------------------------------------
//  Math Helpers
// -----------------------------------------------------------------------------
static inline float clampf_k(float v, float lo, float hi) {
  if (v < lo)
    return lo;
  if (v > hi)
    return hi;
  return v;
}

static inline float smoothStep_k(float v) { return v * v * (3.0f - 2.0f * v); }

static inline float rampTo_k(float value, float target, float amount) {
  if (value < target)
    return fminf(value + amount, target);
  if (value > target)
    return fmaxf(value - amount, target);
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
  if (L < 1.0f)
    L = 1.0f;

  float cosC = H / L;
  if (cosC > 1.0f)
    cosC = 1.0f;
  if (cosC < -1.0f)
    cosC = -1.0f;
  float angleC = acosf(cosC) * (180.0f / (float)M_PI);
  if (S < 0.0f)
    angleC = -angleC;

  float cosB = (L * L + ARM_UPPER * ARM_UPPER - ARM_LOWER * ARM_LOWER) /
               (2.0f * L * ARM_UPPER);
  if (cosB > 1.0f)
    cosB = 1.0f;
  if (cosB < -1.0f)
    cosB = -1.0f;
  float angleB = acosf(cosB) * (180.0f / (float)M_PI);

  return 90.0f - angleB - angleC;
}

// Left and right legs are mirrored (same mapping as main.cpp setLegFoot)
static inline void calcLegAngles(const LegDef &leg, float x, float z,
                                 float bodyHeight, float balanceShift,
                                 float &outAngle1, float &outAngle2) {
  float height = bodyHeight - z;
  float shift = -x + balanceShift;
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
static inline void footPath(float p, float swing, float S, float lift, float &x,
                            float &z) {
  const float s = swing;
  const float a = S * 0.5f;

  if (p < s) {
    // Swing: foot in the air, cubic Hermite curve
    float u = p / s;
    float u2 = u * u;
    float u3 = u2 * u;
    float h00 = 2.0f * u3 - 3.0f * u2 + 1.0f;
    float h10 = u3 - 2.0f * u2 + u;
    float h01 = -2.0f * u3 + 3.0f * u2;
    float h11 = u3 - u2;
    float m = -S * s / (1.0f - s);
    x = h00 * (-a) + h10 * m + h01 * a + h11 * m;
    z = lift * 0.5f * (1.0f - cosf(2.0f * (float)M_PI * u));
  } else {
    // Stance: constant speed on the ground
    x = a - S * (p - s) / (1.0f - s);
    z = 0.0f;
  }
}

// =============================================================================
//  GaitController  -  Complete gait, turn and ball grab manager
// =============================================================================
class GaitController {
public:
  uint8_t gaitNow = GAIT_CREEP;
  Action action = Action::STOP;

  float phase = 0.0f;
  float strideScale = 0.0f; // -1 (backward) .. 1 (forward)
  float liftScale = 0.0f;   // 0 .. 1
  float turnScale = 0.0f;   // -1 (left) .. 1 (right), turn on the spot
  float strideTarget = 0.0f;
  float liftTarget = 0.0f;
  float turnTarget = 0.0f;
  float steerTarget = 0.0f;
  float steer = 0.0f; // -1.0 left .. +1.0 right
  uint16_t cycleMs = 2000;
  bool poseSent = false;

  // Movement tuning values
  float stepLength = STEP_LENGTH_START;
  float stepHeight = STEP_HEIGHT_START;
  float bodyHeightNow = BODY_HEIGHT_START;
  float bodyHeightTarget = BODY_HEIGHT_START;
  float balanceShift = BALANCE_START;
  float comShiftAmp = COM_SHIFT_START;

  // Ball grab state
  GrabState grabState = GRAB_IDLE;
  unsigned long grabTimerMs = 0;
  float grabDrop = 0.0f; // mm, body lowered by this amount (grab only)
  bool grabWalking = false;
  float grabWalkedMm = 0.0f;
  float grabServoNow = GRAB_HOME_ANGLE;
  float grabServoTarget = GRAB_HOME_ANGLE;
  float grabAngle = GRAB_ANGLE_START;
  float releaseAngle = RELEASE_ANGLE_START;

  // Smooth angle state (eliminates discrete stepping and servo buzz)
  float currentAngles[8] = {90.0f, 90.0f, 90.0f, 90.0f,
                            90.0f, 90.0f, 90.0f, 90.0f};
  bool anglesInitialized = false;

  // Compatibility fields
  float stride = STEP_LENGTH_START;
  float strideTurnMin = 50.0f;
  float strideTurnMax = 150.0f;
  float groundHeight = BODY_HEIGHT_START;
  GaitType gait = GAIT_CREEP;

  GaitController() = default;

  // ---- state helpers ----
  bool robotAtRest() const {
    return (liftTarget == 0.0f) && (liftScale == 0.0f) &&
           (strideScale == 0.0f) && (turnTarget == 0.0f) && (turnScale == 0.0f);
  }

  float bodyHeightGoal() const { return bodyHeightTarget - grabDrop; }
  bool grabBusy() const { return grabState != GRAB_IDLE; }

  // step length / lift actually used (tiny values during the grab walk)
  float effStepLength() const {
    return grabWalking ? GRAB_WALK_STEP_MM : stepLength;
  }
  float effStepHeight() const {
    return grabWalking ? GRAB_WALK_LIFT_MM : stepHeight;
  }

  void setGroundDistance(float distance) {
    bodyHeightTarget = clampf_k(distance, BODY_HEIGHT_MIN, BODY_HEIGHT_MAX);
    groundHeight = bodyHeightTarget;
    poseSent = false;
  }

  float getGroundDistance() const { return bodyHeightTarget; }

  void setStepHeight(float height) {
    stepHeight = clampf_k(height, STEP_HEIGHT_MIN, STEP_HEIGHT_MAX);
  }

  float getStepHeight() const { return stepHeight; }

  void rebuildLeg() {
    bodyHeightNow = groundHeight;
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
    out.angle[CH_GRAB] = grabServoNow;
    anglesInitialized = true;
  }

  void computeFeet(float x[4], float z[4]) {
    const GaitDef &g = GAITS[gaitNow];

    float strideEff =
        (strideScale < 0.0f ? -1.0f : 1.0f) * smoothStep_k(fabsf(strideScale));
    float turnEff =
        (turnScale < 0.0f ? -1.0f : 1.0f) * smoothStep_k(fabsf(turnScale));
    float liftEff = smoothStep_k(liftScale);

    // steering: shorten the step on the side we turn towards
    float leftFactor = (steer < 0.0f) ? (1.0f + steer) : 1.0f;
    float rightFactor = (steer > 0.0f) ? (1.0f - steer) : 1.0f;

    // creep: sway the body so the centre of mass stays above the three feet on
    // the ground.
    //   front leg in the air -> body backward, rear leg in the air -> body
    //   forward.
    float sway = 0.0f;
    if (g.comShift) {
      sway = -comShiftAmp * liftEff *
             clampf_k(SWAY_GAIN *
                          cosf(4.0f * (float)M_PI * (phase - 0.5f * g.swing)),
                      -1.0f, 1.0f);
    }

    for (uint8_t i = 0; i < 4; i++) {
      float p = phase + g.offset[i];
      if (p >= 1.0f)
        p -= 1.0f;

      // walking part + pivot turn part
      //   turn right (turnEff > 0): left legs forward, right legs backward
      float walkS = strideEff * (LEGS[i].left ? leftFactor : rightFactor);
      float turnS = TURN_STEP_FACTOR * turnEff * (LEGS[i].left ? 1.0f : -1.0f);
      float S = effStepLength() * (walkS + turnS);

      footPath(p, g.swing, S, effStepHeight() * liftEff, x[i], z[i]);
      x[i] -= sway;
    }
  }

  // ---- ball grab / release ----
  void grabServoJump(float angle) { grabServoNow = grabServoTarget = angle; }

  bool grabArrived() const {
    return (fabsf(grabServoNow - grabServoTarget) < 0.5f) &&
           (fabsf(bodyHeightNow - bodyHeightGoal()) < 0.5f);
  }

  bool grabReady() const {
    if (grabBusy()) {
      Serial.println(F("grab sequence is already running"));
      return false;
    }
    if (!robotAtRest() || fabsf(bodyHeightNow - bodyHeightGoal()) > 1.0f) {
      Serial.println(
          F("press s and wait until the robot stands, then grab / release"));
      return false;
    }
    return true;
  }

  void startGrab() {
    if (!grabReady())
      return;
    grabServoJump(grabAngle);
    grabDrop = GRAB_BODY_DROP;
    poseSent = false;
    grabState = GRAB_LOWER;
    Serial.print(F("grabbing: body down, servo to "));
    Serial.print(grabAngle);
    Serial.println(F(" deg"));
  }

  void startRelease() {
    if (!grabReady())
      return;
    grabServoJump(releaseAngle);
    grabTimerMs = millis();
    grabState = RELEASE_WAIT;
    Serial.print(F("releasing: servo "));
    Serial.print(releaseAngle);
    Serial.println(F(" deg"));
  }

  // 's' during the grab: stop walking, arm back, body up
  void abortGrab() {
    if (grabState == GRAB_RAISE || grabState == RELEASE_WAIT ||
        grabState == GRAB_IDLE)
      return;
    strideTarget = 0.0f;
    turnTarget = 0.0f;
    liftTarget = 0.0f;
    grabWalking = false;
    grabDrop = 0.0f;
    grabServoTarget = GRAB_HOME_ANGLE;
    poseSent = false;
    grabState = GRAB_RAISE;
    Serial.println(F("grab aborted, arm back and body up"));
  }

  void grabUpdate() {
    switch (grabState) {
    case GRAB_IDLE:
      break;

    case GRAB_LOWER:
      if (grabArrived()) {
        grabWalking = true;
        grabWalkedMm = 0.0f;
        steer = steerTarget = 0.0f;
        strideTarget = 1.0f;
        turnTarget = 0.0f;
        liftTarget = 1.0f;
        grabState = GRAB_WALK;
        Serial.println(F("walking forward a little"));
      }
      break;

    case GRAB_WALK: {
      float rampOutMm =
          0.5f * GRAB_WALK_STEP_MM * (float)RAMP_MS / (float)cycleMs;
      float stopAtMm = GRAB_WALK_MM - rampOutMm;
      if (stopAtMm < 0.0f)
        stopAtMm = 0.0f;
      if (grabWalkedMm >= stopAtMm) {
        strideTarget = 0.0f;
        liftTarget = 0.0f;
        grabState = GRAB_WALK_STOP;
      }
      break;
    }

    case GRAB_WALK_STOP:
      if (robotAtRest() && grabArrived()) {
        grabWalking = false;
        grabTimerMs = millis();
        grabState = GRAB_HOLD;
      }
      break;

    case GRAB_HOLD:
      if (millis() - grabTimerMs >= GRAB_WAIT_MS) {
        grabDrop = 0.0f;
        poseSent = false;
        grabServoTarget = GRAB_HOME_ANGLE;
        grabState = GRAB_RAISE;
        Serial.println(F("getting up, servo sweeping back"));
      }
      break;

    case GRAB_RAISE:
      if (grabArrived()) {
        grabState = GRAB_IDLE;
        Serial.println(F("grab done"));
      }
      break;

    case RELEASE_WAIT:
      if (millis() - grabTimerMs >= GRAB_WAIT_MS) {
        grabServoJump(GRAB_HOME_ANGLE);
        grabState = GRAB_IDLE;
        Serial.println(F("release done"));
      }
      break;
    }
  }

  // slow sweep towards grabServoTarget
  void grabSweepUpdate(unsigned long dtMs) {
    if (grabServoNow == grabServoTarget)
      return;
    grabServoNow = rampTo_k(grabServoNow, grabServoTarget,
                            GRAB_SWEEP_DPS * (float)dtMs / 1000.0f);
  }

  // ---- main update ----
  void update(unsigned long dtMs, JointTargets &out,
              LegInfo legOut[4] = nullptr) {
    // Sync gait enum
    gaitNow = (uint8_t)gait;

    // Ball grab sequence (non-blocking)
    grabUpdate();
    grabSweepUpdate(dtMs);
    out.angle[CH_GRAB] = grabServoNow;

    // Ramp amplitudes and body height
    float rampStep = (float)dtMs / (float)RAMP_MS;
    strideScale = rampTo_k(strideScale, strideTarget, rampStep);
    turnScale = rampTo_k(turnScale, turnTarget, rampStep);
    liftScale = rampTo_k(liftScale, liftTarget, rampStep);
    steer = rampTo_k(steer, steerTarget, rampStep);
    bodyHeightNow = rampTo_k(bodyHeightNow, bodyHeightGoal(),
                             BODY_HEIGHT_RATE * (float)dtMs / 1000.0f);

    if (robotAtRest()) {
      if (!poseSent || bodyHeightNow != bodyHeightGoal()) {
        standPose(out);
        if (bodyHeightNow == bodyHeightGoal()) {
          poseSent = true;
        }
      }
      if (legOut) {
        for (int i = 0; i < 4; i++) {
          legOut[i] = {0.0f, 0.0f, true, out.angle[LEGS[i].ch1] - 90.0f,
                       out.angle[LEGS[i].ch2] - 90.0f};
        }
      }
      return;
    }
    poseSent = false;

    // Advance gait phase with safety clamping (allows theoretical max down to
    // 200ms cycle)
    float dPhase = (float)dtMs / (float)cycleMs;
    constexpr float MAX_DPHASE = 0.05f; // Max 5.0% phase jump per tick (allows
                                        // fast cycles down to 200ms)
    if (dPhase > MAX_DPHASE)
      dPhase = MAX_DPHASE;
    phase += dPhase;
    if (phase >= 1.0f)
      phase -= 1.0f;

    // distance travelled in the grab walk
    if (grabWalking) {
      float strideEff = (strideScale < 0.0f ? -1.0f : 1.0f) *
                        smoothStep_k(fabsf(strideScale));
      grabWalkedMm += GRAB_WALK_STEP_MM * strideEff * dPhase;
    }

    float x[4], z[4];
    computeFeet(x, z);

    // Servo tracking speed: 400 deg/sec = 0.40 deg/ms (smooth ramp avoids brownout surges)
    float maxStep = 0.40f * (float)dtMs;
    float alpha = clampf_k((float)dtMs / 20.0f, 0.4f, 1.0f);

    for (uint8_t i = 0; i < 4; i++) {
      float raw1, raw2;
      calcLegAngles(LEGS[i], x[i], z[i], bodyHeightNow, balanceShift, raw1,
                    raw2);

      uint8_t ch1 = LEGS[i].ch1;
      uint8_t ch2 = LEGS[i].ch2;

      if (!anglesInitialized) {
        currentAngles[ch1] = raw1;
        currentAngles[ch2] = raw2;
      } else {
        // Slew-rate limiter & exponential smoothing filter
        float delta1 = clampf_k(raw1 - currentAngles[ch1], -maxStep, maxStep);
        currentAngles[ch1] += delta1 * alpha;

        float delta2 = clampf_k(raw2 - currentAngles[ch2], -maxStep, maxStep);
        currentAngles[ch2] += delta2 * alpha;
      }

      out.angle[ch1] = currentAngles[ch1];
      out.angle[ch2] = currentAngles[ch2];

      if (legOut) {
        legOut[i] = {x[i], z[i], (z[i] == 0.0f), out.angle[ch1] - 90.0f,
                     out.angle[ch2] - 90.0f};
      }
    }
    anglesInitialized = true;
  }

  // Overload for legacy callers: compute(dtMs, out, legOut)
  void compute(float dtMs, JointTargets &out, LegInfo legOut[4]) {
    update((unsigned long)(dtMs + 0.5f), out, legOut);
  }

  // ---- High-level movement controls (ignored while the grab sequence runs)
  // ----
  bool blockedByGrab() const {
    if (grabBusy()) {
      Serial.println(F("grab sequence running, wait until it is done"));
      return true;
    }
    return false;
  }

  void walkForward() {
    if (blockedByGrab())
      return;
    strideTarget = 1.0f;
    turnTarget = 0.0f;
    liftTarget = 1.0f;
    steerTarget = 0.0f;
    steer = 0.0f;
    action = Action::WALK_FWD;
    poseSent = false;
  }

  void walkBackward() {
    if (blockedByGrab())
      return;
    strideTarget = -1.0f;
    turnTarget = 0.0f;
    liftTarget = 1.0f;
    steerTarget = 0.0f;
    steer = 0.0f;
    action = Action::WALK_BWD;
    poseSent = false;
  }

  void idle() {
    if (blockedByGrab())
      return;
    strideTarget = 0.0f;
    turnTarget = 0.0f;
    liftTarget = 1.0f;
    steerTarget = 0.0f;
    poseSent = false;
  }

  void stop() {
    if (grabBusy()) {
      abortGrab();
      return;
    }
    strideTarget = 0.0f;
    turnTarget = 0.0f;
    liftTarget = 0.0f;
    steerTarget = 0.0f;
    action = Action::STOP;
  }

  // pivot turn on the spot
  void turnLeft() {
    if (blockedByGrab())
      return;
    strideTarget = 0.0f;
    turnTarget = -1.0f;
    liftTarget = 1.0f;
    steerTarget = 0.0f;
    steer = 0.0f;
    action = Action::TURN_LEFT;
    poseSent = false;
  }

  void turnRight() {
    if (blockedByGrab())
      return;
    strideTarget = 0.0f;
    turnTarget = 1.0f;
    liftTarget = 1.0f;
    steerTarget = 0.0f;
    steer = 0.0f;
    action = Action::TURN_RIGHT;
    poseSent = false;
  }

  void handleJoy(float vx, float vz) {
    if (grabBusy())
      return;
    if (fabsf(vx) < 0.12f && fabsf(vz) < 0.12f) {
      stop();
      return;
    }
    liftTarget = 1.0f;
    if (fabsf(vx) < 0.12f) {
      // only sideways stick: pivot turn on the spot
      strideTarget = 0.0f;
      turnTarget = clampf_k(vz, -1.0f, 1.0f);
      steerTarget = 0.0f;
    } else {
      // walking with steering
      strideTarget = clampf_k(vx, -1.0f, 1.0f);
      turnTarget = 0.0f;
      steerTarget = clampf_k(vz, -1.0f, 1.0f);
    }
    action = Action::JOY;
    poseSent = false;
  }

  // gait change only while standing
  void setGait(uint8_t newGait) {
    if (newGait > 1)
      return;
    if (!robotAtRest()) {
      Serial.println(
          F("press s and wait until the robot stands, then change the gait"));
      return;
    }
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

  void tuneGrabAngle(float &val, float delta) {
    val = clampf_k(val + delta, GRAB_ANGLE_MIN, GRAB_ANGLE_MAX);
  }

  void printStatus() const {
    Serial.print(GAITS[gaitNow].name);
    Serial.print(F(" | stride "));
    Serial.print(strideTarget > 0 ? "forward"
                                  : (strideTarget < 0 ? "backward" : "none"));
    Serial.print(F(" | turn "));
    Serial.print(turnTarget > 0 ? "right" : (turnTarget < 0 ? "left" : "none"));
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
    Serial.print(F("  grab angle "));
    Serial.print(grabAngle);
    Serial.print(F(" deg | release angle "));
    Serial.print(releaseAngle);
    Serial.print(F(" deg | home "));
    Serial.print(GRAB_HOME_ANGLE);
    Serial.println(F(" deg"));
  }

  void printHelp() const {
    Serial.println(F("w/b walk fwd/back, z/x turn left/right on the spot"));
    Serial.println(F("i idle, s stand, a/d steer, +/- speed"));
    Serial.println(F("t trot, c creep (press s first)"));
    Serial.println(F("l/k step length, u/j lift height, h/g body height"));
    Serial.println(F("e/q weight front/rear, m/n CoM shift (creep), p status"));
    Serial.println(F("v grab ball, r release ball (press s first)"));
    Serial.println(F("[ / ] grab angle -/+5, 9 / 0 release angle -/+5"));
  }

  void handleSerial() {
    while (Serial.available()) {
      char ch = Serial.read();
      const GaitDef &g = GAITS[gaitNow];

      // s during the grab sequence = abort
      if (grabBusy() && (ch == 's' || ch == 'S')) {
        abortGrab();
        continue;
      }

      // while the grab sequence runs, ignore anything that moves the legs or
      // the body height
      if (grabBusy() && strchr("wbzxiaWBZXIAdDhHgG", ch) != NULL) {
        Serial.println(F("grab sequence running, wait until it is done"));
        continue;
      }

      switch (ch) {
      case 'w':
      case 'W':
        walkForward();
        printStatus();
        break;
      case 'b':
      case 'B':
        walkBackward();
        printStatus();
        break;
      case 'z':
      case 'Z':
        turnLeft();
        printStatus();
        break;
      case 'x':
      case 'X':
        turnRight();
        printStatus();
        break;
      case 'i':
      case 'I':
        idle();
        printStatus();
        break;
      case 's':
      case 'S':
        stop();
        printStatus();
        break;
      case 'a':
      case 'A':
        steerTarget = fmaxf(steerTarget - 0.25f, -1.0f);
        steer = steerTarget;
        printStatus();
        break;
      case 'd':
      case 'D':
        steerTarget = fminf(steerTarget + 0.25f, 1.0f);
        steer = steerTarget;
        printStatus();
        break;
      case '+':
      case '=':
        cycleMs = (cycleMs >= g.cycleMin + g.cycleStep) ? cycleMs - g.cycleStep
                                                        : g.cycleMin;
        printStatus();
        break;
      case '-':
      case '_':
        cycleMs = (cycleMs + g.cycleStep <= g.cycleMax) ? cycleMs + g.cycleStep
                                                        : g.cycleMax;
        printStatus();
        break;
      case 't':
      case 'T':
        setGait(GAIT_TROT);
        printStatus();
        break;
      case 'c':
      case 'C':
        setGait(GAIT_CREEP);
        printStatus();
        break;
      case 'l':
      case 'L':
        tune(stepLength, 5.0f, STEP_LENGTH_MIN, STEP_LENGTH_MAX);
        printStatus();
        break;
      case 'k':
      case 'K':
        tune(stepLength, -5.0f, STEP_LENGTH_MIN, STEP_LENGTH_MAX);
        printStatus();
        break;
      case 'u':
      case 'U':
        tune(stepHeight, 5.0f, STEP_HEIGHT_MIN, STEP_HEIGHT_MAX);
        printStatus();
        break;
      case 'j':
      case 'J':
        tune(stepHeight, -5.0f, STEP_HEIGHT_MIN, STEP_HEIGHT_MAX);
        printStatus();
        break;
      case 'h':
      case 'H':
        tune(bodyHeightTarget, 5.0f, BODY_HEIGHT_MIN, BODY_HEIGHT_MAX);
        printStatus();
        break;
      case 'g':
      case 'G':
        tune(bodyHeightTarget, -5.0f, BODY_HEIGHT_MIN, BODY_HEIGHT_MAX);
        printStatus();
        break;
      case 'e':
      case 'E':
        tune(balanceShift, 2.0f, BALANCE_MIN, BALANCE_MAX);
        printStatus();
        break;
      case 'q':
      case 'Q':
        tune(balanceShift, -2.0f, BALANCE_MIN, BALANCE_MAX);
        printStatus();
        break;
      case 'm':
      case 'M':
        tune(comShiftAmp, 2.0f, COM_SHIFT_MIN, COM_SHIFT_MAX);
        printStatus();
        break;
      case 'n':
      case 'N':
        tune(comShiftAmp, -2.0f, COM_SHIFT_MIN, COM_SHIFT_MAX);
        printStatus();
        break;
      case 'v':
      case 'V':
        startGrab();
        break;
      case 'r':
      case 'R':
        startRelease();
        break;
      case '[':
        tuneGrabAngle(grabAngle, -GRAB_ANGLE_STEP);
        printStatus();
        break;
      case ']':
        tuneGrabAngle(grabAngle, GRAB_ANGLE_STEP);
        printStatus();
        break;
      case '9':
        tuneGrabAngle(releaseAngle, -GRAB_ANGLE_STEP);
        printStatus();
        break;
      case '0':
        tuneGrabAngle(releaseAngle, GRAB_ANGLE_STEP);
        printStatus();
        break;
      case 'p':
      case 'P':
        printStatus();
        break;
      case '?':
        printHelp();
        break;
      default:
        break;
      }
    }
  }
};