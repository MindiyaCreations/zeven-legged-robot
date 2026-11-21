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
#include "settings.h"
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

enum class Action { STOP, WALK_FWD, WALK_BWD, TURN_LEFT, TURN_RIGHT, U_TURN };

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
constexpr float MOTOR_ANGLE = 0.0f; // deg, motor centre position down from horizontal

// ---- Movement range (start values, changeable at runtime, always clamped)
// ----
constexpr float STEP_LENGTH_START = DEFAULT_STRIDE; // mm, foot travel per step
constexpr float STEP_LENGTH_MIN = STRIDE_MIN;
constexpr float STEP_LENGTH_MAX = STRIDE_MAX;

constexpr float STEP_HEIGHT_START = DEFAULT_LIFT_HEIGHT; // mm, foot lift height
constexpr float STEP_HEIGHT_MIN = LIFT_HEIGHT_MIN;
constexpr float STEP_HEIGHT_MAX = LIFT_HEIGHT_MAX;

constexpr float BODY_HEIGHT_START = DEFAULT_GROUND_HEIGHT; // mm, leg length standing. Lower = more stable
constexpr float BODY_HEIGHT_MIN = GROUND_DISTANCE_MIN;     // 50.0 mm
constexpr float BODY_HEIGHT_MAX = GROUND_DISTANCE_MAX;     // 150.0 mm
constexpr float BODY_HEIGHT_RATE = 50.0f;                  // mm per second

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

// Gait cycle limits. update() advances the phase by at most MAX_DPHASE per
// control tick, so the fastest real cycle is CONTROL_LOOP_MS / MAX_DPHASE.
constexpr float    GAIT_MAX_DPHASE   = 0.05f;
constexpr uint16_t GAIT_CYCLE_MIN_MS = (uint16_t)(CONTROL_LOOP_MS / GAIT_MAX_DPHASE + 0.5f); // 400 ms at 50 Hz
constexpr uint16_t GAIT_CYCLE_MAX_MS = 4000;

constexpr GaitDef GAITS[2] = {
    // trot : diagonal pairs FL+RR and FR+RL together. Fastest gait (down to
    // GAIT_CYCLE_MIN_MS)
    {"trot", 0.30f, {0.0f, 0.5f, 0.5f, 0.0f}, 800, GAIT_CYCLE_MIN_MS, 2000, 50, false},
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
//  Leg Kinematics (5-Bar Closed Linkage Inverse Kinematics)
// -----------------------------------------------------------------------------
constexpr float L1_SQ_MINUS_L2_SQ = ARM_UPPER * ARM_UPPER - ARM_LOWER * ARM_LOWER; // -7644 mm^2
constexpr float TWO_L1            = 2.0f * ARM_UPPER;                              // 140 mm
constexpr float RAD_TO_DEG_F      = 180.0f / (float)M_PI;

static inline float calcMotorAngle(float H, float S, uint8_t motorNum) {
  if (motorNum == 1) {
    S = -S; // first motor is mirrored
  }
  S -= HALF_MOTOR_DIST;

  // Single-call exact signed angle from vertical to foot line.
  // Replaces acos(H/L) clamping, sqrtf(H^2+S^2) for angle C, and conditional sign inversion.
  float angleC = atan2f(S, H) * RAD_TO_DEG_F;

  // Law of cosines for proximal link elbow angle B
  float L = sqrtf(H * H + S * S);
  if (L < 1.0f) L = 1.0f;

  float cosB = (L * L + L1_SQ_MINUS_L2_SQ) / (TWO_L1 * L);
  cosB = clampf_k(cosB, -1.0f, 1.0f);
  float angleB = acosf(cosB) * RAD_TO_DEG_F;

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
    // Horner-optimized Hermite basis combination:
    float h_diff = u2 * (6.0f - 4.0f * u) - 1.0f;       // h01 - h00
    float h_sum  = u * (u * (2.0f * u - 3.0f) + 1.0f);  // h10 + h11
    float m = -S * s / (1.0f - s);
    x = a * h_diff + m * h_sum;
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
  uint8_t gaitNow = GAIT_TROT;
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
  uint16_t cycleMs = 800; // Trot gait default cycle
  bool poseSent = false;

  // Movement tuning values
  float stepLength       = DEFAULT_STRIDE;
  float stepHeight       = DEFAULT_LIFT_HEIGHT;
  float bodyHeightNow    = DEFAULT_GROUND_HEIGHT;
  float bodyHeightTarget = DEFAULT_GROUND_HEIGHT;
  float balanceShift     = BALANCE_START;
  float comShiftAmp      = COM_SHIFT_START;

  // Ball grab & release state
  GrabState grabState = GRAB_IDLE;
  unsigned long grabTimerMs = 0;
  float grabDrop = 0.0f; // mm, body lowered by this amount (grab only)
  bool grabWalking = false;
  float grabWalkedMm = 0.0f;
  float grabServoNow = DEFAULT_GRAB_HOME_ANGLE;
  float grabServoTarget = DEFAULT_GRAB_HOME_ANGLE;
  float grabAngle = DEFAULT_GRAB_ANGLE;
  float releaseAngle = DEFAULT_RELEASE_ANGLE;

  // Release pitch posture: front reduces height, back increases height
  float releasePitchNow = 0.0f;    // 0.0 = level, 1.0 = full forward down tilt
  float releasePitchTarget = 0.0f;

  // U-turn cycle tracking
  uint8_t _uTurnCyclesRemaining = 0;

  // Smooth angle state (eliminates discrete stepping and servo buzz)
  float currentAngles[8] = {90.0f, 90.0f, 90.0f, 90.0f,
                            90.0f, 90.0f, 90.0f, 90.0f};
  bool anglesInitialized = false;

  // Compatibility fields
  float stride = DEFAULT_STRIDE;
  float strideTurnMin = 50.0f;
  float strideTurnMax = 150.0f;
  float groundHeight = DEFAULT_GROUND_HEIGHT;
  GaitType gait = GAIT_TROT;

  // Autonomous maneuver distance tracking (mm)
  float distanceWalkedMm = 0.0f;
  void  resetDistanceWalked() { distanceWalkedMm = 0.0f; }
  float getDistanceWalked() const { return distanceWalkedMm; }

  GaitController() {
    initFromSettings();
  }

  void initFromSettings() {
    stepLength       = g_settings.gait.stride;
    stepHeight       = g_settings.gait.lift_height;
    bodyHeightNow    = g_settings.gait.ground_height;
    bodyHeightTarget = g_settings.gait.ground_height;
    groundHeight     = bodyHeightTarget;
    stride           = stepLength;

    // Load gripper angles from centralized NVS settings
    grabAngle        = g_settings.gripper.grab_angle;
    releaseAngle     = g_settings.gripper.release_angle;
    grabServoNow     = g_settings.gripper.home_angle;
    grabServoTarget  = g_settings.gripper.home_angle;
    gaitNow          = GAIT_TROT;
    gait             = GAIT_TROT;
    cycleMs          = GAITS[GAIT_TROT].cycleStart;
  }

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

  void standPose(JointTargets &out) {
    for (uint8_t i = 0; i < 4; i++) {
      bool isFront = (i < 2);
      float effHeight = bodyHeightNow + (isFront ? (-RELEASE_FRONT_DROP * releasePitchNow)
                                                 : (+RELEASE_BACK_LIFT * releasePitchNow));
      calcLegAngles(LEGS[i], 0.0f, 0.0f, effHeight, balanceShift,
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
    releasePitchTarget = 1.0f; // Tilt forward down (front lowers, back raises)
    poseSent = false;
    grabTimerMs = millis();
    grabState = RELEASE_WAIT;
    Serial.printf("[GRAB] Releasing: servo %.1f deg, forward tilt (front -%.0fmm, back +%.0fmm)\n",
                  releaseAngle, RELEASE_FRONT_DROP, RELEASE_BACK_LIFT);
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
    releasePitchTarget = 0.0f;
    grabServoTarget = g_settings.gripper.home_angle;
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
        grabServoTarget = g_settings.gripper.home_angle;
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
        grabServoJump(g_settings.gripper.home_angle);
        releasePitchTarget = 0.0f; // Level body back out
        poseSent = false;
        grabState = GRAB_IDLE;
        Serial.println(F("[GRAB] Release completed, chassis leveled"));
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
    releasePitchNow = rampTo_k(releasePitchNow, releasePitchTarget, rampStep);
    bodyHeightNow = rampTo_k(bodyHeightNow, bodyHeightGoal(),
                             BODY_HEIGHT_RATE * (float)dtMs / 1000.0f);

    if (robotAtRest()) {
      if (!poseSent || bodyHeightNow != bodyHeightGoal() || releasePitchNow != releasePitchTarget) {
        standPose(out);
        if (bodyHeightNow == bodyHeightGoal() && releasePitchNow == releasePitchTarget) {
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

    // Advance gait phase with safety clamping: at most GAIT_MAX_DPHASE per tick,
    // i.e. cycles shorter than GAIT_CYCLE_MIN_MS (400 ms at 50 Hz) run at 400 ms
    float dPhase = (float)dtMs / (float)cycleMs;
    if (dPhase > GAIT_MAX_DPHASE)
      dPhase = GAIT_MAX_DPHASE;
    phase += dPhase;
    if (phase >= 1.0f) {
      phase -= 1.0f;
      // Decrement U-turn cycles upon each full gait cycle
      if (action == Action::U_TURN && _uTurnCyclesRemaining > 0) {
        _uTurnCyclesRemaining--;
        if (_uTurnCyclesRemaining == 0) {
          stop();
          Serial.println(F("[GAIT] U-Turn completed."));
        }
      }
    }

    // distance travelled in the grab walk
    float strideEff = (strideScale < 0.0f ? -1.0f : 1.0f) *
                      smoothStep_k(fabsf(strideScale));
    if (strideEff > 0.0f) {
      distanceWalkedMm += effStepLength() * strideEff * dPhase;
    }
    if (grabWalking) {
      grabWalkedMm += GRAB_WALK_STEP_MM * strideEff * dPhase;
    }

    float x[4], z[4];
    computeFeet(x, z);

    // Servo tracking speed: 400 deg/sec = 0.40 deg/ms (smooth ramp avoids brownout surges)
    float maxStep = 0.40f * (float)dtMs;
    float alpha = clampf_k((float)dtMs / 20.0f, 0.4f, 1.0f);

    for (uint8_t i = 0; i < 4; i++) {
      float raw1, raw2;
      bool isFront = (i < 2);
      float effHeight = bodyHeightNow + (isFront ? (-RELEASE_FRONT_DROP * releasePitchNow)
                                                 : (+RELEASE_BACK_LIFT * releasePitchNow));
      calcLegAngles(LEGS[i], x[i], z[i], effHeight, balanceShift, raw1,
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

  // Autonomous 180° U-turn on the spot
  void uTurn(bool right = true, uint8_t cycles = DEFAULT_UTURN_CYCLES) {
    if (blockedByGrab())
      return;
    strideTarget = 0.0f;
    turnTarget = right ? 1.0f : -1.0f;
    liftTarget = 1.0f;
    steerTarget = 0.0f;
    steer = 0.0f;
    _uTurnCyclesRemaining = cycles;
    action = Action::U_TURN;
    poseSent = false;
    Serial.printf("[GAIT] Starting U-Turn (%s, %u cycles)\n", right ? "RIGHT" : "LEFT", cycles);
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

  void printStatus() const {
    Serial.printf("[GAIT] %s | Stride: %.1f mm | Lift: %.1f mm | Height: %.1f mm | Cycle: %u ms\n",
                  GAITS[gaitNow].name, stepLength, stepHeight, bodyHeightTarget, cycleMs);
  }
};