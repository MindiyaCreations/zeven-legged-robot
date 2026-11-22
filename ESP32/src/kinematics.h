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
//              small forward walk (gripper.grab_walk), wait,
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
//  Types, Channels & Geometry
// -----------------------------------------------------------------------------
#define NUM_SERVOS 9

// Absolute joint angles in degrees (0..180, 90 = neutral mid position)
struct JointTargets {
  float angle[NUM_SERVOS] = {90.0f, 90.0f, 90.0f, 90.0f, 90.0f,
                             90.0f, 90.0f, 90.0f, 90.0f};
};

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
};

// Order: FL, FR, RL, RR (matches gait offsets)
constexpr LegDef LEGS[4] = {{true, CH_FL1, CH_FL2},
                            {false, CH_FR1, CH_FR2},
                            {true, CH_RL1, CH_RL2},
                            {false, CH_RR1, CH_RR2}};

constexpr float HIGHT_LOW = 80.0f;   // mm, start-up ramp only
constexpr float MOTOR_ANGLE = 0.0f;  // deg, motor centre position down from horizontal
constexpr float BODY_HEIGHT_RATE = 50.0f; // mm per second
constexpr float BALANCE_START = 8.0f;     // mm, bigger = more weight on front legs
constexpr float COM_SHIFT_START = 15.0f;  // mm, creep CoM body sway
constexpr float SWAY_GAIN = 2.0f;         // creep: reach full sway sooner
constexpr float TURN_STEP_FACTOR = 0.6f;  // pivot turn uses this fraction of the step length
constexpr uint32_t RAMP_MS = 500; // ramp step length / lift in or out (soft start, no current surges)

// ---- Ball grab mechanism ----
constexpr float GRAB_SWEEP_DPS = 30.0f;    // deg per second, default gripper sweep (abort / home)
constexpr uint32_t GRAB_SETTLE_MS = 300;   // ms, pause once the gripper has finished its move
constexpr float GRAB_WALK_STEP_MM = 10.0f; // mm, step length for this small walk
constexpr float GRAB_WALK_LIFT_MM = 10.0f; // mm, foot lift for this small walk

// -----------------------------------------------------------------------------
//  Gaits
// -----------------------------------------------------------------------------
enum GaitType { GAIT_TROT = 0, GAIT_CREEP = 1 };

struct GaitDef {
  const char *name;
  float swing;
  float offset[4];
  uint16_t cycleStart;
  bool comShift;
};

// Gait cycle limits. update() advances the phase by at most GAIT_MAX_DPHASE
// per control tick, so the fastest real cycle is CONTROL_LOOP_MS / GAIT_MAX_DPHASE.
constexpr float    GAIT_MAX_DPHASE   = 0.05f;
constexpr uint16_t GAIT_CYCLE_MIN_MS = (uint16_t)(CONTROL_LOOP_MS / GAIT_MAX_DPHASE + 0.5f); // 400 ms at 50 Hz
constexpr uint16_t GAIT_CYCLE_MAX_MS = 4000;

constexpr GaitDef GAITS[2] = {
    // trot : diagonal pairs FL+RR and FR+RL together (fastest gait)
    {"trot", 0.30f, {0.0f, 0.5f, 0.5f, 0.0f}, 800, false},
    // creep: one leg at a time, order FL -> RR -> FR -> RL. Stable
    {"creep", 0.20f, {0.0f, 0.5f, 0.25f, 0.75f}, 1600, true}};

enum GrabState {
  GRAB_IDLE = 0,
  GRAB_LOWER,
  GRAB_WALK,
  GRAB_WALK_STOP,
  GRAB_APPROACH, // Main loop steps fwd/back until the front ToF is at grab_tof_mm +/- tol
  GRAB_COLOR,   // In place, gripper not closed yet: main loop reads the ball colour
  GRAB_HOLD,
  GRAB_RAISE,
  RELEASE_TILT, // Tilting to the release leg heights (gripper not moved yet)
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

  float phase = 0.0f;
  float strideScale = 0.0f; // -1 (backward) .. 1 (forward)
  float liftScale = 0.0f;   // 0 .. 1
  float turnScale = 0.0f;   // -1 (left) .. 1 (right), turn on the spot
  float strideTarget = 0.0f;
  float liftTarget = 0.0f;
  float turnTarget = 0.0f;
  float steerTarget = 0.0f;
  float steer = 0.0f; // -1.0 left .. +1.0 right
  uint16_t cycleMs = GAITS[GAIT_TROT].cycleStart;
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
  bool ballHeld = false; // Grabbed: gripper stays locked at the grab angle until a release
  bool ballReleased = false; // Set when a release finishes (cleared by the main loop)
  float sweepDps = GRAB_SWEEP_DPS; // Current gripper sweep speed (deg/s)
  float grabAngle = DEFAULT_GRAB_ANGLE;
  float releaseAngle = DEFAULT_RELEASE_ANGLE;

  // Release pitch posture: front reduces height, back increases height
  float releasePitchNow = 0.0f;    // 0.0 = level, 1.0 = full forward down tilt
  float releasePitchTarget = 0.0f;

  // Smooth angle state (eliminates discrete stepping and servo buzz)
  float currentAngles[8] = {90.0f, 90.0f, 90.0f, 90.0f,
                            90.0f, 90.0f, 90.0f, 90.0f};
  bool anglesInitialized = false;

  // Autonomous maneuver distance tracking (mm)
  float distanceWalkedMm = 0.0f;
  void  resetDistanceWalked() { distanceWalkedMm = 0.0f; }
  float getDistanceWalked() const { return distanceWalkedMm; }

  // Re-read gait & gripper settings (call after g_settings is loaded)
  void initFromSettings() {
    stepLength       = g_settings.gait.stride;
    stepHeight       = g_settings.gait.lift_height;
    bodyHeightNow    = g_settings.gait.ground_height;
    bodyHeightTarget = g_settings.gait.ground_height;
    grabAngle        = g_settings.gripper.grab_angle;
    releaseAngle     = g_settings.gripper.release_angle;
    grabServoNow     = g_settings.gripper.home_angle;
    grabServoTarget  = g_settings.gripper.home_angle;
    gaitNow          = GAIT_TROT;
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

  // Body height at leg i (0,1 = front), including the release tilt towards
  // the front / back leg heights set in the Gripper tab
  float legHeight(uint8_t i) const {
    const float target = i < 2 ? g_settings.gripper.release_front : g_settings.gripper.release_back;
    return bodyHeightNow + (target - bodyHeightTarget) * releasePitchNow;
  }

  // Signed ramp amplitude with smooth start/stop
  static float signedSmooth(float v) {
    return (v < 0.0f ? -1.0f : 1.0f) * smoothStep_k(fabsf(v));
  }

  void setGroundDistance(float distance) {
    bodyHeightTarget = clampf_k(distance, GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX);
    poseSent = false;
  }

  void setStepHeight(float height) {
    stepHeight = clampf_k(height, LIFT_HEIGHT_MIN, LIFT_HEIGHT_MAX);
  }

  void standPose(JointTargets &out) {
    for (uint8_t i = 0; i < 4; i++) {
      calcLegAngles(LEGS[i], 0.0f, 0.0f, legHeight(i), balanceShift,
                    out.angle[LEGS[i].ch1], out.angle[LEGS[i].ch2]);
      currentAngles[LEGS[i].ch1] = out.angle[LEGS[i].ch1];
      currentAngles[LEGS[i].ch2] = out.angle[LEGS[i].ch2];
    }
    out.angle[CH_GRAB] = grabServoNow;
    anglesInitialized = true;
  }

  void computeFeet(float x[4], float z[4]) {
    const GaitDef &g = GAITS[gaitNow];

    float strideEff = signedSmooth(strideScale);
    float turnEff = signedSmooth(turnScale);
    float liftEff = smoothStep_k(liftScale);

    // steering: shorten the step on the side we turn towards
    float leftFactor = (steer < 0.0f) ? (1.0f + steer) : 1.0f;
    float rightFactor = (steer > 0.0f) ? (1.0f - steer) : 1.0f;

    // creep: sway the body so the centre of mass stays above the three feet on
    // the ground (front leg in the air -> body backward, rear leg -> forward).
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

  // Move the gripper to `angle` so that the move takes `seconds` (0 = at once)
  void moveGripperOver(float angle, float seconds) {
    if (seconds < 0.05f) {
      grabServoJump(angle);
      return;
    }
    grabServoTarget = angle;
    sweepDps = fmaxf(fabsf(angle - grabServoNow) / seconds, 1.0f);
  }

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
    // Read the colour (standing), lower, close the gripper, walk forward, stand up
    grabWalking = true;     // Small, slow steps (GRAB_WALK_STEP_MM) for the approach
    grabTimerMs = millis();
    grabState = GRAB_APPROACH; // Main loop positions on the front ToF, then approachDone()
    Serial.printf("[GRAB] Approaching until the front ToF reads %.0f +/- %.0f mm\n",
                  g_settings.gripper.grab_tof_mm, g_settings.gripper.grab_tof_tol_mm);
  }

  void startRelease() {
    if (!grabReady())
      return;
    // Tilt to the release leg heights first; the gripper opens last (RELEASE_TILT)
    releasePitchTarget = 1.0f; // Tilt forward down (front lowers, back raises)
    poseSent = false;
    grabState = RELEASE_TILT;
    Serial.printf("[GRAB] Releasing: tilting (front %.0f mm, back %.0f mm), then servo %.1f deg\n",
                  g_settings.gripper.release_front, g_settings.gripper.release_back, releaseAngle);
  }

  // Approach finished (at rest at the ToF distance, or timed out): read the colour next
  void approachDone() {
    if (grabState != GRAB_APPROACH)
      return;
    grabWalking = false;
    grabState = GRAB_COLOR; // Main loop reads the ball colour, then colorRead()
  }

  // Ball colour read (GRAB_COLOR): now lower the body
  void colorRead() {
    if (grabState != GRAB_COLOR)
      return;
    grabDrop = bodyHeightTarget - g_settings.gripper.grab_height; // Down to the grab height
    poseSent = false;
    grabState = GRAB_LOWER;
    Serial.println(F("[GRAB] Colour read -> body down"));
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
    sweepDps = GRAB_SWEEP_DPS;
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
        moveGripperOver(grabAngle, g_settings.gripper.grab_time); // Gripping time = how slowly it closes
        grabTimerMs = millis();
        grabState = GRAB_HOLD;
        Serial.printf("[GRAB] Down -> gripper closing to %.1f deg over %.1f s\n", grabAngle,
                      g_settings.gripper.grab_time);
      }
      break;

    case GRAB_WALK: {
      float rampOutMm =
          0.5f * GRAB_WALK_STEP_MM * (float)RAMP_MS / (float)cycleMs;
      float stopAtMm = g_settings.gripper.grab_walk - rampOutMm;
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
        grabDrop = 0.0f;
        poseSent = false;
        grabState = GRAB_RAISE;
        Serial.println(F("[GRAB] Getting up, gripper stays locked on the ball"));
      }
      break;

    case GRAB_HOLD: // Gripper closing; the robot only walks once it is done
      if (grabServoNow != grabServoTarget) {
        grabTimerMs = millis();
        break;
      }
      if (millis() - grabTimerMs >= GRAB_SETTLE_MS) {
        ballHeld = true; // Gripper stays locked at the grab angle from here on
        grabWalking = true;
        grabWalkedMm = 0.0f;
        steer = steerTarget = 0.0f;
        strideTarget = 1.0f;
        turnTarget = 0.0f;
        liftTarget = 1.0f;
        grabState = GRAB_WALK;
        Serial.println(F("[GRAB] Gripper closed -> walking forward a little"));
      }
      break;

    case GRAB_RAISE:
      if (grabArrived()) {
        grabState = GRAB_IDLE;
        Serial.println(F("grab done"));
      }
      break;

    case RELEASE_TILT:
      if (releasePitchNow == releasePitchTarget && grabArrived()) {
        // From where it is (the locked grab angle); releasing time = how slowly it opens
        moveGripperOver(releaseAngle, g_settings.gripper.release_time);
        grabTimerMs = millis();
        grabState = RELEASE_WAIT;
        Serial.printf("[GRAB] Tilted -> gripper opening to %.1f deg over %.1f s\n", releaseAngle,
                      g_settings.gripper.release_time);
      }
      break;

    case RELEASE_WAIT:
      if (grabServoNow != grabServoTarget) { // Still opening
        grabTimerMs = millis();
        break;
      }
      if (millis() - grabTimerMs >= GRAB_SETTLE_MS) {
        grabServoJump(g_settings.gripper.home_angle);
        ballHeld = false;
        ballReleased = true; // Main loop turns the colour detector LED off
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
                            sweepDps * (float)dtMs / 1000.0f);
  }

  // ---- main update ----
  void update(unsigned long dtMs, JointTargets &out) {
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
      const bool settled = bodyHeightNow == bodyHeightGoal() &&
                           releasePitchNow == releasePitchTarget;
      if (!poseSent || !settled) {
        standPose(out);
        poseSent = settled;
      }
      return;
    }
    poseSent = false;

    // Advance gait phase with safety clamping: at most GAIT_MAX_DPHASE per tick,
    // i.e. cycles shorter than GAIT_CYCLE_MIN_MS (400 ms at 50 Hz) run at 400 ms
    float dPhase = fminf((float)dtMs / (float)cycleMs, GAIT_MAX_DPHASE);
    phase += dPhase;
    if (phase >= 1.0f)
      phase -= 1.0f;

    // distance travelled, forward or backward (maneuvers, Task 1 legs and
    // reverse) and in the grab walk
    float strideEff = signedSmooth(strideScale);
    distanceWalkedMm += effStepLength() * fabsf(strideEff) * dPhase;
    if (grabWalking)
      grabWalkedMm += GRAB_WALK_STEP_MM * strideEff * dPhase;

    float x[4], z[4];
    computeFeet(x, z);

    // Slew-rate limit (MAX_SERVO_DEG_PER_MS avoids brownout surges) plus
    // exponential smoothing on each joint
    const float maxStep = MAX_SERVO_DEG_PER_MS * (float)dtMs;
    const float alpha = clampf_k((float)dtMs / 20.0f, 0.4f, 1.0f);

    for (uint8_t i = 0; i < 4; i++) {
      float raw[2];
      calcLegAngles(LEGS[i], x[i], z[i], legHeight(i), balanceShift, raw[0],
                    raw[1]);
      const uint8_t ch[2] = {LEGS[i].ch1, LEGS[i].ch2};
      for (uint8_t k = 0; k < 2; k++) {
        float &cur = currentAngles[ch[k]];
        cur = anglesInitialized
                  ? cur + clampf_k(raw[k] - cur, -maxStep, maxStep) * alpha
                  : raw[k];
        out.angle[ch[k]] = cur;
      }
    }
    anglesInitialized = true;
  }

  // ---- High-level movement controls (ignored while the grab sequence runs)
  bool blockedByGrab() const {
    if (grabBusy()) {
      Serial.println(F("grab sequence running, wait until it is done"));
      return true;
    }
    return false;
  }

  // Walk (stride -1..1) and/or pivot (turn -1 left .. 1 right) with feet lifted
  void move(float stride, float turn) {
    if (blockedByGrab())
      return;
    strideTarget = stride;
    turnTarget = turn;
    liftTarget = 1.0f;
    steerTarget = steer = 0.0f;
    poseSent = false;
  }
  void walkForward() { move(1.0f, 0.0f); }
  void walkBackward() { move(-1.0f, 0.0f); }
  void turnLeft() { move(0.0f, -1.0f); }
  void turnRight() { move(0.0f, 1.0f); }

  void stop() {
    if (grabBusy()) {
      abortGrab();
      return;
    }
    strideTarget = 0.0f;
    turnTarget = 0.0f;
    liftTarget = 0.0f;
    steerTarget = 0.0f;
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
    cycleMs = GAITS[gaitNow].cycleStart;
    phase = 0.0f;
    poseSent = false;
  }

  void printStatus() const {
    Serial.printf("[GAIT] %s | Stride: %.1f mm | Lift: %.1f mm | Height: %.1f mm | Cycle: %u ms\n",
                  GAITS[gaitNow].name, stepLength, stepHeight, bodyHeightTarget, cycleMs);
  }
};
