// =============================================================================
//  test_wall_following.cpp  –  Standalone Autonomous Wall Following Test
//  EN2533 Zeven Quadruped Robot (ESP32-S3)
//
//  Features:
//    • Fully standalone (Zero Wi-Fi, Zero WebServer, Zero WebSocket overhead)
//    • 50 Hz FreeRTOS Motion & Kinematics Control Loop
//    • 3x VL53L0X ToF Distance Sensors (Front, Left, Right)
//    • Strict Rules:
//        - Distance < 10 mm is treated as OUT-OF-RANGE (> max range, open area)
//        - Distance > 16 cm (160 mm) is strictly considered OPEN AREA
//        - Distance <= 16 cm (160 mm) is considered WALL
//    • Front Collision Avoidance (< 140 mm) with automatic corner turning
//    • Interactive Serial Console commands (' ', '1', '2', '3', 't', 's', 'h')
//    • Live ASCII Telemetry stream to Serial Monitor (115200 baud)
// =============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_VL53L0X.h>
#include "config.h"
#include "servo_ctrl.h"
#include "kinematics.h"

// -----------------------------------------------------------------------------
//  Hardware Peripherals & Controllers
// -----------------------------------------------------------------------------
static ServoController servos;
static GaitController  gaitCtrl;
static Preferences     prefs;

static Adafruit_VL53L0X tofFront;
static Adafruit_VL53L0X tofLeft;
static Adafruit_VL53L0X tofRight;

static bool tofFrontOk = false;
static bool tofLeftOk  = false;
static bool tofRightOk = false;

// Shared distance readings in mm (0xFFFF = out-of-range / open space)
static uint16_t distF = 0xFFFF;
static uint16_t distL = 0xFFFF;
static uint16_t distR = 0xFFFF;

// Joint Targets
static JointTargets currentTargets;
static LegInfo      currentLegInfo[4];

// Wall Following Modes
enum WallMode {
    MODE_AUTO = 1,   // Tracks whichever wall is detected, centers in corridor
    MODE_LEFT = 2,   // Tracks only the left wall
    MODE_RIGHT = 3   // Tracks only the right wall
};

static WallMode wallMode = MODE_AUTO;
static bool     robotRunning = true;  // Auto-start immediately: do not wait for [SPACE]
static bool     isTrot = true;        // Default TROT gait for dynamic movement

// Parameters
constexpr uint16_t WALL_OPEN_THRESH_MM = 160;  // > 16 cm is OPEN AREA
constexpr float    WALL_TARGET_DIST_MM = 110.0f; // 11 cm target distance
constexpr uint16_t FRONT_OBSTACLE_MM   = 100;  // 10 cm (100 mm): wall in front within 10 cm
constexpr float    WALL_KP             = 0.015f;

// -----------------------------------------------------------------------------
//  NVS Calibration / Trims
// -----------------------------------------------------------------------------
void loadServoTrims() {
    prefs.begin("trims", true);
    for (int i = 0; i < 8; i++) {
        char k[8];
        snprintf(k, sizeof(k), "t%d", i);
        float t = prefs.getFloat(k, 0.0f);
        if (isnan(t)) t = 0.0f;
        servos.servoTrim[i] = constrain(t, -15.0f, 15.0f);
    }
    prefs.end();
    Serial.printf("[TRIMS] Loaded: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f]\n",
                  servos.servoTrim[0], servos.servoTrim[1], servos.servoTrim[2], servos.servoTrim[3],
                  servos.servoTrim[4], servos.servoTrim[5], servos.servoTrim[6], servos.servoTrim[7]);
}

// -----------------------------------------------------------------------------
//  ToF Distance Sensors Initialization
// -----------------------------------------------------------------------------
void initToFSensors() {
    Serial.println("\n[ToF] Initializing 3x VL53L0X Distance Sensors on I2C0...");

    pinMode(PIN_TOFL_XSHUT, OUTPUT);
    pinMode(PIN_TOFR_XSHUT, OUTPUT);
    digitalWrite(PIN_TOFL_XSHUT, LOW);
    digitalWrite(PIN_TOFR_XSHUT, LOW);
    delay(20);

    // 1. Initialize Front ToF (Always on default 0x29 -> remap to 0x32)
    tofFrontOk = tofFront.begin(TOF_FRONT_ADDR, false, &Wire);
    if (tofFrontOk) {
        tofFront.startRangeContinuous(33);
        Serial.printf("  • Front ToF: OK (Address 0x%02X)\n", TOF_FRONT_ADDR);
    } else {
        Serial.println("  • Front ToF: FAILED to initialize!");
    }

    // 2. Wake and initialize Left ToF (GPIO 13 -> remap to 0x31)
    digitalWrite(PIN_TOFL_XSHUT, HIGH);
    delay(20);
    tofLeftOk = tofLeft.begin(TOFL_ADDR, false, &Wire);
    if (tofLeftOk) {
        tofLeft.startRangeContinuous(33);
        Serial.printf("  • Left  ToF: OK (GPIO %d, Address 0x%02X)\n", PIN_TOFL_XSHUT, TOFL_ADDR);
    } else {
        Serial.printf("  • Left  ToF: FAILED (GPIO %d)!\n", PIN_TOFL_XSHUT);
    }

    // 3. Wake and initialize Right ToF (GPIO 14 -> remap to 0x30)
    digitalWrite(PIN_TOFR_XSHUT, HIGH);
    delay(20);
    tofRightOk = tofRight.begin(TOFR_ADDR, false, &Wire);
    if (tofRightOk) {
        tofRight.startRangeContinuous(33);
        Serial.printf("  • Right ToF: OK (GPIO %d, Address 0x%02X)\n", PIN_TOFR_XSHUT, TOFR_ADDR);
    } else {
        Serial.printf("  • Right ToF: FAILED (GPIO %d)!\n", PIN_TOFR_XSHUT);
    }
}

// -----------------------------------------------------------------------------
//  Poll Distance Sensors (Applies <10 mm out-of-range rule)
// -----------------------------------------------------------------------------
void updateSensors() {
    if (tofFrontOk && tofFront.isRangeComplete()) {
        uint16_t r = tofFront.readRangeResult();
        distF = (r >= 10 && r < 8190) ? r : 0xFFFF;
    }
    if (tofLeftOk && tofLeft.isRangeComplete()) {
        uint16_t r = tofLeft.readRangeResult();
        distL = (r >= 10 && r < 8190) ? r : 0xFFFF;
    }
    if (tofRightOk && tofRight.isRangeComplete()) {
        uint16_t r = tofRight.readRangeResult();
        distR = (r >= 10 && r < 8190) ? r : 0xFFFF;
    }
}

// -----------------------------------------------------------------------------
//  Serial Help Menu
// -----------------------------------------------------------------------------
void printHelp() {
    Serial.println("\n=======================================================");
    Serial.println("  EN2533 Zeven Quadruped - Standalone Wall Follower   ");
    Serial.println("=======================================================");
    Serial.println("  [SPACE] / 'r' : Toggle START / STOP Wall Following");
    Serial.println("  '1'           : Mode AUTO  (Track any wall, center in corridor)");
    Serial.println("  '2'           : Mode LEFT  (Track left wall)");
    Serial.println("  '3'           : Mode RIGHT (Track right wall)");
    Serial.println("  't'           : Toggle TROT / CREEP gait");
    Serial.println("  's'           : Emergency STOP (Hold Stand Pose)");
    Serial.println("  'd'           : Read and print 3x ToF distances once");
    Serial.println("  'h' / '?'     : Show this menu");
    Serial.println("=======================================================\n");
}

// -----------------------------------------------------------------------------
//  Interactive Console Handler
// -----------------------------------------------------------------------------
void handleSerialInput() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\r' || c == '\n') continue;

        switch (c) {
            case ' ':
            case 'r':
                robotRunning = !robotRunning;
                if (robotRunning) {
                    gaitCtrl.walkForward();
                    Serial.println("\n>>> [START] Autonomous Wall Following STARTED!");
                } else {
                    gaitCtrl.stop();
                    gaitCtrl.standPose(currentTargets);
                    servos.write(currentTargets);
                    Serial.println("\n>>> [STOP] Robot STOPPED. Standing neutral.");
                }
                break;

            case '1':
                wallMode = MODE_AUTO;
                Serial.println("\n>>> [MODE] Switched to AUTO Wall Following (Left / Right / Corridor).");
                break;

            case '2':
                wallMode = MODE_LEFT;
                Serial.println("\n>>> [MODE] Switched to LEFT Wall Following.");
                break;

            case '3':
                wallMode = MODE_RIGHT;
                Serial.println("\n>>> [MODE] Switched to RIGHT Wall Following.");
                break;

            case 't':
                isTrot = !isTrot;
                gaitCtrl.setGait(isTrot ? GAIT_TROT : GAIT_CREEP);
                gaitCtrl.cycleMs = isTrot ? 400 : 800; // 2x speed for both gaits
                gaitCtrl.stepLength = isTrot ? (STEP_LENGTH_START * 1.2f) : STEP_LENGTH_START;
                Serial.printf("\n>>> [GAIT] Switched to %s gait (2x speed %u ms, stride %.1f mm).\n",
                              isTrot ? "TROT" : "CREEP", gaitCtrl.cycleMs, gaitCtrl.stepLength);
                break;

            case 's':
                robotRunning = false;
                gaitCtrl.stop();
                gaitCtrl.standPose(currentTargets);
                servos.write(currentTargets);
                Serial.println("\n>>> [STOP] Emergency STOP applied. Robot standing still.");
                break;

            case 'd': {
                updateSensors();
                char fStr[16], lStr[16], rStr[16];
                if (distF < 60000) snprintf(fStr, sizeof(fStr), "%4u mm", distF); else strcpy(fStr, ">1.2m OPEN");
                if (distL < 60000) snprintf(lStr, sizeof(lStr), "%4u mm", distL); else strcpy(lStr, ">1.2m OPEN");
                if (distR < 60000) snprintf(rStr, sizeof(rStr), "%4u mm", distR); else strcpy(rStr, ">1.2m OPEN");
                Serial.printf("[ToF] LEFT: %s | FRONT: %s | RIGHT: %s\n", lStr, fStr, rStr);
                break;
            }

            case 'h':
            case '?':
                printHelp();
                break;

            default:
                break;
        }
    }
}

// -----------------------------------------------------------------------------
//  Setup
// -----------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n[SYSTEM] Booting Standalone Wall Following Test...");

    // 1. Initialize I2C0 Bus for ToF Sensors
    Wire.begin(I2C0_SDA, I2C0_SCL, 400000);
    delay(50);

    // 2. Initialize ToF Sensors
    initToFSensors();

    // 3. Initialize Servo PWM & Calibrations
    servos.begin();
    loadServoTrims();

    // 4. Initialize Gait Controller (Trot Gait @ 2x Speed, 1.2x Stride Distance)
    gaitCtrl.setGroundDistance(GROUND_DISTANCE_DEFAULT);
    gaitCtrl.setStepHeight(LIFT_HEIGHT_DEFAULT);
    gaitCtrl.setGait(GAIT_TROT);
    gaitCtrl.cycleMs = 400; // 2x speed (400 ms cycle vs default 800 ms)
    gaitCtrl.stepLength = STEP_LENGTH_START * 1.2f; // 1.2x stride distance (60.0 mm vs 50.0 mm)
    gaitCtrl.standPose(currentTargets);
    servos.write(currentTargets);

    // Initial sensor warm-up read
    delay(200);
    updateSensors();

    printHelp();
    gaitCtrl.walkForward();
    robotRunning = true;
    Serial.println("[AUTO-START] Wall following started immediately (not waiting for [SPACE])!");
    Serial.println("[STATUS] If front wall is within 10 cm, robot avoids/turns; otherwise follows wall.");
}

// -----------------------------------------------------------------------------
//  Main 50 Hz Control Loop
// -----------------------------------------------------------------------------
void loop() {
    static unsigned long lastLoopTimeUs = 0;
    static unsigned long lastPrintMs = 0;

    // Maintain strict 50 Hz timing (20 ms period)
    unsigned long nowUs = micros();
    if (nowUs - lastLoopTimeUs < GAIT_LOOP_US) {
        return;
    }
    lastLoopTimeUs = nowUs;

    // 1. Handle Serial Console Input
    handleSerialInput();

    // 2. Poll ToF Sensors
    updateSensors();

    // 3. Wall Following Control Logic
    const char* actionStr = "Standing Still";
    float steer = 0.0f;
    float stride = 1.0f;

    // Classify zone (strict <10mm out-of-range, >160mm open area)
    auto isWall = [](uint16_t d) {
        return (d >= 10 && d <= WALL_OPEN_THRESH_MM);
    };

    bool leftWall   = isWall(distL);
    bool rightWall  = isWall(distR);
    bool frontBlock = (distF >= 10 && distF <= FRONT_OBSTACLE_MM);

    if (robotRunning) {
        // Priority 1: Front Collision Avoidance
        if (frontBlock) {
            stride = 0.5f; // Slow down during avoidance turn
            if (wallMode == MODE_LEFT || (leftWall && !rightWall)) {
                steer = 1.0f; // Turn right away from front wall
                actionStr = "FRONT BLOCKED -> Turning RIGHT";
            } else if (wallMode == MODE_RIGHT || (!leftWall && rightWall)) {
                steer = -1.0f; // Turn left away from front wall
                actionStr = "FRONT BLOCKED -> Turning LEFT";
            } else {
                steer = (distL > distR) ? -1.0f : 1.0f;
                actionStr = (distL > distR) ? "CORNER BLOCKED -> Turning LEFT" : "CORNER BLOCKED -> Turning RIGHT";
            }
        }
        // Priority 2: Closed-Loop Wall Following
        else {
            if (wallMode == MODE_LEFT || (wallMode == MODE_AUTO && leftWall && !rightWall)) {
                if (leftWall) {
                    float err = (float)distL - WALL_TARGET_DIST_MM;
                    steer = -err * WALL_KP; // err < 0 (close) -> +steer (right); err > 0 -> -steer (left)
                    actionStr = (err < 0) ? "Left Wall TOO CLOSE -> Steering Right" : "Left Wall TOO FAR -> Steering Left";
                } else {
                    steer = -0.3f; // Open area on left -> gently curve left to round corner
                    actionStr = "Left Open (>16cm) -> Curving Left to search wall";
                }
            } else if (wallMode == MODE_RIGHT || (wallMode == MODE_AUTO && rightWall && !leftWall)) {
                if (rightWall) {
                    float err = (float)distR - WALL_TARGET_DIST_MM;
                    steer = err * WALL_KP; // err < 0 (close) -> -steer (left); err > 0 -> +steer (right)
                    actionStr = (err < 0) ? "Right Wall TOO CLOSE -> Steering Left" : "Right Wall TOO FAR -> Steering Right";
                } else {
                    steer = 0.3f; // Open area on right -> gently curve right to round corner
                    actionStr = "Right Open (>16cm) -> Curving Right to search wall";
                }
            } else if (wallMode == MODE_AUTO && leftWall && rightWall) {
                float err = (float)distL - (float)distR;
                steer = -err * (WALL_KP * 0.75f);
                actionStr = "Corridor Detected -> Centering between walls";
            } else {
                steer = 0.0f;
                actionStr = "Open Area (>16cm) -> Walking Straight";
            }
        }

        gaitCtrl.steerTarget  = fmaxf(-1.0f, fminf(1.0f, steer));
        gaitCtrl.strideTarget = stride;
        gaitCtrl.liftTarget   = 1.0f;
    } else {
        gaitCtrl.stop();
    }

    // 4. Update Kinematics & Drive Servos at 50 Hz
    gaitCtrl.update(TICK_MS, currentTargets, currentLegInfo);
    servos.write(currentTargets);

    // 5. Periodic ASCII Telemetry Stream (every 250 ms)
    if (millis() - lastPrintMs >= 250) {
        lastPrintMs = millis();

        char fBuf[16], lBuf[16], rBuf[16];
        if (distF < 60000) snprintf(fBuf, sizeof(fBuf), "%3u mm", distF); else strcpy(fBuf, ">1.2m (OPEN)");
        if (distL < 60000) snprintf(lBuf, sizeof(lBuf), "%3u mm", distL); else strcpy(lBuf, ">1.2m (OPEN)");
        if (distR < 60000) snprintf(rBuf, sizeof(rBuf), "%3u mm", distR); else strcpy(rBuf, ">1.2m (OPEN)");

        const char* modeName = (wallMode == MODE_AUTO) ? "AUTO" :
                               (wallMode == MODE_LEFT) ? "LEFT" : "RIGHT";

        Serial.printf("[%s] Mode:%-5s | Stride:%.2f | Steer:%+5.2f | L:%-11s | F:%-11s | R:%-11s | %s\n",
                      robotRunning ? "RUN " : "STOP",
                      modeName,
                      robotRunning ? stride : 0.0f,
                      robotRunning ? gaitCtrl.steerTarget : 0.0f,
                      lBuf, fBuf, rBuf,
                      actionStr);
    }
}
