// =============================================================================
//  test_forward.cpp  –  Standalone Forward Motion Test
//  Robot: EN2533 Zeven Quadruped (ESP32-S3)
// =============================================================================
//  Features:
//    • Dedicated to forward motion only (Zero sensor, Wi-Fi, or WebUI overhead)
//    • 50 Hz Kinematics & FreeRTOS Servo Control Loop
//    • Trot Gait (GAIT_TROT)
//    • 2x Speed (400 ms cycle period)
//    • 1.2x Stride Distance (60.0 mm step length)
//    • Reads Servo Trims saved in NVS Flash
//    • Interactive Serial controls:
//        [SPACE] : Start / Pause walking
//        't'     : Toggle between TROT and CREEP gait
//        '+'/'-' : Increase / decrease walking speed
//        ']'/'[' : Increase / decrease stride length
//        's'     : Stop and stand neutral
//        'h'     : Print help
// =============================================================================

#include <Arduino.h>
#include <Preferences.h>
#include "config.h"
#include "servo_ctrl.h"
#include "kinematics.h"

// -----------------------------------------------------------------------------
//  Controllers & State
// -----------------------------------------------------------------------------
static ServoController servos;
static GaitController  gaitCtrl;
static Preferences     prefs;

static JointTargets currentTargets;
static LegInfo      currentLegInfo[4];

static bool isWalking = true; // Auto-start walking forward
static bool isTrot    = true; // Default Trot gait

// -----------------------------------------------------------------------------
//  Load Servo Trims from NVS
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
//  Serial Help Menu
// -----------------------------------------------------------------------------
void printHelp() {
    Serial.println("\n-------------------------------------------------------");
    Serial.println("  FORWARD MOTION TEST – SERIAL COMMANDS");
    Serial.println("-------------------------------------------------------");
    Serial.println("  [SPACE] : Toggle Start / Pause walking");
    Serial.println("  't'     : Toggle Gait (TROT <-> CREEP)");
    Serial.println("  '+'     : Faster (+50 ms faster cycle)");
    Serial.println("  '-'     : Slower (-50 ms slower cycle)");
    Serial.println("  ']'     : Longer stride (+5 mm)");
    Serial.println("  '['     : Shorter stride (-5 mm)");
    Serial.println("  's'     : Stop and stand still");
    Serial.println("  'h'     : Print this help menu");
    Serial.println("-------------------------------------------------------\n");
}

// -----------------------------------------------------------------------------
//  Interactive Serial Command Handler
// -----------------------------------------------------------------------------
void handleSerialCommands() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        switch (c) {
            case ' ':
                isWalking = !isWalking;
                if (isWalking) {
                    Serial.println("\n>>> [WALK] Resuming forward motion.");
                } else {
                    gaitCtrl.stop();
                    gaitCtrl.standPose(currentTargets);
                    servos.write(currentTargets);
                    Serial.println("\n>>> [PAUSE] Paused. Robot standing in neutral pose.");
                }
                break;

            case 't':
                isTrot = !isTrot;
                gaitCtrl.setGait(isTrot ? GAIT_TROT : GAIT_CREEP);
                gaitCtrl.cycleMs = isTrot ? 400 : 800; // 2x speed (400ms trot / 800ms creep)
                gaitCtrl.stepLength = isTrot ? (STEP_LENGTH_START * 1.2f) : STEP_LENGTH_START;
                Serial.printf("\n>>> [GAIT] Switched to %s (Cycle: %u ms, Stride: %.1f mm)\n",
                              isTrot ? "TROT" : "CREEP", gaitCtrl.cycleMs, gaitCtrl.stepLength);
                break;

            case '+':
            case '=':
                if (gaitCtrl.cycleMs > 250) {
                    gaitCtrl.cycleMs -= 50;
                    Serial.printf("\n>>> [SPEED] Faster! Cycle: %u ms\n", gaitCtrl.cycleMs);
                } else {
                    Serial.println("\n>>> [SPEED] Maximum speed reached (250 ms)!");
                }
                break;

            case '-':
            case '_':
                if (gaitCtrl.cycleMs < 1500) {
                    gaitCtrl.cycleMs += 50;
                    Serial.printf("\n>>> [SPEED] Slower. Cycle: %u ms\n", gaitCtrl.cycleMs);
                }
                break;

            case ']':
                if (gaitCtrl.stepLength < 85.0f) {
                    gaitCtrl.stepLength += 5.0f;
                    Serial.printf("\n>>> [STRIDE] Increased step length: %.1f mm\n", gaitCtrl.stepLength);
                }
                break;

            case '[':
                if (gaitCtrl.stepLength > 20.0f) {
                    gaitCtrl.stepLength -= 5.0f;
                    Serial.printf("\n>>> [STRIDE] Decreased step length: %.1f mm\n", gaitCtrl.stepLength);
                }
                break;

            case 's':
                isWalking = false;
                gaitCtrl.stop();
                gaitCtrl.standPose(currentTargets);
                servos.write(currentTargets);
                Serial.println("\n>>> [STOP] Robot stopped and standing.");
                break;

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
    delay(1500);

    Serial.println("\n=======================================================");
    Serial.println("   EN2533 Zeven Quadruped – Pure Forward Walking Test  ");
    Serial.println("=======================================================");
    Serial.println("Configuration:");
    Serial.println("  • Gait:             TROT (Diagonal leg pairs)");
    Serial.println("  • Speed (2x):       400 ms cycle period (2.5 strides/sec)");
    Serial.println("  • Stride (1.2x):    60.0 mm step length");
    Serial.println("  • Direction:        Straight Forward (Steer = 0.0)");
    Serial.println("  • Control Loop:     50 Hz (20 ms tick)");
    Serial.println("-------------------------------------------------------");

    // 1. Initialize Servos (LEDC PWM)
    servos.begin();

    // 2. Load Calibration Trims
    loadServoTrims();

    // 3. Configure Trot Gait Parameters
    gaitCtrl.setGait(GAIT_TROT);
    gaitCtrl.cycleMs    = 400;                   // 2x speed (400 ms cycle vs 800 ms standard)
    gaitCtrl.stepLength = STEP_LENGTH_START * 1.2f; // 1.2x stride (60.0 mm vs 50.0 mm)
    gaitCtrl.steerTarget  = 0.0f;                // Pure forward (0 steering)
    gaitCtrl.strideTarget = 1.0f;                // Full forward stride
    gaitCtrl.liftTarget   = 1.0f;                // Standard swing clearance

    // 4. Smooth Stand-Up Pose
    Serial.println("[STAND] Moving legs to neutral stand pose...");
    gaitCtrl.standPose(currentTargets);
    servos.write(currentTargets);
    delay(2000); // 2 second pause so user can place the robot on the floor

    printHelp();
    Serial.println(">>> STARTING FORWARD WALKING NOW!\n");
}

// -----------------------------------------------------------------------------
//  Main Loop (Strict 50 Hz Motion Loop)
// -----------------------------------------------------------------------------
void loop() {
    // 1. Handle user keyboard commands from Serial Console
    handleSerialCommands();

    // 2. Strict 50 Hz Kinematics Update Loop (20 ms)
    static uint32_t lastTickMs = 0;
    uint32_t now = millis();
    if (now - lastTickMs < TICK_MS) {
        return;
    }
    lastTickMs = now;

    // 3. Apply Forward Targets
    if (isWalking) {
        gaitCtrl.steerTarget  = 0.0f;
        gaitCtrl.strideTarget = 1.0f;
        gaitCtrl.liftTarget   = 1.0f;
    } else {
        gaitCtrl.stop();
    }

    // 4. Update Kinematics & Output 50 Hz PWM to all 8 leg servos
    gaitCtrl.update(TICK_MS, currentTargets, currentLegInfo);
    servos.write(currentTargets);

    // 5. Periodic Status Print to Serial Monitor (every 1 second)
    static uint32_t lastPrintMs = 0;
    if (now - lastPrintMs >= 1000) {
        lastPrintMs = now;
        if (isWalking) {
            Serial.printf("[STATUS] WALKING FORWARD | Gait: %s | Cycle: %u ms (2x speed) | Stride: %.1f mm\n",
                          isTrot ? "TROT" : "CREEP", gaitCtrl.cycleMs, gaitCtrl.stepLength);
        } else {
            Serial.println("[STATUS] PAUSED / STANDING");
        }
    }
}
