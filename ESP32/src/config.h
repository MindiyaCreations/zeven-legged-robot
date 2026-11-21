// =============================================================================
//  main.cpp  –  ESP32-S3 Quadruped Robot Core Controller   (v2)
//  PlatformIO / Arduino Framework
//
//  v2 changes:
//    - IMU heading hold for straight-line trot walking (manual front/back and
//      the forward phase of junction maneuvers)
//    - Precise IMU spot turns: signed progress, coast prediction, taper,
//      overshoot correction, settle check, automatic yaw-sign detection
//    - RobotCommand text buffer enlarged + zero-initialised everywhere
//    - IMU calibration queued instead of running on the async_tcp task
//    - /api/wall_follow JSON fixed, colour read only while at rest
//  Requires: heading_ctrl.h and the sensors.h gyro fix (imu.gz_dps)
// =============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#include "config.h"
#include "settings.h"
#include "kinematics.h"
#include "servo_ctrl.h"
#include "sensors.h"
#include "web_ui_gz.h"
#include "heading_ctrl.h"

// -----------------------------------------------------------------------------
//  Global Network & Server Objects
// -----------------------------------------------------------------------------
AsyncWebServer    server(WEB_PORT);
AsyncWebSocket    ws("/ws");
WiFiUDP           udpTelemetry;

// UDP Telemetry Target Configuration
IPAddress         g_targetUdpIp(255, 255, 255, 255);
uint16_t          g_targetUdpPort = TELEMETRY_UDP_PORT;
bool              g_hasSpecificUdpTarget = false;

ServoController   servos;
GaitController    gaitCtrl;

// IMU heading control state
YawRateEstimator  g_yawRate;
HeadingHold       g_hold;
TurnProfile       g_turnProfile;
int8_t            g_holdDir = 0;       // 0 = off, +1 = holding while walking forward, -1 = backward
float             g_ctlDt   = 0.02f;   // real servo-loop period (s)

// PID Line-Following Controller State
struct PIDState {
    float kp           = DEFAULT_LINE_KP;
    float ki           = DEFAULT_LINE_KI;
    float kd           = DEFAULT_LINE_KD;
    float max_steering = DEFAULT_LINE_STEER;
    float speed        = DEFAULT_LINE_SPEED;

    float integral     = 0.0f;
    float last_error   = 0.0f;
    float error_mm     = 0.0f;
    bool  on_line      = false;
} pid;

// -----------------------------------------------------------------------------
//  FreeRTOS Inter-Task Communication & Data Structures
// -----------------------------------------------------------------------------

// Runtime control mode
enum class ControlMode : uint8_t {
    STOP              = 0,
    MANUAL            = 1,
    LINE_FOLLOW       = 2, // Smooth PID, no 90 deg turns
    LINE_FOLLOW_90    = 3, // Autonomous line follow WITH 90 deg turn spot turning
    WALL_FOLLOW_AUTO  = 4,
    WALL_FOLLOW_LEFT  = 5,
    WALL_FOLLOW_RIGHT = 6
};
ControlMode currentMode = ControlMode::STOP;

// Robot distance/height controls
float groundDistance = DEFAULT_GROUND_HEIGHT;
float legLiftHeight  = DEFAULT_LIFT_HEIGHT;
unsigned long lastCmdMs = 0;

// Command Types for FreeRTOS Queue
enum class CmdType {
    ACTION,
    U_TURN,
    MODE,
    PARAMS,
    TRIMS,
    GRAB,
    RELEASE,
    ABORT_GRAB,
    STOP,
    READ_COLOR,
    CALIBRATE_IMU,
    RESET_TRIMS,
    APPLY_SETTINGS
};

struct RobotCommand {
    CmdType type;
    char text[24];      // was 16: "follow_wall_right" (17 chars) was being truncated
    struct {
        float kp, ki, kd;
        float stride, ground, lift;
        int cycle_ms;
        float speed;
        bool has_kp, has_ki, has_kd, has_stride, has_ground, has_lift, has_cycle_ms, has_speed;
    } params;
    struct {
        float values[8];
        bool save;
    } trims;
};

// Thread-safe FreeRTOS primitives
static QueueHandle_t     g_cmdQueue  = NULL;
static SemaphoreHandle_t g_wsMutex   = NULL;

volatile bool flag_readColor = false;

JointTargets currentTargets;
LegInfo      currentLegInfo[4];

// Forward Declarations
void resetWallFollowState();

// -----------------------------------------------------------------------------
//  Settings Sync Helper
// -----------------------------------------------------------------------------
void applyAllSettings() {
    pid.kp           = g_settings.line.kp;
    pid.ki           = g_settings.line.ki;
    pid.kd           = g_settings.line.kd;
    pid.max_steering = g_settings.line.max_steer;
    pid.speed        = g_settings.line.speed;

    groundDistance   = g_settings.gait.ground_height;
    legLiftHeight    = g_settings.gait.lift_height;
    gaitCtrl.setGroundDistance(groundDistance);
    gaitCtrl.setStepHeight(legLiftHeight);
    gaitCtrl.stepLength = g_settings.gait.stride;
}

String serializeSettingsJson() {
    JsonDocument doc;
    doc["status"] = "ok";

    JsonObject gait = doc["gait"].to<JsonObject>();
    gait["ground"]   = g_settings.gait.ground_height;
    gait["lift"]     = g_settings.gait.lift_height;
    gait["stride"]   = g_settings.gait.stride;
    gait["cycle_ms"] = gaitCtrl.cycleMs;
    gait["speed"]    = pid.speed / DEFAULT_LINE_SPEED;

    JsonObject line = doc["line"].to<JsonObject>();
    line["kp"]                  = g_settings.line.kp;
    line["ki"]                  = g_settings.line.ki;
    line["kd"]                  = g_settings.line.kd;
    line["max_steer"]           = g_settings.line.max_steer;
    line["speed"]               = g_settings.line.speed;
    line["junction_forward_mm"] = g_settings.line.junction_forward_mm;

    JsonObject wall = doc["wall"].to<JsonObject>();
    wall["kp"]          = g_settings.wall.kp;
    wall["ki"]          = g_settings.wall.ki;
    wall["kd"]          = g_settings.wall.kd;
    wall["max_steer"]   = g_settings.wall.max_steer;
    wall["speed"]       = g_settings.wall.speed;
    wall["target_dist"] = g_settings.wall.target_dist_mm;
    wall["min_dist"]    = g_settings.wall.min_dist_mm;
    wall["max_dist"]    = g_settings.wall.max_dist_mm;

    JsonObject tof = doc["tof"].to<JsonObject>();
    tof["front_offset"] = g_settings.tof.front_offset_mm;
    tof["left_offset"]  = g_settings.tof.left_offset_mm;
    tof["right_offset"] = g_settings.tof.right_offset_mm;
    tof["lpf_alpha"]    = g_settings.tof.lpf_alpha;

    JsonObject gripper = doc["gripper"].to<JsonObject>();
    gripper["home"]    = g_settings.gripper.home_angle;
    gripper["grab"]    = g_settings.gripper.grab_angle;
    gripper["release"] = g_settings.gripper.release_angle;

    JsonArray trims = doc["trims"].to<JsonArray>();
    for (int i = 0; i < 8; i++) {
        trims.add(g_settings.servo_trim[i]);
    }

    JsonObject udp = doc["udp"].to<JsonObject>();
    udp["port"]        = TELEMETRY_UDP_PORT;
    udp["target_ip"]   = g_targetUdpIp.toString();
    udp["target_port"] = g_targetUdpPort;
    udp["is_unicast"]  = g_hasSpecificUdpTarget;

    String out;
    serializeJson(doc, out);
    return out;
}

void sendAllSettingsWs(AsyncWebSocketClient* client = nullptr) {
    String out = serializeSettingsJson();
    if (xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (client && client->status() == WS_CONNECTED && client->canSend()) {
            client->text(out);
        } else {
            for (const auto& c : ws.getClients()) {
                if (c && c->status() == WS_CONNECTED && c->canSend()) {
                    c->text(out);
                }
            }
        }
        xSemaphoreGive(g_wsMutex);
    }
}

// -----------------------------------------------------------------------------
//  Autonomous IMU-Guided Maneuvers (precise turn kinematics)
// -----------------------------------------------------------------------------
enum class ManeuverType : uint8_t {
    NONE = 0,
    TURN_LEFT_90,    // 1. Standalone 90° turn left
    TURN_RIGHT_90,   // 2. Standalone 90° turn right
    TURN_LEFT_LINE,  // 3. Move forward NVS mm -> Turn left 60° -> Lock line with center sensors
    TURN_RIGHT_LINE, // 4. Move forward NVS mm -> Turn right 60° -> Lock line with center sensors
    UTURN_180,       // 5. Standalone U-turn: rotate 180° from IMU
    UTURN_LINE       // 6. U-turn line: rotate 120° from IMU -> Lock line with center sensors
};

enum class ManeuverSubState : uint8_t {
    IDLE = 0,
    FORWARD_MM,    // Move forward junction_forward_mm (with IMU heading hold)
    IMU_TURN,      // Spot pivot turn until IMU yaw reaches angle
    LINE_SEEK      // Continue pivot turn until center sensors (0x18) detect line
};

struct ManeuverController {
    ManeuverType     type           = ManeuverType::NONE;
    ManeuverSubState state          = ManeuverSubState::IDLE;
    float            startYaw       = 0.0f;
    float            targetAngleDeg = 0.0f;
    float            turnDirection  = 0.0f; // -1.0 for Left, +1.0 for Right
    float            forwardMmGoal  = 0.0f;
    unsigned long    stateStartMs   = 0;
    ControlMode      returnMode     = ControlMode::STOP;
    bool             signChecked    = false;

    bool isActive() const { return type != ManeuverType::NONE; }

    void start(ManeuverType m, ControlMode resumeMode = ControlMode::STOP) {
        gaitCtrl.setGait(GAIT_TROT);
        type = m;
        returnMode = resumeMode;
        stateStartMs = millis();
        startYaw = sensors.getYaw();

        signChecked = false;
        g_turnProfile.reset();
        g_yawRate.reset(startYaw);
        g_hold.lock(startYaw);          // keeps learned left/right trim
        g_holdDir = 0;

        switch (m) {
            case ManeuverType::TURN_LEFT_90:
                state = ManeuverSubState::IMU_TURN;
                targetAngleDeg = IMU_TURN_LEFT_90_DEG;
                turnDirection = -1.0f;
                gaitCtrl.strideTarget = 0.0f;
                gaitCtrl.steerTarget  = 0.0f;
                gaitCtrl.turnTarget   = -1.0f;
                gaitCtrl.liftTarget   = 1.0f;
                Serial.println(F("[MANEUVER] Starting Standalone 90° Turn Left (IMU-guided)..."));
                break;

            case ManeuverType::TURN_RIGHT_90:
                state = ManeuverSubState::IMU_TURN;
                targetAngleDeg = IMU_TURN_RIGHT_90_DEG;
                turnDirection = +1.0f;
                gaitCtrl.strideTarget = 0.0f;
                gaitCtrl.steerTarget  = 0.0f;
                gaitCtrl.turnTarget   = +1.0f;
                gaitCtrl.liftTarget   = 1.0f;
                Serial.println(F("[MANEUVER] Starting Standalone 90° Turn Right (IMU-guided)..."));
                break;

            case ManeuverType::TURN_LEFT_LINE:
                state = ManeuverSubState::FORWARD_MM;
                forwardMmGoal = g_settings.line.junction_forward_mm;
                targetAngleDeg = IMU_TURN_LINE_PRE_DEG;
                turnDirection = -1.0f;
                gaitCtrl.resetDistanceWalked();
                gaitCtrl.walkForward();
                Serial.printf("[MANEUVER] Turn Left Line: moving forward %.1f mm from NVS...\n", forwardMmGoal);
                break;

            case ManeuverType::TURN_RIGHT_LINE:
                state = ManeuverSubState::FORWARD_MM;
                forwardMmGoal = g_settings.line.junction_forward_mm;
                targetAngleDeg = IMU_TURN_LINE_PRE_DEG;
                turnDirection = +1.0f;
                gaitCtrl.resetDistanceWalked();
                gaitCtrl.walkForward();
                Serial.printf("[MANEUVER] Turn Right Line: moving forward %.1f mm from NVS...\n", forwardMmGoal);
                break;

            case ManeuverType::UTURN_180:
                state = ManeuverSubState::IMU_TURN;
                targetAngleDeg = IMU_UTURN_DEG;
                turnDirection = -1.0f;
                gaitCtrl.strideTarget = 0.0f;
                gaitCtrl.steerTarget  = 0.0f;
                gaitCtrl.turnTarget   = -1.0f;
                gaitCtrl.liftTarget   = 1.0f;
                Serial.println(F("[MANEUVER] Starting Standalone U-Turn 180° (IMU-guided)..."));
                break;

            case ManeuverType::UTURN_LINE:
                state = ManeuverSubState::IMU_TURN;
                targetAngleDeg = IMU_UTURN_LINE_PRE_DEG;
                turnDirection = -1.0f;
                gaitCtrl.strideTarget = 0.0f;
                gaitCtrl.steerTarget  = 0.0f;
                gaitCtrl.turnTarget   = -1.0f;
                gaitCtrl.liftTarget   = 1.0f;
                Serial.println(F("[MANEUVER] Starting U-Turn Line: 120° from IMU then optical line lock..."));
                break;

            default:
                stop();
                break;
        }
    }

    void stop() {
        type = ManeuverType::NONE;
        state = ManeuverSubState::IDLE;
        gaitCtrl.stop();
        currentMode = returnMode;
    }

    void update(uint8_t irMask, float currentYaw) {
        if (!isActive()) return;
        unsigned long now = millis();

        switch (state) {
            case ManeuverSubState::FORWARD_MM:
                // Walk straight while advancing the junction-forward distance
                gaitCtrl.steerTarget = g_hold.update(currentYaw, g_yawRate.rate, g_ctlDt);

                if (gaitCtrl.getDistanceWalked() >= forwardMmGoal || (now - stateStartMs) >= 4000) {
                    state = ManeuverSubState::IMU_TURN;
                    startYaw = currentYaw; // Reset baseline for turn phase
                    stateStartMs = now;
                    signChecked = false;
                    g_turnProfile.reset();
                    gaitCtrl.strideTarget = 0.0f;
                    gaitCtrl.steerTarget  = 0.0f;
                    gaitCtrl.turnTarget   = turnDirection;
                    gaitCtrl.liftTarget   = 1.0f;
                    Serial.printf("[MANEUVER] Fwd done (%.1fmm). Starting %s turn for %.1f deg...\n",
                                  gaitCtrl.getDistanceWalked(),
                                  (turnDirection < 0 ? "Left" : "Right"), targetAngleDeg);
                }
                break;

            case ManeuverSubState::IMU_TURN: {
                const bool lineType = (type == ManeuverType::TURN_LEFT_LINE ||
                                       type == ManeuverType::TURN_RIGHT_LINE ||
                                       type == ManeuverType::UTURN_LINE);
                const unsigned long timeoutMs = 4000UL + (unsigned long)(targetAngleDeg * 50.0f);

                // Auto-detect inverted yaw sign (IMU mounting) once the robot has clearly rotated
                if (!signChecked && (now - stateStartMs) > 800) {
                    float raw = currentYaw - startYaw;
                    if (fabsf(raw) > 12.0f) {
                        signChecked = true;
                        if (raw * g_yawRightSign * turnDirection < 0.0f) {
                            g_yawRightSign = -g_yawRightSign;
                            Serial.printf("[MANEUVER] Yaw sign was inverted -> g_yawRightSign = %+.0f. "
                                          "Hard-code: #define YAW_RIGHT_SIGN %+.1ff\n",
                                          g_yawRightSign, g_yawRightSign);
                        }
                    }
                }

                // Signed progress toward the goal (rotation the wrong way is NOT progress)
                const float progress = (currentYaw - startYaw) * g_yawRightSign * turnDirection;
                const float rateDir  = g_yawRate.rate * g_yawRightSign * turnDirection;

                gaitCtrl.strideTarget = 0.0f;
                gaitCtrl.steerTarget  = 0.0f;   // clear stale steer from line/wall follow
                gaitCtrl.liftTarget   = 1.0f;

                if (lineType) {
                    // Full rate; the optical line lock finishes the maneuver
                    gaitCtrl.turnTarget = turnDirection;
                    if (progress >= targetAngleDeg || (now - stateStartMs) >= timeoutMs) {
                        state = ManeuverSubState::LINE_SEEK;
                        stateStartMs = now;
                        Serial.printf("[MANEUVER] Pre-turn %.1f° reached. Turning until center sensor on line...\n", progress);
                    }
                } else {
                    bool settled = false;
                    float cmd = g_turnProfile.update(progress, targetAngleDeg, rateDir,
                                                     fabsf(gaitCtrl.turnScale), now, settled);
                    gaitCtrl.turnTarget = turnDirection * cmd;

                    if (settled || (now - stateStartMs) >= timeoutMs) {
                        Serial.printf("[MANEUVER] Done: turned %.1f deg (target %.1f, err %.1f)%s\n",
                                      progress, targetAngleDeg, targetAngleDeg - progress,
                                      settled ? "" : " [TIMEOUT]");
                        type = ManeuverType::NONE;
                        state = ManeuverSubState::IDLE;
                        currentMode = returnMode;
                        if (currentMode == ControlMode::STOP) {
                            gaitCtrl.stop();
                        } else {
                            gaitCtrl.walkForward();
                            g_hold.lock(currentYaw);
                        }
                    }
                }
                break;
            }

            case ManeuverSubState::LINE_SEEK:
                gaitCtrl.strideTarget = 0.0f;
                gaitCtrl.steerTarget  = 0.0f;
                gaitCtrl.turnTarget   = turnDirection;
                gaitCtrl.liftTarget   = 1.0f;

                // Center sensors S4 (bit 4, 0x10) or S5 (bit 3, 0x08) -> bitmask 0x18
                if ((irMask & 0x18) != 0 || (now - stateStartMs) >= 4000) {
                    Serial.println(F("[MANEUVER] Center sensors (S4/S5) locked onto line! Maneuver complete."));
                    type = ManeuverType::NONE;
                    state = ManeuverSubState::IDLE;
                    pid.integral = 0.0f;
                    pid.last_error = 0.0f;
                    currentMode = returnMode;
                    if (currentMode == ControlMode::STOP) {
                        gaitCtrl.stop();
                    } else {
                        gaitCtrl.walkForward();
                    }
                }
                break;

            default:
                break;
        }
    }
};

static ManeuverController g_maneuver;

// -----------------------------------------------------------------------------
//  Command Processor (Runs inside the main loop via updateServos)
// -----------------------------------------------------------------------------
void processCommand(const RobotCommand &cmd) {
    switch (cmd.type) {
        case CmdType::ACTION: {
            const int8_t prevHold = g_holdDir;
            g_holdDir = 0;

            if (strcmp(cmd.text, "front") == 0 || strcmp(cmd.text, "fwd") == 0) {
                currentMode = ControlMode::MANUAL;
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.walkForward();
                if (prevHold != +1) g_hold.lock(sensors.getYaw());   // lock heading on start
                g_holdDir = +1;
            } else if (strcmp(cmd.text, "back") == 0 || strcmp(cmd.text, "bwd") == 0) {
                currentMode = ControlMode::MANUAL;
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.walkBackward();
                if (prevHold != -1) g_hold.lock(sensors.getYaw());
                g_holdDir = -1;
            } else if (strcmp(cmd.text, "turn_left") == 0 || strcmp(cmd.text, "left_90") == 0) {
                g_maneuver.start(ManeuverType::TURN_LEFT_90, ControlMode::STOP);
            } else if (strcmp(cmd.text, "turn_right") == 0 || strcmp(cmd.text, "right_90") == 0) {
                g_maneuver.start(ManeuverType::TURN_RIGHT_90, ControlMode::STOP);
            } else if (strcmp(cmd.text, "turn_left_line") == 0) {
                g_maneuver.start(ManeuverType::TURN_LEFT_LINE, ControlMode::STOP);
            } else if (strcmp(cmd.text, "turn_right_line") == 0) {
                g_maneuver.start(ManeuverType::TURN_RIGHT_LINE, ControlMode::STOP);
            } else if (strcmp(cmd.text, "left") == 0) {
                currentMode = ControlMode::MANUAL;
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.turnLeft();
            } else if (strcmp(cmd.text, "right") == 0) {
                currentMode = ControlMode::MANUAL;
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.turnRight();
            } else if (strcmp(cmd.text, "uturn_line") == 0) {
                g_maneuver.start(ManeuverType::UTURN_LINE, ControlMode::STOP);
            } else if (strcmp(cmd.text, "uturn") == 0) {
                g_maneuver.start(ManeuverType::UTURN_180, ControlMode::STOP);
            } else {
                g_maneuver.stop();
                currentMode = ControlMode::STOP;
                gaitCtrl.stop();
                gaitCtrl.standPose(currentTargets);
                servos.write(currentTargets);
            }
            lastCmdMs = millis();
            break;
        }

        case CmdType::U_TURN:
            g_holdDir = 0;
            g_maneuver.start(ManeuverType::UTURN_180, ControlMode::STOP);
            lastCmdMs = millis();
            break;

        case CmdType::MODE:
            g_holdDir = 0;
            if (strcmp(cmd.text, "follow_line") == 0) {
                currentMode = ControlMode::LINE_FOLLOW;
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "follow_line_90") == 0) {
                currentMode = ControlMode::LINE_FOLLOW_90;
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "follow_wall_auto") == 0 || strcmp(cmd.text, "follow_wall") == 0) {
                currentMode = ControlMode::WALL_FOLLOW_AUTO;
                resetWallFollowState();
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.stepLength = g_settings.gait.stride;
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "follow_wall_left") == 0) {
                currentMode = ControlMode::WALL_FOLLOW_LEFT;
                resetWallFollowState();
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.stepLength = g_settings.gait.stride;
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "follow_wall_right") == 0) {
                currentMode = ControlMode::WALL_FOLLOW_RIGHT;
                resetWallFollowState();
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.stepLength = g_settings.gait.stride;
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "trot") == 0) {
                gaitCtrl.setGait(GAIT_TROT);
            } else if (strcmp(cmd.text, "creep") == 0) {
                gaitCtrl.setGait(GAIT_CREEP);
            } else if (strcmp(cmd.text, "walk") == 0) {
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.walkForward();
            }
            lastCmdMs = millis();
            break;

        case CmdType::PARAMS:
            if (cmd.params.has_kp) pid.kp = cmd.params.kp;
            if (cmd.params.has_ki) pid.ki = cmd.params.ki;
            if (cmd.params.has_kd) pid.kd = cmd.params.kd;
            if (cmd.params.has_stride) gaitCtrl.stepLength = cmd.params.stride;
            if (cmd.params.has_ground) {
                groundDistance = cmd.params.ground;
                gaitCtrl.setGroundDistance(groundDistance);
            }
            if (cmd.params.has_lift) {
                legLiftHeight = cmd.params.lift;
                gaitCtrl.setStepHeight(legLiftHeight);
            }
            if (cmd.params.has_cycle_ms) gaitCtrl.cycleMs = cmd.params.cycle_ms;
            if (cmd.params.has_speed) {
                pid.speed = cmd.params.speed * DEFAULT_LINE_SPEED;
            }
            break;

        case CmdType::TRIMS:
            for (int i = 0; i < 8; i++) {
                servos.servoTrim[i] = cmd.trims.values[i];
            }
            if (cmd.trims.save) {
                g_settings.saveTrims();
            }
            servos.write(currentTargets);
            lastCmdMs = millis();
            break;

        case CmdType::GRAB:
            if (!gaitCtrl.grabBusy()) {
                if (gaitCtrl.robotAtRest()) {
                    gaitCtrl.startGrab();
                } else {
                    g_holdDir = 0;
                    currentMode = ControlMode::STOP;
                    gaitCtrl.stop();
                }
            }
            lastCmdMs = millis();
            break;

        case CmdType::RELEASE:
            if (!gaitCtrl.grabBusy()) {
                if (gaitCtrl.robotAtRest()) {
                    gaitCtrl.startRelease();
                } else {
                    g_holdDir = 0;
                    currentMode = ControlMode::STOP;
                    gaitCtrl.stop();
                }
            }
            lastCmdMs = millis();
            break;

        case CmdType::ABORT_GRAB:
            gaitCtrl.abortGrab();
            lastCmdMs = millis();
            break;

        case CmdType::STOP:
            g_holdDir = 0;
            g_maneuver.stop();
            currentMode = ControlMode::STOP;
            if (gaitCtrl.grabBusy()) {
                gaitCtrl.abortGrab();
            } else {
                gaitCtrl.stop();
                gaitCtrl.standPose(currentTargets);
                servos.write(currentTargets);
            }
            lastCmdMs = millis();
            break;

        case CmdType::READ_COLOR:
            flag_readColor = true;
            break;

        case CmdType::CALIBRATE_IMU:
            sensors.calibrateIMU(100);
            g_yawRate.reset(sensors.getYaw());
            if (g_holdDir != 0) g_hold.lock(sensors.getYaw());
            break;

        case CmdType::RESET_TRIMS:
            for (int i = 0; i < 8; i++) {
                servos.servoTrim[i] = 0.0f;
            }
            g_settings.saveTrims();
            gaitCtrl.standPose(currentTargets);
            servos.write(currentTargets);
            sendAllSettingsWs();
            lastCmdMs = millis();
            break;

        case CmdType::APPLY_SETTINGS:
            applyAllSettings();
            break;
    }
}

// -----------------------------------------------------------------------------
//  Line Following Controllers (With and Without 90° Junctions)
// -----------------------------------------------------------------------------
void executeLineFollow(bool handle90Turns) {
    float err = (float)sensors.line.error_mm;
    uint8_t irMask = sensors.line.raw_mask;
    (void)irMask;
    JunctionType junc = sensors.line.junction;
    bool onLine = sensors.line.on_line;

    // Mode A: Standard Line Follow WITHOUT 90° turns (Smooth curves)
    if (!handle90Turns) {
        if (!onLine) {
            gaitCtrl.strideTarget = 0.4f;
            gaitCtrl.liftTarget   = 1.0f;
        } else {
            float steering = g_settings.line.kp * err;
            float maxSteer = g_settings.line.max_steer;
            gaitCtrl.steerTarget  = fmaxf(-maxSteer, fminf(maxSteer, steering));
            gaitCtrl.strideTarget = 1.0f;
            gaitCtrl.turnTarget   = 0.0f;
            gaitCtrl.liftTarget   = 1.0f;
        }
        return;
    }

    // Mode B: Autonomous Line Follow WITH 90° Junction Handling
    if (junc == JunctionType::LEFT_TURN || junc == JunctionType::T_JUNCTION) {
        Serial.println(F("[LINE 90] Detected Left/T Junction -> Initiating Turn Left Line maneuver"));
        g_maneuver.start(ManeuverType::TURN_LEFT_LINE, ControlMode::LINE_FOLLOW_90);
        return;
    } else if (junc == JunctionType::RIGHT_TURN) {
        Serial.println(F("[LINE 90] Detected Right Junction -> Initiating Turn Right Line maneuver"));
        g_maneuver.start(ManeuverType::TURN_RIGHT_LINE, ControlMode::LINE_FOLLOW_90);
        return;
    }

    // Normal tracking PID when on line
    if (onLine) {
        float steering = g_settings.line.kp * err;
        float maxSteer = g_settings.line.max_steer;
        gaitCtrl.steerTarget  = fmaxf(-maxSteer, fminf(maxSteer, steering));
        gaitCtrl.strideTarget = 1.0f;
        gaitCtrl.turnTarget   = 0.0f;
        gaitCtrl.liftTarget   = 1.0f;
    } else {
        gaitCtrl.strideTarget = 0.5f;
    }
}

// -----------------------------------------------------------------------------
//  Wall Following Controller with Gap Rejection & IMU Heading Hold
// -----------------------------------------------------------------------------
static float s_wallTargetYaw = 0.0f;
static bool  s_wallImuLocked = false;
static float s_wallPrevErr   = 0.0f;
static float s_wallIntegral  = 0.0f;

void resetWallFollowState() {
    s_wallTargetYaw = sensors.getYaw();
    s_wallImuLocked = false;
    s_wallPrevErr   = 0.0f;
    s_wallIntegral  = 0.0f;
}

void executeWallFollow(ControlMode mode) {
    uint16_t dF_raw  = sensors.tof.front_raw_mm;
    uint16_t dF_lpf  = sensors.tof.front_lpf_mm;
    uint16_t dL_wall = sensors.tof.left_wall_mm;
    uint16_t dR_wall = sensors.tof.right_wall_mm;

    const float targetWall = g_settings.wall.target_dist_mm;
    const float kp         = g_settings.wall.kp;
    const float ki         = g_settings.wall.ki;
    const float kd         = g_settings.wall.kd;
    const float maxSteer   = g_settings.wall.max_steer;

    bool leftHasWall  = (dL_wall != 0xFFFF);
    bool rightHasWall = (dR_wall != 0xFFFF);
    bool frontObstacle = (dF_raw >= 10 && dF_raw <= WALL_FRONT_OBSTACLE_MM) ||
                         (dF_lpf >= 10 && dF_lpf <= WALL_FRONT_OBSTACLE_MM);

    float steer  = 0.0f;
    float stride = 1.0f;

    if (frontObstacle) {
        if (mode == ControlMode::WALL_FOLLOW_LEFT || (leftHasWall && !rightHasWall)) {
            steer = maxSteer;
        } else if (mode == ControlMode::WALL_FOLLOW_RIGHT || (!leftHasWall && rightHasWall)) {
            steer = -maxSteer;
        } else {
            steer = (sensors.tof.left_raw_mm > sensors.tof.right_raw_mm) ? -maxSteer : maxSteer;
        }
        stride = 0.4f;
        s_wallImuLocked = false;
    } else if (!leftHasWall && !rightHasWall) {
        // Both walls absent: hold heading with the IMU
        if (!s_wallImuLocked) {
            s_wallTargetYaw = sensors.getYaw();
            s_wallImuLocked = true;
            s_wallIntegral  = 0.0f;
            s_wallPrevErr   = 0.0f;
            Serial.printf("[WALL] Both walls absent -> Locking IMU heading hold at yaw = %.1f°\n", s_wallTargetYaw);
        }

        float currentYaw = sensors.getYaw();
        float yawDiff = currentYaw - s_wallTargetYaw;
        while (yawDiff > 180.0f)  yawDiff -= 360.0f;
        while (yawDiff < -180.0f) yawDiff += 360.0f;

        // Sign-corrected: yawDiff * g_yawRightSign > 0 means drifted RIGHT -> steer left
        steer  = -WALL_IMU_KP * yawDiff * g_yawRightSign;
        stride = 1.0f;
    } else {
        s_wallImuLocked = false;
        s_wallTargetYaw = sensors.getYaw();

        float err = 0.0f;
        if (mode == ControlMode::WALL_FOLLOW_LEFT ||
           (mode == ControlMode::WALL_FOLLOW_AUTO && leftHasWall && !rightHasWall)) {
            if (leftHasWall) {
                err = (float)dL_wall - targetWall;
                s_wallIntegral = constrain(s_wallIntegral + err * 0.02f, -50.0f, 50.0f);
                float deriv = (err - s_wallPrevErr) / 0.02f;
                s_wallPrevErr = err;
                steer = -(err * kp + s_wallIntegral * ki + deriv * kd);
            } else {
                steer = -0.2f;
            }
        } else if (mode == ControlMode::WALL_FOLLOW_RIGHT ||
                  (mode == ControlMode::WALL_FOLLOW_AUTO && rightHasWall && !leftHasWall)) {
            if (rightHasWall) {
                err = (float)dR_wall - targetWall;
                s_wallIntegral = constrain(s_wallIntegral + err * 0.02f, -50.0f, 50.0f);
                float deriv = (err - s_wallPrevErr) / 0.02f;
                s_wallPrevErr = err;
                steer = (err * kp + s_wallIntegral * ki + deriv * kd);
            } else {
                steer = 0.2f;
            }
        } else if (mode == ControlMode::WALL_FOLLOW_AUTO && leftHasWall && rightHasWall) {
            err = (float)dL_wall - (float)dR_wall;
            s_wallIntegral = constrain(s_wallIntegral + err * 0.02f, -50.0f, 50.0f);
            float deriv = (err - s_wallPrevErr) / 0.02f;
            s_wallPrevErr = err;
            steer = -(err * (kp * 0.75f) + s_wallIntegral * ki + deriv * kd);
        }
        stride = 1.0f;
    }

    gaitCtrl.steerTarget  = fmaxf(-maxSteer, fminf(maxSteer, steer));
    gaitCtrl.strideTarget = stride;
    gaitCtrl.turnTarget   = 0.0f;
    gaitCtrl.liftTarget   = 1.0f;
}

// -----------------------------------------------------------------------------
//  Subsystem Update Handlers (Single-Loop Cooperative Execution)
// -----------------------------------------------------------------------------

// 1. 500 Hz IMU Acquisition & Kalman Yaw Heading Integration
inline void updateIMU() {
    sensors.updateIMU();
}

// 2. 30 Hz Sensors (Yahboom 8-Ch Line Tracker on I2C1 + 3x Laser ToF Array on I2C0)
void updateSensors() {
    sensors.updateLine();
    sensors.updateToF();
    pid.on_line  = sensors.line.on_line;
    pid.error_mm = (float)sensors.line.error_mm;

    // On-demand color sensor read. It blocks ~1 s (and the IMU integration with it),
    // so only run it while the robot is standing still.
    if (flag_readColor && gaitCtrl.robotAtRest()) {
        flag_readColor = false;
        sensors.readColor();
        Serial.printf("[COLOR] S1 (GPIO 9/11): %u (R:%u G:%u B:%u | dark:%u) | S2 (GPIO 10/3): %u (R:%u G:%u B:%u | dark:%u)\n",
                      sensors.color.s1.color_id, sensors.color.s1.r, sensors.color.s1.g, sensors.color.s1.b, sensors.color.s1.dark,
                      sensors.color.s2.color_id, sensors.color.s2.r, sensors.color.s2.g, sensors.color.s2.b, sensors.color.s2.dark);
    }
}

// 3. 50 Hz Servo Motors, Gait Kinematics & Closed-Loop Steering
void updateServos() {
    // Real control period (loop jitter safe) + yaw rate estimate
    static uint32_t lastCtlUs = 0;
    uint32_t nowCtlUs = micros();
    g_ctlDt = lastCtlUs ? constrain((float)(nowCtlUs - lastCtlUs) * 1e-6f, 0.005f, 0.1f) : 0.02f;
    lastCtlUs = nowCtlUs;
    g_yawRate.update(sensors.getYaw(), g_ctlDt);

    // A. Process queued commands from REST / WebSocket
    RobotCommand cmd;
    while (xQueueReceive(g_cmdQueue, &cmd, 0) == pdTRUE) {
        processCommand(cmd);
    }

    // B. Closed-Loop Autonomous Maneuvers & Steering
    if (g_maneuver.isActive()) {
        g_maneuver.update(sensors.line.raw_mask, sensors.getYaw());
    } else if (currentMode == ControlMode::MANUAL && g_holdDir != 0) {
        // IMU heading hold. Steering is mirrored when walking backward
        // (the left/right stride difference flips the rotation direction).
        gaitCtrl.steerTarget = (float)g_holdDir * g_hold.update(sensors.getYaw(), g_yawRate.rate, g_ctlDt);
    } else if (currentMode == ControlMode::LINE_FOLLOW) {
        executeLineFollow(false); // WITHOUT 90° turns
    } else if (currentMode == ControlMode::LINE_FOLLOW_90) {
        executeLineFollow(true);  // WITH 90° turns
    } else if (currentMode == ControlMode::WALL_FOLLOW_AUTO ||
               currentMode == ControlMode::WALL_FOLLOW_LEFT ||
               currentMode == ControlMode::WALL_FOLLOW_RIGHT) {
        executeWallFollow(currentMode);
    } else if (currentMode == ControlMode::STOP) {
        if (!gaitCtrl.grabBusy()) {
            gaitCtrl.stop();
        }
    }

    // C. Update kinematics & drive hardware servos
    gaitCtrl.update(CONTROL_LOOP_MS, currentTargets, currentLegInfo);
    servos.write(currentTargets);
}

// -----------------------------------------------------------------------------
//  Compact Binary Telemetry Packet (zero heap overhead)
// -----------------------------------------------------------------------------
struct __attribute__((packed)) BinaryTelemetryPacket {
    uint8_t  magic;             // 0xAA (1 byte)
    uint8_t  type;              // 0x01 = telemetry (1 byte)
    int16_t  angles[8];         // 0.1 deg precision (-1800..+1800) -> 16 bytes
    int16_t  grabDeg;           // 0.1 deg precision                -> 2 bytes
    uint8_t  grabState;         // 0..6                             -> 1 byte
    uint8_t  irMask;            // 8-bit tracking sensor mask       -> 1 byte
    int16_t  line_err;          // 0.1 mm precision                 -> 2 bytes
    uint8_t  junction;          // 0..4 (JunctionType enum)         -> 1 byte
    uint16_t tofRawMm[3];       // Front, Left, Right raw mm        -> 6 bytes
    uint16_t tofLpfMm[3];       // Front, Left, Right LPF mm        -> 6 bytes
    int16_t  ax, ay, az;        // mg (-2000..+2000)                -> 6 bytes
    int16_t  gx, gy, gz;        // mdeg/s (saturated at +-32767)    -> 6 bytes
    int16_t  pitch_deg;         // deg (-180..+180)                 -> 2 bytes
    int16_t  roll_deg;          // deg (-180..+180)                 -> 2 bytes
    int16_t  yaw_deg;           // 0.1 deg continuous yaw heading   -> 2 bytes
    uint8_t  colorId;           // Sensor 1: 0=Red, 1=Green, 2=Blue -> 1 byte
    uint16_t colorRgb[3];       // Sensor 1: R, G, B intensities    -> 6 bytes
    uint8_t  color2Id;          // Sensor 2: 0=Red, 1=Green, 2=Blue -> 1 byte
    uint16_t color2Rgb[3];      // Sensor 2: R, G, B intensities    -> 6 bytes
    uint8_t  ctrlMode;          // ControlMode enum                 -> 1 byte
};

// 4. 10 Hz Telemetry Broadcast (Raw Binary UDP Port 8888 & WebSocket /ws)
void updateTelemetry() {
    // A. Check for incoming UDP registration/ping packets
    int packetSize = udpTelemetry.parsePacket();
    if (packetSize > 0) {
        char rxBuf[32];
        int len = udpTelemetry.read(rxBuf, sizeof(rxBuf) - 1);
        if (len > 0) {
            rxBuf[len] = '\0';
            g_targetUdpIp = udpTelemetry.remoteIP();
            g_targetUdpPort = udpTelemetry.remotePort();
            g_hasSpecificUdpTarget = true;
            Serial.printf("[UDP] Telemetry client auto-registered from %s:%u (payload: %s)\n",
                          g_targetUdpIp.toString().c_str(), g_targetUdpPort, rxBuf);
        }
    }

    // B. Build binary packet directly from sensors & servos
    BinaryTelemetryPacket pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic = 0xAA;
    pkt.type  = 0x01;

    for (int i = 0; i < 8; i++) {
        pkt.angles[i] = (int16_t)roundf(servos.lastDeg(i) * 10.0f);
    }
    pkt.grabDeg     = (int16_t)roundf(servos.lastDeg(CH_GRAB) * 10.0f);
    pkt.grabState   = (uint8_t)gaitCtrl.grabState;
    pkt.irMask      = sensors.line.raw_mask;
    pkt.line_err    = (int16_t)roundf(sensors.line.error_mm * 10.0f);
    pkt.junction    = (uint8_t)sensors.line.junction;

    pkt.tofRawMm[0] = sensors.tof.front_raw_mm;
    pkt.tofRawMm[1] = sensors.tof.left_raw_mm;
    pkt.tofRawMm[2] = sensors.tof.right_raw_mm;

    pkt.tofLpfMm[0] = sensors.tof.front_lpf_mm;
    pkt.tofLpfMm[1] = sensors.tof.left_lpf_mm;
    pkt.tofLpfMm[2] = sensors.tof.right_lpf_mm;

    pkt.ax          = sensors.imu.ax;
    pkt.ay          = sensors.imu.ay;
    pkt.az          = sensors.imu.az;
    pkt.gx          = sensors.imu.gx;
    pkt.gy          = sensors.imu.gy;
    pkt.gz          = sensors.imu.gz;

    pkt.pitch_deg   = sensors.imu.pitch_deg;
    pkt.roll_deg    = sensors.imu.roll_deg;
    pkt.yaw_deg     = (int16_t)roundf(sensors.imu.yaw_deg * 10.0f);

    pkt.colorId      = sensors.color.s1.color_id;
    pkt.colorRgb[0]  = sensors.color.s1.r;
    pkt.colorRgb[1]  = sensors.color.s1.g;
    pkt.colorRgb[2]  = sensors.color.s1.b;

    pkt.color2Id     = sensors.color.s2.color_id;
    pkt.color2Rgb[0] = sensors.color.s2.r;
    pkt.color2Rgb[1] = sensors.color.s2.g;
    pkt.color2Rgb[2] = sensors.color.s2.b;

    pkt.ctrlMode     = (uint8_t)currentMode;

    // C. Send over UDP (Broadcast or registered unicast IP)
    IPAddress destIp = g_hasSpecificUdpTarget
        ? g_targetUdpIp
        : (WiFi.status() == WL_CONNECTED ? WiFi.broadcastIP() : IPAddress(192, 168, 4, 255));

    udpTelemetry.beginPacket(destIp, g_targetUdpPort);
    udpTelemetry.write((const uint8_t*)&pkt, sizeof(pkt));
    udpTelemetry.endPacket();

    // D. Also push to connected WebSocket clients
    if (ws.count() > 0) {
        if (xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            for (const auto& client : ws.getClients()) {
                if (client && client->status() == WS_CONNECTED && client->canSend()) {
                    client->binary((uint8_t*)&pkt, sizeof(pkt));
                }
            }
            xSemaphoreGive(g_wsMutex);
        }
    }
}

// -----------------------------------------------------------------------------
//  WebSocket Command Handler
// -----------------------------------------------------------------------------
void handleWebSocketMessage(void* arg, uint8_t* data, size_t len) {
    AwsFrameInfo* info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, (const char*)data, len);
        if (err) return;

        const char* cmd = doc["cmd"] | "";

        RobotCommand rcmd;
        memset(&rcmd, 0, sizeof(rcmd));

        if (strcmp(cmd, "uturn") == 0) {
            rcmd.type = CmdType::U_TURN;
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "action") == 0) {
            rcmd.type = CmdType::ACTION;
            strncpy(rcmd.text, doc["action"] | "stop", sizeof(rcmd.text) - 1);
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "mode") == 0) {
            rcmd.type = CmdType::MODE;
            strncpy(rcmd.text, doc["mode"] | "", sizeof(rcmd.text) - 1);
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "params") == 0) {
            rcmd.type = CmdType::PARAMS;
            if (!doc["kp"].isNull())       { rcmd.params.kp = doc["kp"]; rcmd.params.has_kp = true; }
            if (!doc["ki"].isNull())       { rcmd.params.ki = doc["ki"]; rcmd.params.has_ki = true; }
            if (!doc["kd"].isNull())       { rcmd.params.kd = doc["kd"]; rcmd.params.has_kd = true; }
            if (!doc["stride"].isNull())   { rcmd.params.stride = constrain((float)doc["stride"], STRIDE_MIN, STRIDE_MAX); rcmd.params.has_stride = true; }
            if (!doc["ground"].isNull())   { rcmd.params.ground = constrain((float)doc["ground"], GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX); rcmd.params.has_ground = true; }
            if (!doc["lift"].isNull())     { rcmd.params.lift = constrain((float)doc["lift"], LIFT_HEIGHT_MIN, LIFT_HEIGHT_MAX); rcmd.params.has_lift = true; }
            if (!doc["cycle_ms"].isNull()) { rcmd.params.cycle_ms = constrain((int)doc["cycle_ms"], 240, 4000); rcmd.params.has_cycle_ms = true; }
            if (!doc["speed"].isNull())    { rcmd.params.speed = (float)doc["speed"]; rcmd.params.has_speed = true; }
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "get_settings") == 0) {
            sendAllSettingsWs();
        }
        else if (strcmp(cmd, "save_all") == 0) {
            g_settings.saveAll();
            sendAllSettingsWs();
        }
        else if (strcmp(cmd, "reload_all") == 0) {
            g_settings.loadAll();
            rcmd.type = CmdType::APPLY_SETTINGS;
            xQueueSend(g_cmdQueue, &rcmd, 0);
            sendAllSettingsWs();
        }
        else if (strcmp(cmd, "factory_reset") == 0) {
            g_settings.resetToFactory();
            rcmd.type = CmdType::APPLY_SETTINGS;
            xQueueSend(g_cmdQueue, &rcmd, 0);
            sendAllSettingsWs();
        }
        else if (strcmp(cmd, "set_gait") == 0) {
            if (!doc["ground"].isNull()) g_settings.gait.ground_height = constrain((float)doc["ground"], GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX);
            if (!doc["lift"].isNull())   g_settings.gait.lift_height   = constrain((float)doc["lift"], LIFT_HEIGHT_MIN, LIFT_HEIGHT_MAX);
            if (!doc["stride"].isNull()) g_settings.gait.stride        = constrain((float)doc["stride"], STRIDE_MIN, STRIDE_MAX);
            if (doc["save"] | false) g_settings.saveGait();
            rcmd.type = CmdType::APPLY_SETTINGS;
            xQueueSend(g_cmdQueue, &rcmd, 0);
            sendAllSettingsWs();
        }
        else if (strcmp(cmd, "set_line_pid") == 0) {
            if (!doc["kp"].isNull())        g_settings.line.kp        = doc["kp"];
            if (!doc["ki"].isNull())        g_settings.line.ki        = doc["ki"];
            if (!doc["kd"].isNull())        g_settings.line.kd        = doc["kd"];
            if (!doc["max_steer"].isNull()) g_settings.line.max_steer = doc["max_steer"];
            if (!doc["speed"].isNull())     g_settings.line.speed     = doc["speed"];
            if (!doc["junction_forward_mm"].isNull()) g_settings.line.junction_forward_mm = constrain((float)doc["junction_forward_mm"], 0.0f, 300.0f);
            else if (!doc["junc_fwd"].isNull())       g_settings.line.junction_forward_mm = constrain((float)doc["junc_fwd"], 0.0f, 300.0f);
            if (doc["save"] | false) g_settings.saveLine();
            rcmd.type = CmdType::APPLY_SETTINGS;
            xQueueSend(g_cmdQueue, &rcmd, 0);
            sendAllSettingsWs();
        }
        else if (strcmp(cmd, "set_wall_pid") == 0) {
            if (!doc["kp"].isNull())          g_settings.wall.kp             = doc["kp"];
            if (!doc["ki"].isNull())          g_settings.wall.ki             = doc["ki"];
            if (!doc["kd"].isNull())          g_settings.wall.kd             = doc["kd"];
            if (!doc["max_steer"].isNull())   g_settings.wall.max_steer      = doc["max_steer"];
            if (!doc["speed"].isNull())       g_settings.wall.speed          = doc["speed"];
            if (!doc["target_dist"].isNull()) g_settings.wall.target_dist_mm = constrain((float)doc["target_dist"], 30.0f, 300.0f);
            else if (!doc["target"].isNull()) g_settings.wall.target_dist_mm = constrain((float)doc["target"], 30.0f, 300.0f);
            if (!doc["min_dist"].isNull())    g_settings.wall.min_dist_mm    = constrain((float)doc["min_dist"], 10.0f, 300.0f);
            if (!doc["max_dist"].isNull())    g_settings.wall.max_dist_mm    = constrain((float)doc["max_dist"], 30.0f, 600.0f);
            if (doc["save"] | false) g_settings.saveWall();
            rcmd.type = CmdType::APPLY_SETTINGS;
            xQueueSend(g_cmdQueue, &rcmd, 0);
            sendAllSettingsWs();
        }
        else if (strcmp(cmd, "set_tof_cal") == 0) {
            if (!doc["front_offset"].isNull()) g_settings.tof.front_offset_mm = constrain((int16_t)doc["front_offset"], (int16_t)-300, (int16_t)300);
            if (!doc["left_offset"].isNull())  g_settings.tof.left_offset_mm  = constrain((int16_t)doc["left_offset"], (int16_t)-300, (int16_t)300);
            if (!doc["right_offset"].isNull()) g_settings.tof.right_offset_mm = constrain((int16_t)doc["right_offset"], (int16_t)-300, (int16_t)300);
            if (!doc["lpf_alpha"].isNull())    g_settings.tof.lpf_alpha       = constrain((float)doc["lpf_alpha"], 0.01f, 1.0f);
            if (doc["save"] | false) g_settings.saveToF();
            sendAllSettingsWs();
        }
        else if (strcmp(cmd, "set_gripper_cal") == 0) {
            if (!doc["home"].isNull())    g_settings.gripper.home_angle    = constrain((float)doc["home"], 0.0f, 180.0f);
            if (!doc["grab"].isNull())    g_settings.gripper.grab_angle    = constrain((float)doc["grab"], 0.0f, 180.0f);
            if (!doc["release"].isNull()) g_settings.gripper.release_angle = constrain((float)doc["release"], 0.0f, 180.0f);
            if (doc["save"] | false) g_settings.saveGripper();
            sendAllSettingsWs();
        }
        else if (strcmp(cmd, "trims") == 0) {
            JsonArray arr = doc["trims"].as<JsonArray>();
            if (!arr.isNull() && arr.size() >= 8) {
                rcmd.type = CmdType::TRIMS;
                for (int i = 0; i < 8; i++) {
                    rcmd.trims.values[i] = arr[i].as<float>();
                }
                rcmd.trims.save = doc["save"] | false;
                xQueueSend(g_cmdQueue, &rcmd, 0);
            }
        }
        else if (strcmp(cmd, "get_trims") == 0) {
            sendAllSettingsWs();
        }
        else if (strcmp(cmd, "grab") == 0) {
            rcmd.type = CmdType::GRAB;
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "release") == 0) {
            rcmd.type = CmdType::RELEASE;
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "abort_grab") == 0) {
            rcmd.type = CmdType::ABORT_GRAB;
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "stop") == 0) {
            rcmd.type = CmdType::STOP;
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "read_color") == 0) {
            rcmd.type = CmdType::READ_COLOR;
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "calibrate_imu") == 0) {
            rcmd.type = CmdType::CALIBRATE_IMU;
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "reset_trims") == 0) {
            rcmd.type = CmdType::RESET_TRIMS;
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
    }
}

void onWsEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
               AwsEventType type, void* arg, uint8_t* data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        Serial.printf("[WS] Client #%u connected from %s (Heap: %u)\n",
                      client->id(), client->remoteIP().toString().c_str(), ESP.getFreeHeap());
        lastCmdMs = millis();
        sendAllSettingsWs(client);
    } else if (type == WS_EVT_DISCONNECT) {
        Serial.printf("[WS] Client #%u disconnected\n", client->id());
    } else if (type == WS_EVT_DATA) {
        handleWebSocketMessage(arg, data, len);
    }
}

// -----------------------------------------------------------------------------
//  HTTP / REST API Setup
// -----------------------------------------------------------------------------
void setupRestApi() {
    // 1. GET /api/settings - Retrieve all calibration constants
    server.on("/api/settings", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send(200, "application/json", serializeSettingsJson());
    });

    // 2. POST /api/settings - Update and save all settings
    server.on("/api/settings", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            DeserializationError err = deserializeJson(doc, data, len);
            if (err) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }

            if (doc["gait"].is<JsonObject>()) {
                JsonObject g = doc["gait"];
                if (!g["ground"].isNull()) g_settings.gait.ground_height = constrain((float)g["ground"], GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX);
                if (!g["lift"].isNull())   g_settings.gait.lift_height   = constrain((float)g["lift"], LIFT_HEIGHT_MIN, LIFT_HEIGHT_MAX);
                if (!g["stride"].isNull()) g_settings.gait.stride        = constrain((float)g["stride"], STRIDE_MIN, STRIDE_MAX);
            }
            if (doc["line"].is<JsonObject>()) {
                JsonObject l = doc["line"];
                if (!l["kp"].isNull())        g_settings.line.kp        = l["kp"];
                if (!l["ki"].isNull())        g_settings.line.ki        = l["ki"];
                if (!l["kd"].isNull())        g_settings.line.kd        = l["kd"];
                if (!l["max_steer"].isNull()) g_settings.line.max_steer = l["max_steer"];
                if (!l["speed"].isNull())     g_settings.line.speed     = l["speed"];
                if (!l["junction_forward_mm"].isNull()) g_settings.line.junction_forward_mm = constrain((float)l["junction_forward_mm"], 0.0f, 300.0f);
                else if (!l["junc_fwd"].isNull())       g_settings.line.junction_forward_mm = constrain((float)l["junc_fwd"], 0.0f, 300.0f);
            }
            if (doc["wall"].is<JsonObject>()) {
                JsonObject w = doc["wall"];
                if (!w["kp"].isNull())          g_settings.wall.kp             = w["kp"];
                if (!w["ki"].isNull())          g_settings.wall.ki             = w["ki"];
                if (!w["kd"].isNull())          g_settings.wall.kd             = w["kd"];
                if (!w["max_steer"].isNull())   g_settings.wall.max_steer      = w["max_steer"];
                if (!w["speed"].isNull())       g_settings.wall.speed          = w["speed"];
                if (!w["target_dist"].isNull()) g_settings.wall.target_dist_mm = constrain((float)w["target_dist"], 30.0f, 300.0f);
                else if (!w["target"].isNull()) g_settings.wall.target_dist_mm = constrain((float)w["target"], 30.0f, 300.0f);
                if (!w["min_dist"].isNull())    g_settings.wall.min_dist_mm    = constrain((float)w["min_dist"], 10.0f, 300.0f);
                if (!w["max_dist"].isNull())    g_settings.wall.max_dist_mm    = constrain((float)w["max_dist"], 30.0f, 600.0f);
            }
            if (doc["tof"].is<JsonObject>()) {
                JsonObject t = doc["tof"];
                if (!t["front_offset"].isNull()) g_settings.tof.front_offset_mm = constrain((int16_t)t["front_offset"], (int16_t)-300, (int16_t)300);
                if (!t["left_offset"].isNull())  g_settings.tof.left_offset_mm  = constrain((int16_t)t["left_offset"], (int16_t)-300, (int16_t)300);
                if (!t["right_offset"].isNull()) g_settings.tof.right_offset_mm = constrain((int16_t)t["right_offset"], (int16_t)-300, (int16_t)300);
                if (!t["lpf_alpha"].isNull())    g_settings.tof.lpf_alpha       = constrain((float)t["lpf_alpha"], 0.01f, 1.0f);
            }
            if (doc["gripper"].is<JsonObject>()) {
                JsonObject gr = doc["gripper"];
                if (!gr["home"].isNull())    g_settings.gripper.home_angle    = constrain((float)gr["home"], 0.0f, 180.0f);
                if (!gr["grab"].isNull())    g_settings.gripper.grab_angle    = constrain((float)gr["grab"], 0.0f, 180.0f);
                if (!gr["release"].isNull()) g_settings.gripper.release_angle = constrain((float)gr["release"], 0.0f, 180.0f);
            }
            if (doc["trims"].is<JsonArray>()) {
                JsonArray arr = doc["trims"];
                for (int i = 0; i < 8 && i < (int)arr.size(); i++) {
                    g_settings.servo_trim[i] = arr[i].as<float>();
                    servos.servoTrim[i] = g_settings.servo_trim[i];
                }
            }

            bool save = doc["save"] | true;
            if (save) g_settings.saveAll();

            RobotCommand rcmd{};
            rcmd.type = CmdType::APPLY_SETTINGS;
            xQueueSend(g_cmdQueue, &rcmd, 0);

            sendAllSettingsWs();
            request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Settings updated successfully\"}");
        });

    // 3. POST /api/settings/gait - Calibrate Gait Kinematics
    server.on("/api/settings/gait", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            if (!doc["ground"].isNull()) g_settings.gait.ground_height = constrain((float)doc["ground"], GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX);
            if (!doc["lift"].isNull())   g_settings.gait.lift_height   = constrain((float)doc["lift"], LIFT_HEIGHT_MIN, LIFT_HEIGHT_MAX);
            if (!doc["stride"].isNull()) g_settings.gait.stride        = constrain((float)doc["stride"], STRIDE_MIN, STRIDE_MAX);
            if (doc["save"] | true) g_settings.saveGait();

            RobotCommand rcmd{}; rcmd.type = CmdType::APPLY_SETTINGS;
            xQueueSend(g_cmdQueue, &rcmd, 0);
            sendAllSettingsWs();
            request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Gait settings saved\"}");
        });

    // 4. POST /api/settings/line - Calibrate Line Following PID
    server.on("/api/settings/line", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            if (!doc["kp"].isNull())        g_settings.line.kp        = doc["kp"];
            if (!doc["ki"].isNull())        g_settings.line.ki        = doc["ki"];
            if (!doc["kd"].isNull())        g_settings.line.kd        = doc["kd"];
            if (!doc["max_steer"].isNull()) g_settings.line.max_steer = doc["max_steer"];
            if (!doc["speed"].isNull())     g_settings.line.speed     = doc["speed"];
            if (!doc["junction_forward_mm"].isNull()) g_settings.line.junction_forward_mm = constrain((float)doc["junction_forward_mm"], 0.0f, 300.0f);
            else if (!doc["junc_fwd"].isNull())       g_settings.line.junction_forward_mm = constrain((float)doc["junc_fwd"], 0.0f, 300.0f);
            if (doc["save"] | true) g_settings.saveLine();

            RobotCommand rcmd{}; rcmd.type = CmdType::APPLY_SETTINGS;
            xQueueSend(g_cmdQueue, &rcmd, 0);
            sendAllSettingsWs();
            request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Line PID settings saved\"}");
        });

    // 5. POST /api/settings/wall - Calibrate Wall Following PID & Distances
    server.on("/api/settings/wall", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            if (!doc["kp"].isNull())          g_settings.wall.kp             = doc["kp"];
            if (!doc["ki"].isNull())          g_settings.wall.ki             = doc["ki"];
            if (!doc["kd"].isNull())          g_settings.wall.kd             = doc["kd"];
            if (!doc["max_steer"].isNull())   g_settings.wall.max_steer      = doc["max_steer"];
            if (!doc["speed"].isNull())       g_settings.wall.speed          = doc["speed"];
            if (!doc["target_dist"].isNull()) g_settings.wall.target_dist_mm = constrain((float)doc["target_dist"], 30.0f, 300.0f);
            else if (!doc["target"].isNull()) g_settings.wall.target_dist_mm = constrain((float)doc["target"], 30.0f, 300.0f);
            if (!doc["min_dist"].isNull())    g_settings.wall.min_dist_mm    = constrain((float)doc["min_dist"], 10.0f, 300.0f);
            if (!doc["max_dist"].isNull())    g_settings.wall.max_dist_mm    = constrain((float)doc["max_dist"], 30.0f, 600.0f);
            if (doc["save"] | true) g_settings.saveWall();

            RobotCommand rcmd{}; rcmd.type = CmdType::APPLY_SETTINGS;
            xQueueSend(g_cmdQueue, &rcmd, 0);
            sendAllSettingsWs();
            request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Wall PID settings saved\"}");
        });

    // 6. POST /api/settings/tof - Calibrate ToF Offsets & LPF Alpha
    server.on("/api/settings/tof", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            if (!doc["front_offset"].isNull()) g_settings.tof.front_offset_mm = constrain((int16_t)doc["front_offset"], (int16_t)-300, (int16_t)300);
            if (!doc["left_offset"].isNull())  g_settings.tof.left_offset_mm  = constrain((int16_t)doc["left_offset"], (int16_t)-300, (int16_t)300);
            if (!doc["right_offset"].isNull()) g_settings.tof.right_offset_mm = constrain((int16_t)doc["right_offset"], (int16_t)-300, (int16_t)300);
            if (!doc["lpf_alpha"].isNull())    g_settings.tof.lpf_alpha       = constrain((float)doc["lpf_alpha"], 0.01f, 1.0f);
            if (doc["save"] | true) g_settings.saveToF();

            sendAllSettingsWs();
            request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"ToF calibration saved\"}");
        });

    // 7. POST /api/settings/gripper - Calibrate Gripper Angles
    server.on("/api/settings/gripper", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            if (!doc["home"].isNull())    g_settings.gripper.home_angle    = constrain((float)doc["home"], 0.0f, 180.0f);
            if (!doc["grab"].isNull())    g_settings.gripper.grab_angle    = constrain((float)doc["grab"], 0.0f, 180.0f);
            if (!doc["release"].isNull()) g_settings.gripper.release_angle = constrain((float)doc["release"], 0.0f, 180.0f);
            if (doc["save"] | true) g_settings.saveGripper();

            sendAllSettingsWs();
            request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Gripper calibration saved\"}");
        });

    // 8. POST /api/settings/trims - Calibrate Servo Trims
    server.on("/api/settings/trims", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len) || !doc["trims"].is<JsonArray>()) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid trims array\"}");
                return;
            }
            JsonArray arr = doc["trims"];
            RobotCommand rcmd{};
            rcmd.type = CmdType::TRIMS;
            for (int i = 0; i < 8 && i < (int)arr.size(); i++) {
                rcmd.trims.values[i] = arr[i].as<float>();
            }
            rcmd.trims.save = doc["save"] | true;
            xQueueSend(g_cmdQueue, &rcmd, 0);

            sendAllSettingsWs();
            request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Trims updated and saved\"}");
        });

    // 9. POST /api/settings/save - Save All to NVS
    server.on("/api/settings/save", HTTP_POST, [](AsyncWebServerRequest *request){
        g_settings.saveAll();
        sendAllSettingsWs();
        request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"All settings saved to NVS Flash\"}");
    });

    // 10. POST /api/settings/reload - Reload from NVS
    server.on("/api/settings/reload", HTTP_POST, [](AsyncWebServerRequest *request){
        g_settings.loadAll();
        RobotCommand rcmd{}; rcmd.type = CmdType::APPLY_SETTINGS;
        xQueueSend(g_cmdQueue, &rcmd, 0);
        sendAllSettingsWs();
        request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Settings reloaded from NVS Flash\"}");
    });

    // 11. POST /api/settings/reset - Factory Reset
    server.on("/api/settings/reset", HTTP_POST, [](AsyncWebServerRequest *request){
        g_settings.resetToFactory();
        RobotCommand rcmd{}; rcmd.type = CmdType::APPLY_SETTINGS;
        xQueueSend(g_cmdQueue, &rcmd, 0);
        sendAllSettingsWs();
        request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Reset to factory defaults\"}");
    });

    // 12. GET /api/sensors - Real-time JSON snapshot
    server.on("/api/sensors", HTTP_GET, [](AsyncWebServerRequest *request){
        JsonDocument doc;
        doc["status"] = "ok";
        JsonObject line = doc["line"].to<JsonObject>();
        line["mask"]     = sensors.line.raw_mask;
        line["error_mm"] = sensors.line.error_mm;
        line["junction"] = junctionToString(sensors.line.junction);
        line["on_line"]  = sensors.line.on_line;

        JsonObject tof = doc["tof"].to<JsonObject>();
        tof["front_lpf"]  = sensors.tof.front_lpf_mm;
        tof["front_raw"]  = sensors.tof.front_raw_mm;
        tof["left_lpf"]   = sensors.tof.left_lpf_mm;
        tof["left_raw"]   = sensors.tof.left_raw_mm;
        tof["right_lpf"]  = sensors.tof.right_lpf_mm;
        tof["right_raw"]  = sensors.tof.right_raw_mm;
        tof["left_wall"]  = sensors.tof.left_wall_mm;
        tof["right_wall"] = sensors.tof.right_wall_mm;

        JsonObject imu = doc["imu"].to<JsonObject>();
        imu["pitch"]   = sensors.imu.pitch_deg;
        imu["roll"]    = sensors.imu.roll_deg;
        imu["yaw"]     = sensors.getYaw();
        imu["yaw_rate"] = g_yawRate.rate;
        imu["yaw_right_sign"] = g_yawRightSign;
        imu["ax"]      = sensors.imu.ax;
        imu["ay"]      = sensors.imu.ay;
        imu["az"]      = sensors.imu.az;
        imu["gx"]      = sensors.imu.gx;
        imu["gy"]      = sensors.imu.gy;
        imu["gz"]      = sensors.imu.gz;

        JsonObject color = doc["color"].to<JsonObject>();
        color["id"] = sensors.color.s1.color_id;
        color["r"]  = sensors.color.s1.r;
        color["g"]  = sensors.color.s1.g;
        color["b"]  = sensors.color.s1.b;

        JsonObject col1 = color["s1"].to<JsonObject>();
        col1["id"]   = sensors.color.s1.color_id;
        col1["r"]    = sensors.color.s1.r;
        col1["g"]    = sensors.color.s1.g;
        col1["b"]    = sensors.color.s1.b;
        col1["dark"] = sensors.color.s1.dark;

        JsonObject col2 = color["s2"].to<JsonObject>();
        col2["id"]   = sensors.color.s2.color_id;
        col2["r"]    = sensors.color.s2.r;
        col2["g"]    = sensors.color.s2.g;
        col2["b"]    = sensors.color.s2.b;
        col2["dark"] = sensors.color.s2.dark;

        JsonObject gripper = doc["gripper"].to<JsonObject>();
        gripper["angle"] = servos.lastDeg(CH_GRAB);
        gripper["state"] = (int)gaitCtrl.grabState;

        JsonArray arr = doc["angles"].to<JsonArray>();
        for (int i = 0; i < 8; i++) {
            arr.add(servos.lastDeg(i));
        }

        String out;
        serializeJson(doc, out);
        request->send(200, "application/json", out);
    });

    // 13. POST /api/imu/calibrate - queue IMU calibration (runs in the main loop, not on async_tcp)
    server.on("/api/imu/calibrate", HTTP_POST, [](AsyncWebServerRequest *request){
        RobotCommand rcmd{};
        rcmd.type = CmdType::CALIBRATE_IMU;
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"IMU calibration queued - keep the robot still\"}");
    });

    // 14. POST /api/action - Motion execution
    server.on("/api/action", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            const char* act = doc["action"] | "stop";
            RobotCommand rcmd{};
            rcmd.type = CmdType::ACTION;
            strncpy(rcmd.text, act, sizeof(rcmd.text) - 1);
            xQueueSend(g_cmdQueue, &rcmd, 0);
            request->send(200, "application/json", "{\"status\":\"ok\"}");
        });

    // 14. POST /api/mode - Mode selection
    server.on("/api/mode", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            const char* m = doc["mode"] | "stop";
            RobotCommand rcmd{};
            rcmd.type = CmdType::MODE;
            strncpy(rcmd.text, m, sizeof(rcmd.text) - 1);
            xQueueSend(g_cmdQueue, &rcmd, 0);
            request->send(200, "application/json", "{\"status\":\"ok\"}");
        });

    // 14a. POST /api/stop - Emergency halt and neutral stance
    server.on("/api/stop", HTTP_POST, [](AsyncWebServerRequest *request){
        RobotCommand rcmd{};
        rcmd.type = CmdType::STOP;
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\",\"mode\":\"STOP\"}");
    });

    // 14b. POST /api/line_follow - Trigger Line Following with or without 90 deg turns
    server.on("/api/line_follow", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            bool enable90 = doc["enable_90"] | false;
            RobotCommand rcmd{};
            rcmd.type = CmdType::MODE;
            strncpy(rcmd.text, enable90 ? "follow_line_90" : "follow_line", sizeof(rcmd.text) - 1);
            xQueueSend(g_cmdQueue, &rcmd, 0);
            request->send(200, "application/json", enable90 ? "{\"status\":\"ok\",\"mode\":\"LINE_FOLLOW_90\"}" : "{\"status\":\"ok\",\"mode\":\"LINE_FOLLOW\"}");
        });

    // 14b2. POST /api/wall_follow - Trigger Wall Follow Mode (auto, left, right)
    server.on("/api/wall_follow", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            const char* wmode = doc["mode"] | "auto";
            RobotCommand rcmd{};
            rcmd.type = CmdType::MODE;
            if (strcmp(wmode, "left") == 0) strncpy(rcmd.text, "follow_wall_left", sizeof(rcmd.text) - 1);
            else if (strcmp(wmode, "right") == 0) strncpy(rcmd.text, "follow_wall_right", sizeof(rcmd.text) - 1);
            else strncpy(rcmd.text, "follow_wall_auto", sizeof(rcmd.text) - 1);
            xQueueSend(g_cmdQueue, &rcmd, 0);
            String resp = String("{\"status\":\"ok\",\"mode\":\"") + rcmd.text + "\"}";
            request->send(200, "application/json", resp);
        });

    // 14c. POST /api/turn/left - Autonomous 90° Turn Left
    server.on("/api/turn/left", HTTP_POST, [](AsyncWebServerRequest *request){
        RobotCommand rcmd{};
        rcmd.type = CmdType::ACTION;
        strncpy(rcmd.text, "turn_left", sizeof(rcmd.text) - 1);
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\",\"turn\":\"TURN_LEFT_90\"}");
    });

    // 14d. POST /api/turn/right - Autonomous 90° Turn Right
    server.on("/api/turn/right", HTTP_POST, [](AsyncWebServerRequest *request){
        RobotCommand rcmd{};
        rcmd.type = CmdType::ACTION;
        strncpy(rcmd.text, "turn_right", sizeof(rcmd.text) - 1);
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\",\"turn\":\"TURN_RIGHT_90\"}");
    });

    // 14e. POST /api/turn/left_line - Turn Left Line (fwd NVS mm -> 60° IMU -> center line)
    server.on("/api/turn/left_line", HTTP_POST, [](AsyncWebServerRequest *request){
        RobotCommand rcmd{};
        rcmd.type = CmdType::ACTION;
        strncpy(rcmd.text, "turn_left_line", sizeof(rcmd.text) - 1);
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\",\"turn\":\"TURN_LEFT_LINE\"}");
    });

    // 14f. POST /api/turn/right_line - Turn Right Line (fwd NVS mm -> 60° IMU -> center line)
    server.on("/api/turn/right_line", HTTP_POST, [](AsyncWebServerRequest *request){
        RobotCommand rcmd{};
        rcmd.type = CmdType::ACTION;
        strncpy(rcmd.text, "turn_right_line", sizeof(rcmd.text) - 1);
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\",\"turn\":\"TURN_RIGHT_LINE\"}");
    });

    // 14g. POST /api/turn/uturn - Autonomous 180° U-Turn
    server.on("/api/turn/uturn", HTTP_POST, [](AsyncWebServerRequest *request){
        RobotCommand rcmd{};
        rcmd.type = CmdType::ACTION;
        strncpy(rcmd.text, "uturn", sizeof(rcmd.text) - 1);
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\",\"turn\":\"UTURN_180\"}");
    });

    // 14h. POST /api/turn/uturn_line - Autonomous U-Turn Line (120° IMU + optical line lock)
    server.on("/api/turn/uturn_line", HTTP_POST, [](AsyncWebServerRequest *request){
        RobotCommand rcmd{};
        rcmd.type = CmdType::ACTION;
        strncpy(rcmd.text, "uturn_line", sizeof(rcmd.text) - 1);
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\",\"turn\":\"UTURN_LINE\"}");
    });

    // 15. POST /api/gripper - Gripper triggers
    server.on("/api/gripper", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            const char* c = doc["cmd"] | "";
            RobotCommand rcmd{};
            if (strcmp(c, "grab") == 0) rcmd.type = CmdType::GRAB;
            else if (strcmp(c, "release") == 0) rcmd.type = CmdType::RELEASE;
            else if (strcmp(c, "abort") == 0) rcmd.type = CmdType::ABORT_GRAB;
            else {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Unknown cmd\"}");
                return;
            }
            xQueueSend(g_cmdQueue, &rcmd, 0);
            request->send(200, "application/json", "{\"status\":\"ok\"}");
        });

    // 16. POST /api/udp/target - Register client IP/port for dedicated UDP streaming
    server.on("/api/udp/target", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            const char* ipStr = doc["ip"] | "";
            uint16_t port     = doc["port"] | TELEMETRY_UDP_PORT;
            IPAddress ip;
            if (ip.fromString(ipStr)) {
                g_targetUdpIp = ip;
                g_targetUdpPort = port;
                g_hasSpecificUdpTarget = true;
                Serial.printf("[UDP] Unicast target registered: %s:%u\n", ipStr, port);
                request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"UDP target set\"}");
            } else {
                g_hasSpecificUdpTarget = false;
                request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Reverted to broadcast UDP\"}");
            }
        });
}

// -----------------------------------------------------------------------------
//  Setup
// -----------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n==============================================");
    Serial.println("  EN2533 Zeven ESP32-S3 Quadruped Initializing");
    Serial.println("==============================================");

    esp_reset_reason_t rstReason = esp_reset_reason();
    Serial.printf("[SYSTEM] Boot reset code: %d\n", rstReason);
    if (rstReason == ESP_RST_BROWNOUT) {
        Serial.println("[ALERT] Previous reset was caused by BROWNOUT!");
    } else if (rstReason == ESP_RST_PANIC) {
        Serial.println("[ALERT] Previous reset was caused by SOFTWARE PANIC!");
    }

    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

    // Startup buzzer beeps on GPIO 38
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, HIGH);
    delay(70);
    digitalWrite(BUZZER_PIN, LOW);
    delay(40);
    digitalWrite(BUZZER_PIN, HIGH);
    delay(70);
    digitalWrite(BUZZER_PIN, LOW);

    // 0. Initialize FreeRTOS Primitives early
    g_wsMutex  = xSemaphoreCreateMutex();
    g_cmdQueue = xQueueCreate(16, sizeof(RobotCommand));

    // Turn profile must know how fast the gait slews turnScale (1 / RAMP_MS per ms)
    g_turnProfile.slewPerSec = 1000.0f / (float)RAMP_MS;

    // 1. Load NVS Flash Settings & Apply to System
    Serial.println("[INIT] Loading NVS Settings from Flash...");
    g_settings.loadAll();
    applyAllSettings();

    // 2. Initialize Direct ESP32-S3 PWM Servos
    Serial.println("[INIT] Initializing Direct ESP32-S3 Hardware PWM Servos (LEDC & MCPWM)...");
    servos.begin();

    // Set neutral position (90 deg) first
    for (uint8_t ch = 0; ch < 8; ch++) {
        servos.writeAngle(ch, 90.0f);
    }
    delay(400);

    // 3. Initialize Sensors (Dual I2C, 3x ToF, BMI160, Color)
    Serial.println("[INIT] Initializing sensors (Dual I2C + GPIO)...");
    sensors_begin();

    // Stand up sequence
    gaitCtrl.setGroundDistance(groundDistance);
    for (int h = (int)HIGHT_LOW; h <= (int)groundDistance; h++) {
        gaitCtrl.bodyHeightNow = (float)h;
        gaitCtrl.standPose(currentTargets);
        servos.write(currentTargets);
        delay(20);
    }
    gaitCtrl.bodyHeightNow = groundDistance;
    delay(300);

    // Calibrate IMU while standing stationary
    Serial.println("[IMU] Robot standing stable. Calibrating IMU zero-rate bias & reference attitude...");
    sensors.calibrateIMU(100);
    g_yawRate.reset(sensors.getYaw());
    g_hold.lock(sensors.getYaw());
    g_hold.unlock();

    // 4. Setup Wi-Fi
    Serial.printf("[WIFI] Connecting to %s...\n", WIFI_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 15) {
        delay(300);
        Serial.print(".");
        attempts++;
    }

    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("\n[WIFI] Connected! IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println("\n[WIFI] Connection failed. Starting AP: Zeven_ESP32_Robot");
        WiFi.mode(WIFI_AP);
        WiFi.softAP("Zeven_ESP32_Robot", "12345678");
        Serial.printf("[WIFI] AP IP: %s\n", WiFi.softAPIP().toString().c_str());
    }

    // 5. Setup UDP Telemetry Socket
    udpTelemetry.begin(TELEMETRY_UDP_PORT);
    Serial.printf("[UDP] Telemetry stream initialized on port %u\n", TELEMETRY_UDP_PORT);

    // 6. Setup Async Web Server, WebSocket & REST API
    ws.onEvent(onWsEvent);
    server.addHandler(&ws);

    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        AsyncWebServerResponse *response = request->beginResponse_P(200, "text/html", INDEX_HTML_GZ, INDEX_HTML_GZ_LEN);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    });

    setupRestApi();

    server.begin();
    Serial.println("[HTTP] Web server & REST API started on port 80.");

    lastCmdMs = millis();

    // Start robot standing in neutral ready pose
    currentMode = ControlMode::STOP;
    gaitCtrl.setGait(GAIT_TROT);
    gaitCtrl.stop();
    Serial.println("[ROBOT] Ready. Standing still, waiting for commands.");
    gaitCtrl.printStatus();

    // 7. Single-Loop Cooperative Architecture (No FreeRTOS background tasks)
    Serial.println("[SYSTEM] Single-Loop Architecture Initialized: 500Hz IMU, 50Hz Servos, 30Hz Sensors.");
    Serial.printf("[IMU] Yaw sign assumption: yaw %s when turning right (auto-corrected on first turn)\n",
                  g_yawRightSign > 0 ? "increases" : "decreases");
}

// -----------------------------------------------------------------------------
//  Main Loop (Single-Loop Cooperative Executive)
//  - 500 Hz: BMI160 IMU Acquisition & Kalman Filter Yaw Heading
//  - 50 Hz:  Gait Kinematics, Closed-Loop Steering & Hardware Servos
//  - 30 Hz:  Yahboom 8-Ch Line Tracker (I2C1) & 3x Laser ToF Sensors (I2C0)
//  - 10 Hz:  Raw Binary UDP Port 8888 & WebSocket Broadcast
// -----------------------------------------------------------------------------
void loop() {
    uint32_t nowUs = micros();

    // 1. IMU Acquisition & Kalman Filter (500 Hz -> every 2,000 µs)
    static uint32_t lastImuUs = 0;
    if ((uint32_t)(nowUs - lastImuUs) >= IMU_LOOP_US) {
        lastImuUs = nowUs;
        updateIMU();
    }

    // 2. Servo Motors, Gait Kinematics & Closed-Loop Steering (50 Hz -> every 20,000 µs)
    static uint32_t lastServoUs = 0;
    if ((uint32_t)(nowUs - lastServoUs) >= CONTROL_LOOP_US) {
        lastServoUs = nowUs;
        updateServos();
    }

    // 3. Line Tracker & ToF Laser Distance Sensors (30 Hz -> every 33,333 µs)
    static uint32_t lastSensorUs = 0;
    if ((uint32_t)(nowUs - lastSensorUs) >= SENSOR_LOOP_US) {
        lastSensorUs = nowUs;
        updateSensors();
    }

    // 4. UDP & WebSocket Telemetry Stream (10 Hz -> every 100,000 µs)
    static uint32_t lastTelemUs = 0;
    if ((uint32_t)(nowUs - lastTelemUs) >= TELEMETRY_US) {
        lastTelemUs = nowUs;
        updateTelemetry();
    }

    // 5. Periodic WebSocket Housekeeping (every 50 ms)
    static uint32_t lastWsCleanupMs = 0;
    uint32_t nowMs = millis();
    if (nowMs - lastWsCleanupMs >= 50) {
        lastWsCleanupMs = nowMs;
        if (xSemaphoreTake(g_wsMutex, 0) == pdTRUE) {
            ws.cleanupClients();
            xSemaphoreGive(g_wsMutex);
        }
    }

    // 6. Diagnostics Heartbeat (every 1 second)
    static uint32_t lastHeartbeatMs = 0;
    if (nowMs - lastHeartbeatMs >= 1000) {
        lastHeartbeatMs = nowMs;
        Serial.printf("[HEARTBEAT] Core %d | Heap: %u | WS: %u | Yaw: %.1f° | Rate: %.1f°/s | Hold: %d\n",
                      xPortGetCoreID(), ESP.getFreeHeap(), ws.count(), sensors.getYaw(),
                      g_yawRate.rate, (int)g_holdDir);
    }

    // Yield CPU to background WiFi / network stack
    yield();
}