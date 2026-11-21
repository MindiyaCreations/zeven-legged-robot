// =============================================================================
//  main.cpp  –  ESP32-S3 Quadruped Robot Core Controller
//  PlatformIO / Arduino Framework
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
    RESET_TRIMS,
    APPLY_SETTINGS
};

struct RobotCommand {
    CmdType type;
    char text[16];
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

// Mailbox for thread-safe telemetry passing from Motion/Sensors -> Telemetry
struct TelemetryMailbox {
    SensorSnapshot snapshot;
    float angles[8];
    float grabDeg;
    int   grabState;
    float lineError;
};

static TelemetryMailbox g_telemMailbox;
static portMUX_TYPE     g_telemMux = portMUX_INITIALIZER_UNLOCKED;

// Task Handles
static TaskHandle_t hMotionTask    = NULL;
static TaskHandle_t hSensorTask    = NULL;
static TaskHandle_t hTelemetryTask = NULL;

volatile bool flag_readColor = false;

JointTargets currentTargets;
LegInfo      currentLegInfo[4];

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
    line["kp"]        = g_settings.line.kp;
    line["ki"]        = g_settings.line.ki;
    line["kd"]        = g_settings.line.kd;
    line["max_steer"] = g_settings.line.max_steer;
    line["speed"]     = g_settings.line.speed;

    JsonObject wall = doc["wall"].to<JsonObject>();
    wall["kp"]        = g_settings.wall.kp;
    wall["ki"]        = g_settings.wall.ki;
    wall["kd"]        = g_settings.wall.kd;
    wall["max_steer"] = g_settings.wall.max_steer;
    wall["speed"]     = g_settings.wall.speed;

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
//  Command Processor (Runs strictly on Core 1 inside motionTask)
// -----------------------------------------------------------------------------
void processCommand(const RobotCommand &cmd) {
    switch (cmd.type) {
        case CmdType::ACTION:
            if (strcmp(cmd.text, "front") == 0 || strcmp(cmd.text, "fwd") == 0) {
                currentMode = ControlMode::MANUAL;
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "back") == 0 || strcmp(cmd.text, "bwd") == 0) {
                currentMode = ControlMode::MANUAL;
                gaitCtrl.walkBackward();
            } else if (strcmp(cmd.text, "left") == 0) {
                currentMode = ControlMode::MANUAL;
                gaitCtrl.turnLeft();
            } else if (strcmp(cmd.text, "right") == 0) {
                currentMode = ControlMode::MANUAL;
                gaitCtrl.turnRight();
            } else if (strcmp(cmd.text, "uturn") == 0) {
                currentMode = ControlMode::MANUAL;
                gaitCtrl.uTurn();
            } else {
                currentMode = ControlMode::STOP;
                gaitCtrl.stop();
                gaitCtrl.standPose(currentTargets);
                servos.write(currentTargets);
            }
            lastCmdMs = millis();
            break;

        case CmdType::U_TURN:
            currentMode = ControlMode::MANUAL;
            gaitCtrl.uTurn();
            lastCmdMs = millis();
            break;

        case CmdType::MODE:
            if (strcmp(cmd.text, "follow_line") == 0) {
                currentMode = ControlMode::LINE_FOLLOW;
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "follow_line_90") == 0) {
                currentMode = ControlMode::LINE_FOLLOW_90;
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "follow_wall_auto") == 0 || strcmp(cmd.text, "follow_wall") == 0) {
                currentMode = ControlMode::WALL_FOLLOW_AUTO;
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.cycleMs = 400;
                gaitCtrl.stepLength = STEP_LENGTH_START * 1.2f;
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "follow_wall_left") == 0) {
                currentMode = ControlMode::WALL_FOLLOW_LEFT;
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.cycleMs = 400;
                gaitCtrl.stepLength = STEP_LENGTH_START * 1.2f;
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "follow_wall_right") == 0) {
                currentMode = ControlMode::WALL_FOLLOW_RIGHT;
                gaitCtrl.setGait(GAIT_TROT);
                gaitCtrl.cycleMs = 400;
                gaitCtrl.stepLength = STEP_LENGTH_START * 1.2f;
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "trot") == 0) {
                gaitCtrl.setGait(GAIT_TROT);
            } else if (strcmp(cmd.text, "creep") == 0 || strcmp(cmd.text, "walk") == 0) {
                gaitCtrl.setGait(GAIT_CREEP);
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
//  Line Following State Machines (With and Without 90° Junctions)
// -----------------------------------------------------------------------------
enum class Line90TurnState : uint8_t {
    TRACKING,       // Standard forward line tracking PID
    TURNING_90,     // In-place spot turn (min duration to swing off old line)
    REACQUIRING     // Waiting for center sensors S4/S5 to lock onto new perpendicular line
};

static Line90TurnState s_line90State = Line90TurnState::TRACKING;
static unsigned long   s_turnStartMs = 0;
static float           s_turnDirection = 0.0f; // -1.0 for left, +1.0 for right

void executeLineFollow(bool handle90Turns) {
    portENTER_CRITICAL(&g_telemMux);
    float err = g_telemMailbox.lineError;
    uint8_t irMask = g_telemMailbox.snapshot.line.raw_mask;
    JunctionType junc = g_telemMailbox.snapshot.line.junction;
    bool onLine = g_telemMailbox.snapshot.line.on_line;
    portEXIT_CRITICAL(&g_telemMux);

    // -------------------------------------------------------------
    // Mode A: Standard Line Follow WITHOUT 90° turns (Smooth curves)
    // -------------------------------------------------------------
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

    // -------------------------------------------------------------
    // Mode B: Autonomous Line Follow WITH 90° Sharp Turn Handling
    // -------------------------------------------------------------
    unsigned long now = millis();

    switch (s_line90State) {
        case Line90TurnState::TRACKING: {
            // Check for 90° turn junction
            if (junc == JunctionType::LEFT_TURN) {
                s_line90State = Line90TurnState::TURNING_90;
                s_turnStartMs = now;
                s_turnDirection = -1.0f; // Turn Left
                gaitCtrl.turnLeft();
                Serial.println(F("[LINE 90] Detected 90° LEFT TURN -> Spot turning Left"));
                return;
            } else if (junc == JunctionType::RIGHT_TURN) {
                s_line90State = Line90TurnState::TURNING_90;
                s_turnStartMs = now;
                s_turnDirection = +1.0f; // Turn Right
                gaitCtrl.turnRight();
                Serial.println(F("[LINE 90] Detected 90° RIGHT TURN -> Spot turning Right"));
                return;
            } else if (junc == JunctionType::T_JUNCTION) {
                // T-Junction: take left branch by default
                s_line90State = Line90TurnState::TURNING_90;
                s_turnStartMs = now;
                s_turnDirection = -1.0f;
                gaitCtrl.turnLeft();
                Serial.println(F("[LINE 90] Detected T-JUNCTION -> Turning Left"));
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
            break;
        }

        case Line90TurnState::TURNING_90: {
            // Minimum turn window (350 ms) ensures robot body clears the old line orientation
            constexpr unsigned long MIN_TURN_MS = 350;
            gaitCtrl.strideTarget = 0.0f;
            gaitCtrl.turnTarget   = s_turnDirection;
            gaitCtrl.liftTarget   = 1.0f;

            if (now - s_turnStartMs >= MIN_TURN_MS) {
                s_line90State = Line90TurnState::REACQUIRING;
                Serial.println(F("[LINE 90] Cleared junction -> Searching for line"));
            }
            break;
        }

        case Line90TurnState::REACQUIRING: {
            constexpr unsigned long MAX_TURN_TIMEOUT_MS = 3500;

            // Check if center sensors S4 (bit 4) or S5 (bit 3) have locked onto new line
            bool centerAcquired = (irMask & 0x18) != 0;
            bool onLineReacquired = onLine && (fabsf(err) <= 15.0f);

            if (centerAcquired || onLineReacquired) {
                s_line90State = Line90TurnState::TRACKING;
                gaitCtrl.walkForward();
                pid.integral = 0.0f;
                pid.last_error = 0.0f;
                Serial.println(F("[LINE 90] Line re-acquired! Resuming forward PID"));
            } else if (now - s_turnStartMs >= MAX_TURN_TIMEOUT_MS) {
                s_line90State = Line90TurnState::TRACKING;
                gaitCtrl.walkForward();
                Serial.println(F("[LINE 90] Turn timeout reached, resuming tracking"));
            } else {
                gaitCtrl.strideTarget = 0.0f;
                gaitCtrl.turnTarget   = s_turnDirection;
                gaitCtrl.liftTarget   = 1.0f;
            }
            break;
        }
    }
}

// -----------------------------------------------------------------------------
//  TASK 1: motionTask (Core 1, Priority 5)
//  Real-Time 50 Hz Gait Kinematics & Direct Hardware Servo PWM Control
// -----------------------------------------------------------------------------
void motionTask(void* pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(CONTROL_LOOP_MS); // 20 ms = 50 Hz

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // 1. Process queued commands
        RobotCommand cmd;
        while (xQueueReceive(g_cmdQueue, &cmd, 0) == pdTRUE) {
            processCommand(cmd);
        }

        // 2. Closed-Loop Autonomous Steering
        if (currentMode == ControlMode::LINE_FOLLOW) {
            executeLineFollow(false); // WITHOUT 90° turns
        } else if (currentMode == ControlMode::LINE_FOLLOW_90) {
            executeLineFollow(true);  // WITH 90° turns
        } else if (currentMode == ControlMode::WALL_FOLLOW_AUTO ||
                   currentMode == ControlMode::WALL_FOLLOW_LEFT ||
                   currentMode == ControlMode::WALL_FOLLOW_RIGHT) {
            portENTER_CRITICAL(&g_telemMux);
            uint16_t dF = g_telemMailbox.snapshot.tof.front_lpf_mm;
            uint16_t dL = g_telemMailbox.snapshot.tof.left_lpf_mm;
            uint16_t dR = g_telemMailbox.snapshot.tof.right_lpf_mm;
            portEXIT_CRITICAL(&g_telemMux);

            constexpr uint16_t WALL_OPEN_THRESH_MM = 160;
            constexpr float    WALL_TARGET_DIST_MM = 110.0f;
            constexpr uint16_t FRONT_OBSTACLE_MM   = 100;
            const float        WALL_KP             = g_settings.wall.kp;

            auto isWall = [](uint16_t d) {
                return (d >= 10 && d <= WALL_OPEN_THRESH_MM);
            };

            bool leftHasWall   = isWall(dL);
            bool rightHasWall  = isWall(dR);
            bool frontObstacle = (dF >= 10 && dF <= FRONT_OBSTACLE_MM);

            float steer = 0.0f;
            float stride = 1.0f;

            if (frontObstacle) {
                if (currentMode == ControlMode::WALL_FOLLOW_LEFT || (leftHasWall && !rightHasWall)) {
                    steer = 1.0f;
                } else if (currentMode == ControlMode::WALL_FOLLOW_RIGHT || (!leftHasWall && rightHasWall)) {
                    steer = -1.0f;
                } else {
                    steer = (dL > dR) ? -1.0f : 1.0f;
                }
                stride = 0.5f;
            } else {
                if (currentMode == ControlMode::WALL_FOLLOW_LEFT ||
                   (currentMode == ControlMode::WALL_FOLLOW_AUTO && leftHasWall && !rightHasWall)) {
                    if (leftHasWall) {
                        float err = (float)dL - WALL_TARGET_DIST_MM;
                        steer = -err * WALL_KP;
                    } else {
                        steer = -0.3f;
                    }
                } else if (currentMode == ControlMode::WALL_FOLLOW_RIGHT ||
                          (currentMode == ControlMode::WALL_FOLLOW_AUTO && rightHasWall && !leftHasWall)) {
                    if (rightHasWall) {
                        float err = (float)dR - WALL_TARGET_DIST_MM;
                        steer = err * WALL_KP;
                    } else {
                        steer = 0.3f;
                    }
                } else if (currentMode == ControlMode::WALL_FOLLOW_AUTO && leftHasWall && rightHasWall) {
                    float err = (float)dL - (float)dR;
                    steer = -err * (WALL_KP * 0.75f);
                } else {
                    steer = 0.0f;
                }
            }

            float maxSteer = g_settings.wall.max_steer;
            gaitCtrl.steerTarget  = fmaxf(-maxSteer, fminf(maxSteer, steer));
            gaitCtrl.strideTarget = stride;
            gaitCtrl.liftTarget   = 1.0f;
        } else if (currentMode == ControlMode::STOP) {
            if (!gaitCtrl.grabBusy()) {
                gaitCtrl.stop();
            }
        }

        // 3. Update kinematics & drive hardware servos
        gaitCtrl.update(CONTROL_LOOP_MS, currentTargets, currentLegInfo);
        servos.write(currentTargets);

        // 4. Update shared mailbox
        portENTER_CRITICAL(&g_telemMux);
        for (int i = 0; i < 8; i++) {
            g_telemMailbox.angles[i] = servos.lastDeg(i);
        }
        g_telemMailbox.grabDeg   = servos.lastDeg(CH_GRAB);
        g_telemMailbox.grabState = (int)gaitCtrl.grabState;
        portEXIT_CRITICAL(&g_telemMux);
    }
}

// -----------------------------------------------------------------------------
//  TASK 2: sensorTask (Core 1, Priority 3)
//  Periodic 50 Hz Sensor Acquisition (I2C0 BMI160/ToF + I2C1 Yahboom Tracker)
// -----------------------------------------------------------------------------
void sensorTask(void* pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(20); // 20 ms = 50 Hz

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // 1. Read I2C sensors (Yahboom tracker, 3x ToF, BMI160 IMU)
        sensors_read();
        pid.on_line  = sensors.line.on_line;
        pid.error_mm = (float)sensors.line.error_mm;

        // 2. On-demand color sensor read
        if (flag_readColor) {
            flag_readColor = false;
            uint8_t c = sensors_read_color();
            Serial.printf("[COLOR] Reading: %u (0=Red, 1=Green, 2=Blue)\n", c);
        }

        // 3. Atomically update shared mailbox
        SensorSnapshot s = sensors_snapshot();
        portENTER_CRITICAL(&g_telemMux);
        g_telemMailbox.snapshot  = s;
        g_telemMailbox.lineError = pid.error_mm;
        portEXIT_CRITICAL(&g_telemMux);
    }
}

// -----------------------------------------------------------------------------
//  Compact Binary Telemetry Packet (61 bytes, zero heap overhead)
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
    int16_t  gx, gy, gz;        // mdeg/s                           -> 6 bytes
    int16_t  pitch_deg;         // deg (-180..+180)                 -> 2 bytes
    int16_t  roll_deg;          // deg (-180..+180)                 -> 2 bytes
    uint8_t  colorId;           // 0=Red, 1=Green, 2=Blue           -> 1 byte
    uint16_t colorRgb[3];       // R, G, B raw intensities          -> 6 bytes
    uint8_t  ctrlMode;          // ControlMode enum                 -> 1 byte
};

// -----------------------------------------------------------------------------
//  TASK 3: telemetryTask (Core 0, Priority 2)
//  Streams 10 Hz Telemetry over UDP + Broadcasts to WebSocket Clients
// -----------------------------------------------------------------------------
void telemetryTask(void* pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(TELEMETRY_MS); // 100 ms = 10 Hz

    BinaryTelemetryPacket pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic = 0xAA;
    pkt.type  = 0x01;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // 1. Check for incoming UDP registration/ping packets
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

        // 2. Fetch snapshot from mailbox
        TelemetryMailbox snap;
        portENTER_CRITICAL(&g_telemMux);
        snap = g_telemMailbox;
        portEXIT_CRITICAL(&g_telemMux);

        for (int i = 0; i < 8; i++) {
            pkt.angles[i] = (int16_t)roundf(snap.angles[i] * 10.0f);
        }
        pkt.grabDeg     = (int16_t)roundf(snap.grabDeg * 10.0f);
        pkt.grabState   = (uint8_t)snap.grabState;
        pkt.irMask      = snap.snapshot.line.raw_mask;
        pkt.line_err    = (int16_t)roundf(snap.lineError * 10.0f);
        pkt.junction    = (uint8_t)snap.snapshot.line.junction;

        pkt.tofRawMm[0] = snap.snapshot.tof.front_raw_mm;
        pkt.tofRawMm[1] = snap.snapshot.tof.left_raw_mm;
        pkt.tofRawMm[2] = snap.snapshot.tof.right_raw_mm;

        pkt.tofLpfMm[0] = snap.snapshot.tof.front_lpf_mm;
        pkt.tofLpfMm[1] = snap.snapshot.tof.left_lpf_mm;
        pkt.tofLpfMm[2] = snap.snapshot.tof.right_lpf_mm;

        pkt.ax          = snap.snapshot.imu.ax;
        pkt.ay          = snap.snapshot.imu.ay;
        pkt.az          = snap.snapshot.imu.az;
        pkt.gx          = snap.snapshot.imu.gx;
        pkt.gy          = snap.snapshot.imu.gy;
        pkt.gz          = snap.snapshot.imu.gz;

        pkt.pitch_deg   = snap.snapshot.imu.pitch_deg;
        pkt.roll_deg    = snap.snapshot.imu.roll_deg;

        pkt.colorId     = snap.snapshot.color.color_id;
        pkt.colorRgb[0] = snap.snapshot.color.r;
        pkt.colorRgb[1] = snap.snapshot.color.g;
        pkt.colorRgb[2] = snap.snapshot.color.b;

        pkt.ctrlMode    = (uint8_t)currentMode;

        // 3. Send over UDP (Broadcast or registered unicast IP)
        IPAddress destIp = g_hasSpecificUdpTarget
            ? g_targetUdpIp
            : (WiFi.status() == WL_CONNECTED ? WiFi.broadcastIP() : IPAddress(192, 168, 4, 255));

        udpTelemetry.beginPacket(destIp, g_targetUdpPort);
        udpTelemetry.write((const uint8_t*)&pkt, sizeof(pkt));
        udpTelemetry.endPacket();

        // 4. Also push to connected WebSocket clients (for Web UI browser dashboard)
        if (ws.count() > 0) {
            if (xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
                for (const auto& client : ws.getClients()) {
                    if (client && client->status() == WS_CONNECTED && client->canSend()) {
                        client->binary((uint8_t*)&pkt, sizeof(pkt));
                    }
                }
                xSemaphoreGive(g_wsMutex);
            }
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
            if (doc["save"] | false) g_settings.saveLine();
            rcmd.type = CmdType::APPLY_SETTINGS;
            xQueueSend(g_cmdQueue, &rcmd, 0);
            sendAllSettingsWs();
        }
        else if (strcmp(cmd, "set_wall_pid") == 0) {
            if (!doc["kp"].isNull())        g_settings.wall.kp        = doc["kp"];
            if (!doc["ki"].isNull())        g_settings.wall.ki        = doc["ki"];
            if (!doc["kd"].isNull())        g_settings.wall.kd        = doc["kd"];
            if (!doc["max_steer"].isNull()) g_settings.wall.max_steer = doc["max_steer"];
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
            }
            if (doc["wall"].is<JsonObject>()) {
                JsonObject w = doc["wall"];
                if (!w["kp"].isNull())        g_settings.wall.kp        = w["kp"];
                if (!w["ki"].isNull())        g_settings.wall.ki        = w["ki"];
                if (!w["kd"].isNull())        g_settings.wall.kd        = w["kd"];
                if (!w["max_steer"].isNull()) g_settings.wall.max_steer = w["max_steer"];
                if (!w["speed"].isNull())     g_settings.wall.speed     = w["speed"];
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

            RobotCommand rcmd;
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

            RobotCommand rcmd; rcmd.type = CmdType::APPLY_SETTINGS;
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
            if (doc["save"] | true) g_settings.saveLine();

            RobotCommand rcmd; rcmd.type = CmdType::APPLY_SETTINGS;
            xQueueSend(g_cmdQueue, &rcmd, 0);
            sendAllSettingsWs();
            request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Line PID settings saved\"}");
        });

    // 5. POST /api/settings/wall - Calibrate Wall Following PID
    server.on("/api/settings/wall", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            if (!doc["kp"].isNull())        g_settings.wall.kp        = doc["kp"];
            if (!doc["ki"].isNull())        g_settings.wall.ki        = doc["ki"];
            if (!doc["kd"].isNull())        g_settings.wall.kd        = doc["kd"];
            if (!doc["max_steer"].isNull()) g_settings.wall.max_steer = doc["max_steer"];
            if (!doc["speed"].isNull())     g_settings.wall.speed     = doc["speed"];
            if (doc["save"] | true) g_settings.saveWall();

            RobotCommand rcmd; rcmd.type = CmdType::APPLY_SETTINGS;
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
            RobotCommand rcmd;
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
        RobotCommand rcmd; rcmd.type = CmdType::APPLY_SETTINGS;
        xQueueSend(g_cmdQueue, &rcmd, 0);
        sendAllSettingsWs();
        request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Settings reloaded from NVS Flash\"}");
    });

    // 11. POST /api/settings/reset - Factory Reset
    server.on("/api/settings/reset", HTTP_POST, [](AsyncWebServerRequest *request){
        g_settings.resetToFactory();
        RobotCommand rcmd; rcmd.type = CmdType::APPLY_SETTINGS;
        xQueueSend(g_cmdQueue, &rcmd, 0);
        sendAllSettingsWs();
        request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Reset to factory defaults\"}");
    });

    // 12. GET /api/sensors - Real-time JSON snapshot
    server.on("/api/sensors", HTTP_GET, [](AsyncWebServerRequest *request){
        TelemetryMailbox snap;
        portENTER_CRITICAL(&g_telemMux);
        snap = g_telemMailbox;
        portEXIT_CRITICAL(&g_telemMux);

        JsonDocument doc;
        doc["status"] = "ok";
        JsonObject line = doc["line"].to<JsonObject>();
        line["mask"]     = snap.snapshot.line.raw_mask;
        line["error_mm"] = snap.lineError;
        line["junction"] = junctionToString(snap.snapshot.line.junction);
        line["on_line"]  = snap.snapshot.line.on_line;

        JsonObject tof = doc["tof"].to<JsonObject>();
        tof["front_lpf"] = snap.snapshot.tof.front_lpf_mm;
        tof["front_raw"] = snap.snapshot.tof.front_raw_mm;
        tof["left_lpf"]  = snap.snapshot.tof.left_lpf_mm;
        tof["left_raw"]  = snap.snapshot.tof.left_raw_mm;
        tof["right_lpf"] = snap.snapshot.tof.right_lpf_mm;
        tof["right_raw"] = snap.snapshot.tof.right_raw_mm;

        JsonObject imu = doc["imu"].to<JsonObject>();
        imu["pitch"] = snap.snapshot.imu.pitch_deg;
        imu["roll"]  = snap.snapshot.imu.roll_deg;
        imu["ax"]    = snap.snapshot.imu.ax;
        imu["ay"]    = snap.snapshot.imu.ay;
        imu["az"]    = snap.snapshot.imu.az;
        imu["gx"]    = snap.snapshot.imu.gx;
        imu["gy"]    = snap.snapshot.imu.gy;
        imu["gz"]    = snap.snapshot.imu.gz;

        JsonObject color = doc["color"].to<JsonObject>();
        color["id"] = snap.snapshot.color.color_id;

        JsonObject gripper = doc["gripper"].to<JsonObject>();
        gripper["angle"] = snap.grabDeg;
        gripper["state"] = snap.grabState;

        String out;
        serializeJson(doc, out);
        request->send(200, "application/json", out);
    });

    // 13. POST /api/action - Motion execution
    server.on("/api/action", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total){
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
                return;
            }
            const char* act = doc["action"] | "stop";
            RobotCommand rcmd;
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
            RobotCommand rcmd;
            rcmd.type = CmdType::MODE;
            strncpy(rcmd.text, m, sizeof(rcmd.text) - 1);
            xQueueSend(g_cmdQueue, &rcmd, 0);
            request->send(200, "application/json", "{\"status\":\"ok\"}");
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
            RobotCommand rcmd;
            rcmd.type = CmdType::MODE;
            strncpy(rcmd.text, enable90 ? "follow_line_90" : "follow_line", sizeof(rcmd.text) - 1);
            xQueueSend(g_cmdQueue, &rcmd, 0);
            request->send(200, "application/json", enable90 ? "{\"status\":\"ok\",\"mode\":\"LINE_FOLLOW_90\"}" : "{\"status\":\"ok\",\"mode\":\"LINE_FOLLOW\"}");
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
            RobotCommand rcmd;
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
    memset(&g_telemMailbox, 0, sizeof(g_telemMailbox));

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
    gaitCtrl.setGait(GAIT_CREEP);
    gaitCtrl.stop();
    Serial.println("[ROBOT] Ready. Standing still, waiting for commands.");
    gaitCtrl.printStatus();

    // 7. Launch FreeRTOS Tasks
    xTaskCreatePinnedToCore(motionTask, "motionTask", 4096, NULL, 5, &hMotionTask, 1);
    xTaskCreatePinnedToCore(sensorTask, "sensorTask", 4096, NULL, 3, &hSensorTask, 1);
    xTaskCreatePinnedToCore(telemetryTask, "telemetryTask", 6144, NULL, 2, &hTelemetryTask, 0);

    Serial.println("[SYSTEM] FreeRTOS Multi-Core Tasks Launched Successfully.");
}

// -----------------------------------------------------------------------------
//  Main Loop (Supervisor Task, Core 1, Priority 1)
// -----------------------------------------------------------------------------
void loop() {
    // 1. Maintain WebSocket client table safely
    if (xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        ws.cleanupClients();
        xSemaphoreGive(g_wsMutex);
    }

    // 2. Periodic diagnostics / heartbeat (every 1 second)
    static unsigned long lastHeartbeatMs = 0;
    if (millis() - lastHeartbeatMs >= 1000) {
        lastHeartbeatMs = millis();
        Serial.printf("[HEARTBEAT] Core %d | Heap: %u | WS: %u | UDP: %s:%u | MotionStack: %u | SnsStack: %u | TelemStack: %u\n",
                      xPortGetCoreID(), ESP.getFreeHeap(), ws.count(),
                      g_targetUdpIp.toString().c_str(), g_targetUdpPort,
                      hMotionTask ? (unsigned int)(uxTaskGetStackHighWaterMark(hMotionTask) * 4) : 0,
                      hSensorTask ? (unsigned int)(uxTaskGetStackHighWaterMark(hSensorTask) * 4) : 0,
                      hTelemetryTask ? (unsigned int)(uxTaskGetStackHighWaterMark(hTelemetryTask) * 4) : 0);
    }

    // 3. Low priority delay yielding CPU to IDLE / loopTask
    vTaskDelay(pdMS_TO_TICKS(20));
}
