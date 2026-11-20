// =============================================================================
//  main.cpp  –  ESP32-S3 Quadruped Robot Core Controller
//  PlatformIO / Arduino Framework
// =============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#include "config.h"
#include "kinematics.h"
#include "servo_ctrl.h"
#include "sensors.h"
#include "web_ui_gz.h"

// -----------------------------------------------------------------------------
//  Global Objects
// -----------------------------------------------------------------------------
AsyncWebServer    server(WEB_PORT);
AsyncWebSocket    ws("/ws");

ServoController   servos;
GaitController    gaitCtrl;
Preferences       prefs;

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

void saveServoTrims() {
    prefs.begin("trims", false);
    for (int i = 0; i < 8; i++) {
        char k[8];
        snprintf(k, sizeof(k), "t%d", i);
        prefs.putFloat(k, servos.servoTrim[i]);
    }
    prefs.end();
    Serial.println("[TRIMS] Saved to NVS flash successfully.");
}

// PID Line-Following Controller State
struct PIDState {
    float kp           = PID_KP_DEFAULT;
    float ki           = PID_KI_DEFAULT;
    float kd           = PID_KD_DEFAULT;
    float max_steering = PID_MAX_STEERING_DEF;
    float speed        = PID_SPEED_DEFAULT;

    float integral     = 0.0f;
    float last_error   = 0.0f;
    float error_mm     = 0.0f;
    bool  on_line      = false;
} pid;

// -----------------------------------------------------------------------------
//  FreeRTOS Inter-Task Communication & Data Structures
// -----------------------------------------------------------------------------

// Runtime control mode
enum class ControlMode { STOP, MANUAL_JOY, LINE_FOLLOW };
ControlMode currentMode = ControlMode::MANUAL_JOY;
JoyInput    joyInput;

// Robot distance/height controls
float groundDistance = GROUND_DISTANCE_DEFAULT;
float legLiftHeight  = LIFT_HEIGHT_DEFAULT;
unsigned long lastCmdMs = 0;

// Command Types for FreeRTOS Queue
enum class CmdType {
    JOY,
    ACTION,
    MODE,
    PARAMS,
    TRIMS,
    GRAB,
    RELEASE,
    ABORT_GRAB,
    STOP,
    READ_COLOR,
    AUTO_LEVEL,
    RESET_TRIMS
};

// Forward declaration
void autoLevelWithIMU();

struct RobotCommand {
    CmdType type;
    float joy_vx;
    float joy_vz;
    char text[16];
    struct {
        float kp, ki, kd;
        float stride, turn_min, turn_max, ground, lift;
        int cycle_ms;
        float speed;
        bool has_kp, has_ki, has_kd, has_stride, has_turn_min, has_turn_max, has_ground, has_lift, has_cycle_ms, has_speed;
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
//  Line Sensor Centroid Calculation (Yahboom 8-ch tracking)
// -----------------------------------------------------------------------------
void computeLineError() {
    const float* readings = sensors_get_ir_vals();
    // 8 sensor offsets in mm: [-38.5, -27.5, -16.5, -5.5, +5.5, +16.5, +27.5, +38.5]
    static const float offsets[8] = {-38.5f, -27.5f, -16.5f, -5.5f, 5.5f, 16.5f, 27.5f, 38.5f};

    float total_weight = 0.0f;
    float weighted_sum = 0.0f;

    for (int i = 0; i < 8; i++) {
        total_weight += readings[i];
        weighted_sum += readings[i] * offsets[i];
    }

    if (total_weight < 0.2f) {
        pid.on_line = false;
    } else {
        pid.on_line = true;
        pid.error_mm = weighted_sum / total_weight;
    }
}

// -----------------------------------------------------------------------------
//  Command Processor (Runs strictly on Core 1 inside motionTask)
// -----------------------------------------------------------------------------
void processCommand(const RobotCommand &cmd) {
    switch (cmd.type) {
        case CmdType::JOY:
            joyInput.vx = cmd.joy_vx;
            joyInput.vz = cmd.joy_vz;
            joyInput.active = (fabsf(cmd.joy_vx) > 0.05f || fabsf(cmd.joy_vz) > 0.05f);
            if (joyInput.active) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.handleJoy(joyInput.vx, joyInput.vz);
            } else {
                gaitCtrl.stop();
            }
            lastCmdMs = millis();
            break;

        case CmdType::ACTION:
            if (strcmp(cmd.text, "front") == 0 || strcmp(cmd.text, "fwd") == 0) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.walkForward();
            } else if (strcmp(cmd.text, "back") == 0 || strcmp(cmd.text, "bwd") == 0) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.walkBackward();
            } else if (strcmp(cmd.text, "left") == 0) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.turnLeft();
            } else if (strcmp(cmd.text, "right") == 0) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.turnRight();
            } else {
                currentMode = ControlMode::STOP;
                gaitCtrl.stop();
                gaitCtrl.standPose(currentTargets);
                servos.write(currentTargets);
            }
            lastCmdMs = millis();
            break;

        case CmdType::MODE:
            if (strcmp(cmd.text, "follow_line") == 0) {
                currentMode = ControlMode::LINE_FOLLOW;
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
            if (cmd.params.has_turn_min) gaitCtrl.strideTurnMin = cmd.params.turn_min;
            if (cmd.params.has_turn_max) gaitCtrl.strideTurnMax = cmd.params.turn_max;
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
                pid.speed = cmd.params.speed * PID_SPEED_DEFAULT;
            }
            break;

        case CmdType::TRIMS:
            for (int i = 0; i < 8; i++) {
                servos.servoTrim[i] = cmd.trims.values[i];
            }
            if (cmd.trims.save) {
                saveServoTrims();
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

        case CmdType::AUTO_LEVEL:
            autoLevelWithIMU();
            {
                char trimBuf[160];
                snprintf(trimBuf, sizeof(trimBuf),
                    "{\"type\":\"trims\",\"trims\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}",
                    servos.servoTrim[0], servos.servoTrim[1], servos.servoTrim[2], servos.servoTrim[3],
                    servos.servoTrim[4], servos.servoTrim[5], servos.servoTrim[6], servos.servoTrim[7]
                );
                if (xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                    ws.textAll(trimBuf);
                    xSemaphoreGive(g_wsMutex);
                }
            }
            lastCmdMs = millis();
            break;

        case CmdType::RESET_TRIMS:
            for (int i = 0; i < 8; i++) {
                servos.servoTrim[i] = 0.0f;
            }
            gaitCtrl.standPose(currentTargets);
            servos.write(currentTargets);
            {
                char trimBuf[160];
                snprintf(trimBuf, sizeof(trimBuf),
                    "{\"type\":\"trims\",\"trims\":[0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0]}"
                );
                if (xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                    ws.textAll(trimBuf);
                    xSemaphoreGive(g_wsMutex);
                }
            }
            lastCmdMs = millis();
            break;
    }
}

// -----------------------------------------------------------------------------
//  TASK 1: motionTask (Core 1, Priority 5)
//  Real-Time 50 Hz Gait Kinematics & Direct Hardware Servo PWM Control
// -----------------------------------------------------------------------------
void motionTask(void* pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(TICK_MS); // 20 ms = 50 Hz matching servo PWM period

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // 1. Process all queued commands from Web UI & Serial
        RobotCommand cmd;
        while (xQueueReceive(g_cmdQueue, &cmd, 0) == pdTRUE) {
            processCommand(cmd);
        }

        // 2. Interactive Serial console input ('w','b','s','a','d', etc.)
        if (Serial.available()) {
            gaitCtrl.handleSerial();
        }

        // 3. Closed-Loop Line Follow Steering
        if (currentMode == ControlMode::LINE_FOLLOW) {
            float err;
            portENTER_CRITICAL(&g_telemMux);
            err = g_telemMailbox.lineError;
            portEXIT_CRITICAL(&g_telemMux);

            float steering = pid.kp * err;
            gaitCtrl.steerTarget  = fmaxf(-1.0f, fminf(1.0f, steering));
            gaitCtrl.strideTarget = 1.0f;
            gaitCtrl.liftTarget   = 1.0f;
        } else if (currentMode == ControlMode::STOP) {
            if (!gaitCtrl.grabBusy()) {
                gaitCtrl.stop();
            }
        }

        // 4. Failsafe: stop if in manual joystick mode and no command received for CMD_TIMEOUT_MS
        if (currentMode == ControlMode::MANUAL_JOY && joyInput.active) {
            if (millis() - lastCmdMs > CMD_TIMEOUT_MS) {
                joyInput.active = false;
                joyInput.vx = 0.0f;
                joyInput.vz = 0.0f;
                gaitCtrl.stop();
            }
        }

        // 5. Update kinematics & drive hardware servos (LEDC PWM)
        gaitCtrl.update(TICK_MS, currentTargets, currentLegInfo);
        servos.write(currentTargets);

        // 6. Update shared telemetry mailbox with latest joint angles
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

        // 1. Read I2C sensors & compute line error
        sensors_read();
        computeLineError();

        // 2. Handle on-demand color sensor read if requested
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
//  Compact Binary Telemetry Packet (43 bytes, little-endian, zero heap overhead)
// -----------------------------------------------------------------------------
struct __attribute__((packed)) BinaryTelemetryPacket {
    uint8_t  magic;         // 0xAA (1 byte)
    uint8_t  type;          // 0x01 = telemetry (1 byte)
    int16_t  angles[8];     // 0.1 deg precision (-1800..+1800) -> 16 bytes
    int16_t  grabDeg;       // 0.1 deg precision                -> 2 bytes
    uint8_t  grabState;     // 0..6                             -> 1 byte
    uint8_t  irMask;        // 8-bit tracking sensor mask       -> 1 byte
    uint16_t tofMm[3];      // 0..65535 mm                      -> 6 bytes
    int16_t  ax, ay, az;    // mg (-2000..+2000)                -> 6 bytes
    int16_t  gx, gy, gz;    // mdeg/s                           -> 6 bytes
    uint8_t  colorId;       // 0=Red, 1=Green, 2=Blue           -> 1 byte
    int16_t  line_err;      // 0.1 mm precision                 -> 2 bytes
};

// -----------------------------------------------------------------------------
//  TASK 3: telemetryTask (Core 0, Priority 2)
//  Asynchronous 10 Hz Compact Binary WebSocket Telemetry Broadcast (43 bytes)
// -----------------------------------------------------------------------------
void telemetryTask(void* pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(100); // 100 ms = 10 Hz

    BinaryTelemetryPacket pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic = 0xAA;
    pkt.type  = 0x01;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        if (ws.count() == 0) continue;

        TelemetryMailbox snap;
        portENTER_CRITICAL(&g_telemMux);
        snap = g_telemMailbox;
        portEXIT_CRITICAL(&g_telemMux);

        for (int i = 0; i < 8; i++) {
            pkt.angles[i] = (int16_t)roundf(snap.angles[i] * 10.0f);
        }
        pkt.grabDeg   = (int16_t)roundf(snap.grabDeg * 10.0f);
        pkt.grabState = (uint8_t)snap.grabState;
        pkt.irMask    = snap.snapshot.irMask;
        for (int i = 0; i < 3; i++) {
            pkt.tofMm[i] = snap.snapshot.tofMm[i];
        }
        pkt.ax = snap.snapshot.ax;
        pkt.ay = snap.snapshot.ay;
        pkt.az = snap.snapshot.az;
        pkt.gx = snap.snapshot.gx;
        pkt.gy = snap.snapshot.gy;
        pkt.gz = snap.snapshot.gz;
        pkt.colorId = snap.snapshot.colorId;
        pkt.line_err = (int16_t)roundf(snap.lineError * 10.0f);

        if (xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            ws.binaryAll((uint8_t*)&pkt, sizeof(pkt));
            xSemaphoreGive(g_wsMutex);
        }
    }
}

// -----------------------------------------------------------------------------
//  WebSocket Event & Message Handlers (Core 0, async_tcp Task)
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

        if (strcmp(cmd, "joy") == 0) {
            rcmd.type = CmdType::JOY;
            rcmd.joy_vx = doc["vx"] | 0.0f;
            rcmd.joy_vz = doc["vz"] | 0.0f;
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "params") == 0) {
            rcmd.type = CmdType::PARAMS;
            if (!doc["kp"].isNull())       { rcmd.params.kp = doc["kp"]; rcmd.params.has_kp = true; }
            if (!doc["ki"].isNull())       { rcmd.params.ki = doc["ki"]; rcmd.params.has_ki = true; }
            if (!doc["kd"].isNull())       { rcmd.params.kd = doc["kd"]; rcmd.params.has_kd = true; }
            if (!doc["stride"].isNull())   { rcmd.params.stride = constrain((float)doc["stride"], STRIDE_MIN, STRIDE_MAX); rcmd.params.has_stride = true; }
            if (!doc["turn_min"].isNull()) { rcmd.params.turn_min = constrain((float)doc["turn_min"], TURN_STRIDE_MIN, TURN_STRIDE_MAX); rcmd.params.has_turn_min = true; }
            if (!doc["turn_max"].isNull()) { rcmd.params.turn_max = constrain((float)doc["turn_max"], TURN_STRIDE_MIN, TURN_STRIDE_MAX); rcmd.params.has_turn_max = true; }
            if (!doc["ground"].isNull())   { rcmd.params.ground = constrain((float)doc["ground"], GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX); rcmd.params.has_ground = true; }
            if (!doc["lift"].isNull())     { rcmd.params.lift = constrain((float)doc["lift"], LIFT_HEIGHT_MIN, LIFT_HEIGHT_MAX); rcmd.params.has_lift = true; }
            if (!doc["cycle_ms"].isNull()) { rcmd.params.cycle_ms = constrain((int)doc["cycle_ms"], 250, 4000); rcmd.params.has_cycle_ms = true; }
            if (!doc["speed"].isNull())    { rcmd.params.speed = (float)doc["speed"]; rcmd.params.has_speed = true; }
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "mode") == 0) {
            rcmd.type = CmdType::MODE;
            strncpy(rcmd.text, doc["mode"] | "", sizeof(rcmd.text) - 1);
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "read_color") == 0) {
            rcmd.type = CmdType::READ_COLOR;
            xQueueSend(g_cmdQueue, &rcmd, 0);
        }
        else if (strcmp(cmd, "action") == 0) {
            rcmd.type = CmdType::ACTION;
            strncpy(rcmd.text, doc["action"] | "stop", sizeof(rcmd.text) - 1);
            xQueueSend(g_cmdQueue, &rcmd, 0);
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
            char trimBuf[160];
            snprintf(trimBuf, sizeof(trimBuf),
                "{\"type\":\"trims\",\"trims\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}",
                servos.servoTrim[0], servos.servoTrim[1], servos.servoTrim[2], servos.servoTrim[3],
                servos.servoTrim[4], servos.servoTrim[5], servos.servoTrim[6], servos.servoTrim[7]
            );
            if (xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                ws.textAll(trimBuf);
                xSemaphoreGive(g_wsMutex);
            }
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
        else if (strcmp(cmd, "auto_level") == 0) {
            rcmd.type = CmdType::AUTO_LEVEL;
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

        // Send current trims to client upon connecting
        char trimBuf[160];
        snprintf(trimBuf, sizeof(trimBuf),
            "{\"type\":\"trims\",\"trims\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}",
            servos.servoTrim[0], servos.servoTrim[1], servos.servoTrim[2], servos.servoTrim[3],
            servos.servoTrim[4], servos.servoTrim[5], servos.servoTrim[6], servos.servoTrim[7]
        );
        if (xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            client->text(trimBuf);
            xSemaphoreGive(g_wsMutex);
        }
    } else if (type == WS_EVT_DISCONNECT) {
        Serial.printf("[WS] Client #%u disconnected\n", client->id());
    } else if (type == WS_EVT_DATA) {
        handleWebSocketMessage(arg, data, len);
    }
}

// -----------------------------------------------------------------------------
//  Auto-Leveling via Bosch BMI160 IMU (Applied to RAM trims, NVS untouched)
// -----------------------------------------------------------------------------
void autoLevelWithIMU() {
    Serial.println("\n=======================================================");
    Serial.println("  [AUTO-LEVEL] Checking IMU to level the robot body... ");
    Serial.println("=======================================================");

    // Sample IMU 35 times over ~350ms to get an accurate average
    float sumPitch = 0.0f, sumRoll = 0.0f;
    int samples = 0;

    for (int i = 0; i < 35; i++) {
        float p = 0.0f, r = 0.0f;
        if (hSensorTask == NULL) {
            sensors_read();
            if (sensors_get_pitch_roll(p, r)) {
                if (i >= 5) {
                    sumPitch += p;
                    sumRoll  += r;
                    samples++;
                }
            }
        } else {
            portENTER_CRITICAL(&g_telemMux);
            int16_t ax = g_telemMailbox.snapshot.ax;
            int16_t ay = g_telemMailbox.snapshot.ay;
            int16_t az = g_telemMailbox.snapshot.az;
            portEXIT_CRITICAL(&g_telemMux);

            float ax_g = (float)ax / 1000.0f;
            float ay_g = (float)ay / 1000.0f;
            float az_g = (float)az / 1000.0f;
            float denom = sqrtf(ay_g * ay_g + az_g * az_g);
            if (denom > 0.01f || fabsf(az_g) > 0.01f) {
                p = atan2f(-ax_g, denom) * 180.0f / (float)M_PI;
                r = atan2f(ay_g, az_g) * 180.0f / (float)M_PI;
                if (i >= 5) {
                    sumPitch += p;
                    sumRoll  += r;
                    samples++;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    if (samples == 0) {
        Serial.println("  [WARN] IMU not ready. Skipping auto-level.");
        return;
    }

    float pitch = sumPitch / (float)samples;
    float roll  = sumRoll  / (float)samples;
    Serial.printf("  • Initial Body Tilt: Pitch = %+5.1f deg, Roll = %+5.1f deg\n", pitch, roll);

    if (fabsf(pitch) < 0.5f && fabsf(roll) < 0.5f) {
        Serial.println("  [OK] Robot is already flat (within +/-0.5 deg). No adjustment needed.");
        return;
    }

    // Clamp extreme angles in case of false readings or steep incline
    pitch = constrain(pitch, -15.0f, 15.0f);
    roll  = constrain(roll,  -15.0f, 15.0f);

    // Height offsets in mm:
    // Pitch > 0 = nose up -> Front legs must lower, Rear legs extend
    // Roll  > 0 = tilt right -> Right legs must extend, Left legs lower
    float dz_pitch = 1.20f * pitch;
    float dz_roll  = 0.95f * roll;

    float dH_FL = constrain(-dz_pitch - dz_roll, -12.0f, 12.0f);
    float dH_FR = constrain(-dz_pitch + dz_roll, -12.0f, 12.0f);
    float dH_RL = constrain(+dz_pitch - dz_roll, -12.0f, 12.0f);
    float dH_RR = constrain(+dz_pitch + dz_roll, -12.0f, 12.0f);

    constexpr float DEG_PER_MM = 0.66f;

    // Apply live trim deltas in RAM (NVS flash untouched)
    // Front Left (Ch 0: Front Motor, Ch 1: Rear Motor)
    servos.servoTrim[0] += dH_FL * DEG_PER_MM;
    servos.servoTrim[1] -= dH_FL * DEG_PER_MM;

    // Back Left  (Ch 2: Front Motor, Ch 3: Rear Motor)
    servos.servoTrim[2] += dH_RL * DEG_PER_MM;
    servos.servoTrim[3] -= dH_RL * DEG_PER_MM;

    // Front Right (Ch 4: Front Motor, Ch 5: Rear Motor)
    servos.servoTrim[4] -= dH_FR * DEG_PER_MM;
    servos.servoTrim[5] += dH_FR * DEG_PER_MM;

    // Back Right (Ch 6: Front Motor, Ch 7: Rear Motor)
    servos.servoTrim[6] -= dH_RR * DEG_PER_MM;
    servos.servoTrim[7] += dH_RR * DEG_PER_MM;

    // Clamp trims to safe +/-15 deg
    for (int i = 0; i < 8; i++) {
        servos.servoTrim[i] = constrain(servos.servoTrim[i], -15.0f, 15.0f);
    }

    // Command newly leveled angles immediately
    gaitCtrl.standPose(currentTargets);
    servos.write(currentTargets);
    delay(200);

    // Quick verification
    float finalPitch = 0.0f, finalRoll = 0.0f;
    if (hSensorTask == NULL) {
        sensors_read();
        sensors_get_pitch_roll(finalPitch, finalRoll);
    } else {
        vTaskDelay(pdMS_TO_TICKS(50));
        portENTER_CRITICAL(&g_telemMux);
        int16_t ax = g_telemMailbox.snapshot.ax;
        int16_t ay = g_telemMailbox.snapshot.ay;
        int16_t az = g_telemMailbox.snapshot.az;
        portEXIT_CRITICAL(&g_telemMux);
        float ax_g = (float)ax / 1000.0f;
        float ay_g = (float)ay / 1000.0f;
        float az_g = (float)az / 1000.0f;
        finalPitch = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * 180.0f / (float)M_PI;
        finalRoll  = atan2f(ay_g, az_g) * 180.0f / (float)M_PI;
    }
    Serial.printf("  • Leveled Result  : Pitch = %+5.1f deg, Roll = %+5.1f deg\n", finalPitch, finalRoll);
    Serial.println("  [OK] Applied live auto-level trims to RAM (NVS flash untouched).");
    Serial.println("=======================================================\n");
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

    // Check previous reset reason
    esp_reset_reason_t rstReason = esp_reset_reason();
    Serial.printf("[SYSTEM] Boot reset code: %d\n", rstReason);
    if (rstReason == ESP_RST_BROWNOUT) {
        Serial.println("[ALERT] Previous reset was caused by BROWNOUT! (Servo current surge pulled down 5V/3.3V rail)");
    } else if (rstReason == ESP_RST_PANIC) {
        Serial.println("[ALERT] Previous reset was caused by SOFTWARE PANIC / EXCEPTION!");
    }

    // Disable the sensitive software brownout detector on ESP32-S3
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

    // 1. Initialize Direct ESP32-S3 PWM Servos
    Serial.println("[INIT] Initializing Direct ESP32-S3 Hardware PWM Servos (LEDC & MCPWM)...");
    servos.begin();
    loadServoTrims();

    // Neutral position (90 deg) first, then slowly raise body to stand
    for (uint8_t ch = 0; ch < 8; ch++) {
        servos.writeAngle(ch, 90.0f);
    }
    delay(400);

    // 2. Initialize Sensors (Dual I2C, 3x ToF, BMI160, Color)
    Serial.println("[INIT] Initializing sensors (Dual I2C + GPIO)...");
    sensors_begin();

    // Stand up sequence (smoothly raises body from HIGHT_LOW to target ground distance)
    gaitCtrl.setGroundDistance(groundDistance);
    for (int h = (int)HIGHT_LOW; h <= (int)groundDistance; h++) {
        gaitCtrl.bodyHeightNow = (float)h;
        gaitCtrl.standPose(currentTargets);
        servos.write(currentTargets);
        delay(20);
    }
    gaitCtrl.bodyHeightNow = groundDistance;
    delay(300);

    // 3. Auto-level the robot using BMI160 IMU (Adjusts trims in RAM directly, not saving to NVS)
    autoLevelWithIMU();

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
        // Fallback to Access Point mode so website is always accessible
        Serial.println("\n[WIFI] Connection failed. Starting AP: Zeven_ESP32_Robot");
        WiFi.mode(WIFI_AP);
        WiFi.softAP("Zeven_ESP32_Robot", "12345678");
        Serial.printf("[WIFI] AP IP: %s\n", WiFi.softAPIP().toString().c_str());
    }

    // 5. Setup Async Web Server
    ws.onEvent(onWsEvent);
    server.addHandler(&ws);

    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        AsyncWebServerResponse *response = request->beginResponse_P(200, "text/html", INDEX_HTML_GZ, INDEX_HTML_GZ_LEN);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    });

    server.begin();
    Serial.println("[HTTP] Web server started on port 80.");

    lastCmdMs = millis();

    // Start robot standing in neutral ready pose – DO NOT move until commanded
    currentMode = ControlMode::STOP;
    gaitCtrl.setGait(GAIT_CREEP);
    gaitCtrl.stop();
    Serial.println("[ROBOT] Ready. Standing still, waiting for user commands from Web UI or Serial.");
    gaitCtrl.printStatus();

    // 6. Launch Dedicated FreeRTOS Multi-Core Tasks
    // motionTask: Core 1, Priority 5 (High Priority Real-Time Motion Control - 50 Hz)
    xTaskCreatePinnedToCore(motionTask, "motionTask", 4096, NULL, 5, &hMotionTask, 1);

    // sensorTask: Core 1, Priority 3 (Medium Priority I2C Sensor Acquisition - 50 Hz)
    xTaskCreatePinnedToCore(sensorTask, "sensorTask", 4096, NULL, 3, &hSensorTask, 1);

    // telemetryTask: Core 0, Priority 2 (Low Priority JSON Serialization & WebSocket Tx - 10 Hz)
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
        Serial.printf("[HEARTBEAT] Core %d | Heap: %u | WS: %u | MotionStack: %u | SnsStack: %u | TelemStack: %u\n",
                      xPortGetCoreID(), ESP.getFreeHeap(), ws.count(),
                      hMotionTask ? (unsigned int)(uxTaskGetStackHighWaterMark(hMotionTask) * 4) : 0,
                      hSensorTask ? (unsigned int)(uxTaskGetStackHighWaterMark(hSensorTask) * 4) : 0,
                      hTelemetryTask ? (unsigned int)(uxTaskGetStackHighWaterMark(hTelemetryTask) * 4) : 0);
    }

    // 3. Low priority delay yielding CPU to IDLE / loopTask
    vTaskDelay(pdMS_TO_TICKS(20));
}
