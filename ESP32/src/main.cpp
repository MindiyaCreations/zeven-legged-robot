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

#include "config.h"
#include "kinematics.h"
#include "servo_ctrl.h"
#include "sensors.h"
#include "web_ui.h"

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
        servos.servoTrim[i] = prefs.getFloat(k, 0.0f);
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

// Runtime state
enum class ControlMode { STOP, MANUAL_JOY, LINE_FOLLOW };
ControlMode currentMode = ControlMode::MANUAL_JOY;
JoyInput joyInput;

// Distance from the ground (mm) - controls the robot standing/walking body height
float groundDistance = GROUND_DISTANCE_DEFAULT;

// Leg lifting height (mm) - controls swing lift clearance off the ground
float legLiftHeight  = LIFT_HEIGHT_DEFAULT;

// Gait phase & timing
unsigned long lastGaitMs = 0;
unsigned long lastWsMs   = 0;
unsigned long lastSnsMs  = 0;
unsigned long lastCmdMs  = 0;  // Failsafe: timestamp of last meaningful command

// Deferred command flags (set in WS callback, consumed in loop())
volatile bool  flag_standPose     = false;
volatile bool  flag_rebuildLeg    = false;
volatile bool  flag_readColor     = false;
volatile bool  flag_broadcastNow  = false;
volatile bool  flag_stopRobot     = false;
volatile bool  flag_doGrab        = false;
volatile bool  flag_doRelease     = false;
volatile bool  flag_doAbortGrab   = false;

JointTargets currentTargets;
LegInfo      currentLegInfo[4];

// -----------------------------------------------------------------------------
//  Line Sensor Centroid Calculation (similar to line_sensor.py)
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
        // Keep last error direction to seek back towards the line
    } else {
        pid.on_line = true;
        pid.error_mm = weighted_sum / total_weight;
    }
}

// -----------------------------------------------------------------------------
//  WebSocket Broadcast (JSON Telemetry to Connected Clients)
// -----------------------------------------------------------------------------
void broadcastTelemetry() {
    if (ws.count() == 0) return;

    // Check if at least one client has an unblocked send queue
    bool canSendAny = false;
    for (auto c : ws.getClients()) {
        if (c && c->status() == WS_CONNECTED && c->canSend()) {
            canSendAny = true;
            break;
        }
    }
    if (!canSendAny) return;

    SensorSnapshot snap = sensors_snapshot();
    char buf[540];
    int len = snprintf(buf, sizeof(buf),
        "{\"angles\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],"
        "\"grab\":{\"deg\":%.1f,\"state\":%d},"
        "\"ir\":{\"hex\":\"0x%02X\",\"vals\":[%d,%d,%d,%d,%d,%d,%d,%d]},"
        "\"tof\":[{\"mm\":%u,\"hex\":\"0x%04X\"},{\"mm\":%u,\"hex\":\"0x%04X\"},{\"mm\":%u,\"hex\":\"0x%04X\"}],"
        "\"imu\":{\"ax\":%d,\"ay\":%d,\"az\":%d,\"gx\":%d,\"gy\":%d,\"gz\":%d,\"hex\":\"AX:0x%04X AY:0x%04X AZ:0x%04X\"},"
        "\"color\":{\"id\":%u,\"hex\":\"COLOR:0x0%u\"},"
        "\"line_err\":%.1f}",
        servos.lastDeg(0), servos.lastDeg(1), servos.lastDeg(2), servos.lastDeg(3),
        servos.lastDeg(4), servos.lastDeg(5), servos.lastDeg(6), servos.lastDeg(7),
        servos.lastDeg(CH_GRAB), (int)gaitCtrl.grabState,
        (unsigned int)snap.irMask,
        (snap.irMask >> 7) & 1, (snap.irMask >> 6) & 1, (snap.irMask >> 5) & 1, (snap.irMask >> 4) & 1,
        (snap.irMask >> 3) & 1, (snap.irMask >> 2) & 1, (snap.irMask >> 1) & 1, snap.irMask & 1,
        (unsigned int)snap.tofMm[0], (unsigned int)(snap.tofMm[0] & 0xFFFF),
        (unsigned int)snap.tofMm[1], (unsigned int)(snap.tofMm[1] & 0xFFFF),
        (unsigned int)snap.tofMm[2], (unsigned int)(snap.tofMm[2] & 0xFFFF),
        (int)snap.ax, (int)snap.ay, (int)snap.az,
        (int)snap.gx, (int)snap.gy, (int)snap.gz,
        (uint16_t)snap.ax, (uint16_t)snap.ay, (uint16_t)snap.az,
        (unsigned int)snap.colorId, (unsigned int)snap.colorId,
        pid.error_mm
    );

    if (len > 0 && len < (int)sizeof(buf)) {
        for (auto c : ws.getClients()) {
            if (c && c->status() == WS_CONNECTED && c->canSend()) {
                c->text(buf, (size_t)len);
            }
        }
    }
}

// -----------------------------------------------------------------------------
//  WebSocket Event Handler
//  IMPORTANT: This runs in the async_tcp task (different core/context from loop()).
//  It must NOT call any I2C, FastLED, or hardware functions directly.
//  Only set volatile flags and plain-old-data fields; loop() does the hardware work.
// -----------------------------------------------------------------------------
void handleWebSocketMessage(void* arg, uint8_t* data, size_t len) {
    AwsFrameInfo* info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, (const char*)data, len);
        if (err) {
            Serial.printf("[WS] JSON parse error: %s\n", err.c_str());
            return;
        }

        const char* cmd = doc["cmd"] | "";

        if (strcmp(cmd, "joy") == 0) {
            joyInput.vx = doc["vx"] | 0.0f;
            joyInput.vz = doc["vz"] | 0.0f;
            joyInput.active = (fabsf(joyInput.vx) > 0.05f || fabsf(joyInput.vz) > 0.05f);

            if (joyInput.active) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.handleJoy(joyInput.vx, joyInput.vz);
            } else {
                gaitCtrl.stop();
            }
            lastCmdMs = millis();
        }
        else if (strcmp(cmd, "params") == 0) {
            if (!doc["kp"].isNull())       pid.kp = doc["kp"];
            if (!doc["ki"].isNull())       pid.ki = doc["ki"];
            if (!doc["kd"].isNull())       pid.kd = doc["kd"];
            if (!doc["stride"].isNull())   gaitCtrl.stepLength = constrain((float)doc["stride"], STRIDE_MIN, STRIDE_MAX);
            if (!doc["turn_min"].isNull()) gaitCtrl.strideTurnMin = constrain((float)doc["turn_min"], TURN_STRIDE_MIN, TURN_STRIDE_MAX);
            if (!doc["turn_max"].isNull()) gaitCtrl.strideTurnMax = constrain((float)doc["turn_max"], TURN_STRIDE_MIN, TURN_STRIDE_MAX);
            if (!doc["ground"].isNull()) {
                groundDistance = constrain((float)doc["ground"], GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX);
                if (groundDistance != gaitCtrl.bodyHeightTarget) {
                    gaitCtrl.setGroundDistance(groundDistance);
                }
            }
            if (!doc["lift"].isNull()) {
                legLiftHeight = constrain((float)doc["lift"], LIFT_HEIGHT_MIN, LIFT_HEIGHT_MAX);
                gaitCtrl.setStepHeight(legLiftHeight);
            }
            if (!doc["cycle_ms"].isNull()) {
                gaitCtrl.cycleMs = constrain((int)doc["cycle_ms"], 250, 4000);
            }
            if (!doc["speed"].isNull()) {
                float spd = (float)doc["speed"];
                if (spd > 0.05f) {
                    if (spd <= 10.0f) {
                        pid.speed = spd * PID_SPEED_DEFAULT;
                        gaitCtrl.cycleMs = constrain((int)(1200.0f / spd), 250, 4000);
                    } else {
                        gaitCtrl.cycleMs = constrain((int)spd, 250, 4000);
                    }
                }
            }
            Serial.printf("[PARAMS] Speed:%.1f Cycle:%dms Ground:%.1f Lift:%.1f Stride:%.1f TurnMin:%.1f TurnMax:%.1f Kp:%.4f Ki:%.4f Kd:%.4f\n",
                          doc["speed"] | 1.0f, gaitCtrl.cycleMs,
                          gaitCtrl.bodyHeightTarget, gaitCtrl.stepHeight,
                          gaitCtrl.stepLength, gaitCtrl.strideTurnMin,
                          gaitCtrl.strideTurnMax, pid.kp, pid.ki, pid.kd);
        }
        else if (strcmp(cmd, "mode") == 0) {
            const char* m = doc["mode"] | "";
            if (strcmp(m, "follow_line") == 0) {
                currentMode = ControlMode::LINE_FOLLOW;
                gaitCtrl.walkForward();
            } else if (strcmp(m, "trot") == 0) {
                gaitCtrl.setGait(GAIT_TROT);
            } else if (strcmp(m, "creep") == 0 || strcmp(m, "walk") == 0) {
                gaitCtrl.setGait(GAIT_CREEP);
            }
            lastCmdMs = millis();
        }
        else if (strcmp(cmd, "read_color") == 0) {
            // Deferred: actual I2C/FastLED work happens in loop()
            flag_readColor = true;
        }
        else if (strcmp(cmd, "action") == 0) {
            const char* act = doc["action"] | "stop";
            if (strcmp(act, "front") == 0 || strcmp(act, "fwd") == 0) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.walkForward();
            } else if (strcmp(act, "back") == 0 || strcmp(act, "bwd") == 0) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.walkBackward();
            } else if (strcmp(act, "left") == 0) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.turnLeft();
            } else if (strcmp(act, "right") == 0) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.turnRight();
            } else {
                currentMode = ControlMode::STOP;
                gaitCtrl.stop();
                flag_standPose = true;  // deferred hardware call
            }
            lastCmdMs = millis();
        }
        else if (strcmp(cmd, "trims") == 0) {
            JsonArray arr = doc["trims"].as<JsonArray>();
            if (!arr.isNull() && arr.size() >= 8) {
                for (int i = 0; i < 8; i++) {
                    servos.servoTrim[i] = arr[i].as<float>();
                }
                if (doc["save"] | false) {
                    saveServoTrims();
                }
                // Immediately apply new trims to servos
                servos.write(currentTargets);
            }
            lastCmdMs = millis();
        }
        else if (strcmp(cmd, "get_trims") == 0) {
            char trimBuf[160];
            snprintf(trimBuf, sizeof(trimBuf),
                "{\"type\":\"trims\",\"trims\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}",
                servos.servoTrim[0], servos.servoTrim[1], servos.servoTrim[2], servos.servoTrim[3],
                servos.servoTrim[4], servos.servoTrim[5], servos.servoTrim[6], servos.servoTrim[7]
            );
            ws.textAll(trimBuf);
        }
        else if (strcmp(cmd, "grab") == 0 || (strcmp(cmd, "action") == 0 && strcmp(doc["action"] | "", "grab") == 0)) {
            flag_doGrab = true;
            lastCmdMs = millis();
        }
        else if (strcmp(cmd, "release") == 0 || (strcmp(cmd, "action") == 0 && strcmp(doc["action"] | "", "release") == 0)) {
            flag_doRelease = true;
            lastCmdMs = millis();
        }
        else if (strcmp(cmd, "abort_grab") == 0 || (strcmp(cmd, "action") == 0 && strcmp(doc["action"] | "", "abort_grab") == 0)) {
            flag_doAbortGrab = true;
            lastCmdMs = millis();
        }
        else if (strcmp(cmd, "stop") == 0) {
            currentMode = ControlMode::STOP;
            flag_doGrab = false;
            flag_doRelease = false;
            if (gaitCtrl.grabBusy()) {
                gaitCtrl.abortGrab();
            } else {
                gaitCtrl.stop();
                flag_standPose = true;  // deferred hardware call
            }
            lastCmdMs = millis();
        }
    }
}

void onWsEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
               AwsEventType type, void* arg, uint8_t* data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        Serial.printf("[WS] Client #%u connected\n", client->id());
        lastCmdMs = millis();  // reset failsafe timer on new connection

        // Send current trims to client upon connecting
        char trimBuf[160];
        snprintf(trimBuf, sizeof(trimBuf),
            "{\"type\":\"trims\",\"trims\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}",
            servos.servoTrim[0], servos.servoTrim[1], servos.servoTrim[2], servos.servoTrim[3],
            servos.servoTrim[4], servos.servoTrim[5], servos.servoTrim[6], servos.servoTrim[7]
        );
        client->text(trimBuf);
    } else if (type == WS_EVT_DISCONNECT) {
        Serial.printf("[WS] Client #%u disconnected\n", client->id());
        // Auto-stop on disconnect disabled for continuous walk mode
        /*
        if (ws.count() == 0) {
            currentMode = ControlMode::STOP;
            gaitCtrl.action = Action::STOP;
            flag_standPose = true;
        }
        */
    } else if (type == WS_EVT_DATA) {
        handleWebSocketMessage(arg, data, len);
    }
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

    // 1. Initialize Servos (PCA9685 I2C Channels 0..7)
    Serial.println("[INIT] Initializing PCA9685 8 servo channels...");
    servos.begin();
    loadServoTrims();

    // Neutral position (90 deg) first, then slowly raise body to stand
    for (uint8_t ch = 0; ch < 8; ch++) {
        servos.writeAngle(ch, 90.0f);
    }
    delay(500);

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

    // 2. Initialize Sensors (IR array, 3x ToF, IMU, Color)
    Serial.println("[INIT] Initializing sensors (I2C + GPIO)...");
    sensors_begin();

    // 3. Setup Wi-Fi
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

    // 4. Setup Async Web Server
    ws.onEvent(onWsEvent);
    server.addHandler(&ws);

    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send_P(200, "text/html", INDEX_HTML);
    });

    server.begin();
    Serial.println("[HTTP] Web server started on port 80.");

    lastGaitMs = millis();
    lastWsMs   = millis();
    lastSnsMs  = millis();
    lastCmdMs  = millis();

    // Start robot standing in neutral ready pose – DO NOT move until commanded
    currentMode = ControlMode::STOP;
    gaitCtrl.setGait(GAIT_CREEP);
    gaitCtrl.stop();
    Serial.println("[ROBOT] Ready. Standing still, waiting for user commands from Web UI or Serial.");
    gaitCtrl.printStatus();
}

// -----------------------------------------------------------------------------
//  Main Loop
// -----------------------------------------------------------------------------
void loop() {
    ws.cleanupClients();

    // Handle interactive Serial console commands ('w','b','s','a','d','+','-','t','c', etc.)
    gaitCtrl.handleSerial();

    unsigned long nowMs = millis();

    // ── 1. Deferred Hardware Commands from WebSocket Callback ───────────────
    if (flag_doGrab) {
        if (!gaitCtrl.grabBusy()) {
            if (gaitCtrl.robotAtRest()) {
                flag_doGrab = false;
                gaitCtrl.startGrab();
            } else {
                currentMode = ControlMode::STOP;
                gaitCtrl.stop();
            }
        } else {
            flag_doGrab = false;
        }
    }
    if (flag_doRelease) {
        if (!gaitCtrl.grabBusy()) {
            if (gaitCtrl.robotAtRest()) {
                flag_doRelease = false;
                gaitCtrl.startRelease();
            } else {
                currentMode = ControlMode::STOP;
                gaitCtrl.stop();
            }
        } else {
            flag_doRelease = false;
        }
    }
    if (flag_doAbortGrab) {
        flag_doAbortGrab = false;
        gaitCtrl.abortGrab();
    }
    if (flag_standPose) {
        flag_standPose = false;
        if (!gaitCtrl.grabBusy()) {
            gaitCtrl.stop();
            gaitCtrl.standPose(currentTargets);
            servos.write(currentTargets);
        }
    }
    if (flag_rebuildLeg) {
        flag_rebuildLeg = false;
        gaitCtrl.rebuildLeg();
    }
    if (flag_readColor) {
        flag_readColor = false;
        uint8_t c = sensors_read_color();
        Serial.printf("[COLOR] Reading: %u (0=Red, 1=Green, 2=Blue)\n", c);
        broadcastTelemetry();
    }

    // ── 2. Sensor Read Loop (50 Hz / 20 ms) ──────────────────────────────────
    if (nowMs - lastSnsMs >= 20) {
        lastSnsMs = nowMs;
        sensors_read();
        computeLineError();
    }

    // ── 3. Servo & Motion Control Loop (50 Hz / 20 ms matching TICK_MS) ──────
    if (nowMs - lastGaitMs >= TICK_MS) {
        unsigned long dt = nowMs - lastGaitMs;
        lastGaitMs = nowMs;
        if (dt > 100) dt = 100;

        if (currentMode == ControlMode::LINE_FOLLOW) {
            float steering = pid.kp * pid.error_mm;
            gaitCtrl.steerTarget  = fmaxf(-1.0f, fminf(1.0f, steering));
            gaitCtrl.strideTarget = 1.0f;
            gaitCtrl.liftTarget   = 1.0f;
        } else if (currentMode == ControlMode::STOP) {
            if (!gaitCtrl.grabBusy()) {
                gaitCtrl.stop();
            }
        }

        gaitCtrl.update(dt, currentTargets, currentLegInfo);
        servos.write(currentTargets);
    }

    // ── 4. WebSocket Telemetry Push (10 Hz / 100 ms) ─────────────────────────
    if (nowMs - lastWsMs >= WS_SEND_MS) {
        lastWsMs = nowMs;
        broadcastTelemetry();
    }
}
