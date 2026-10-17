// =============================================================================
//  main.cpp  –  ESP32-S3 Quadruped Robot Core Controller
//  PlatformIO / Arduino Framework
// =============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>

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

// Gait phase tracking
float gaitPhase = 0.0f;
unsigned long lastGaitUs = 0;
unsigned long lastWsMs   = 0;
unsigned long lastSnsMs  = 0;
unsigned long lastCmdMs  = 0;  // Failsafe: timestamp of last meaningful command

// Deferred command flags (set in WS callback, consumed in loop())
volatile bool  flag_standPose     = false;
volatile bool  flag_rebuildLeg    = false;
volatile bool  flag_readColor     = false;
volatile bool  flag_broadcastNow  = false;
volatile bool  flag_stopRobot     = false;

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

    JsonDocument doc;

    // Joint Angles (deg)
    JsonArray angles = doc["angles"].to<JsonArray>();
    for (int i = 0; i < 8; i++) {
        angles.add(round(servos.lastDeg(i) * 10.0f) / 10.0f);
    }

    // Hex strings: ArduinoJson stores const char* by pointer.
    // sensors_get_*_hex() now each use their own static buffer (fixed),
    // but wrapping in String copies the data into the JSON document.
    JsonObject irObj = doc["ir"].to<JsonObject>();
    irObj["hex"] = String(sensors_get_ir_hex());
    JsonArray irVals = irObj["vals"].to<JsonArray>();
    const float* rawIr = sensors_get_ir_vals();
    for (int i = 0; i < 8; i++) irVals.add(rawIr[i]);

    // ToF Sensors (Front, Left, Right)
    JsonArray tofArr = doc["tof"].to<JsonArray>();
    for (int i = 0; i < 3; i++) {
        JsonObject t = tofArr.add<JsonObject>();
        t["mm"]  = sensors_get_tof_mm(i);
        t["hex"] = String(sensors_get_tof_hex(i));
    }

    // IMU
    JsonObject imuObj = doc["imu"].to<JsonObject>();
    imuObj["hex"] = String(sensors_get_imu_hex());
    SensorSnapshot snap = sensors_snapshot();
    imuObj["ax"] = snap.ax;
    imuObj["ay"] = snap.ay;
    imuObj["az"] = snap.az;
    imuObj["gx"] = snap.gx;
    imuObj["gy"] = snap.gy;
    imuObj["gz"] = snap.gz;

    // Color
    JsonObject colorObj = doc["color"].to<JsonObject>();
    colorObj["hex"] = String(sensors_get_color_hex());
    colorObj["id"]  = snap.colorId;
    colorObj["r"]   = snap.cr;
    colorObj["g"]   = snap.cg;
    colorObj["b"]   = snap.cb;

    doc["line_err"] = pid.error_mm;

    String jsonStr;
    serializeJson(doc, jsonStr);
    ws.textAll(jsonStr);
}

// -----------------------------------------------------------------------------
//  WebSocket Event Handler
// -----------------------------------------------------------------------------
// -----------------------------------------------------------------------------
//  WebSocket Event Handler
//  IMPORTANT: This runs in the async_tcp task (different core/context from loop()).
//  It must NOT call any I2C, FastLED, or hardware functions directly.
//  Only set volatile flags and plain-old-data fields; loop() does the hardware work.
// -----------------------------------------------------------------------------
void handleWebSocketMessage(void* arg, uint8_t* data, size_t len) {
    AwsFrameInfo* info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
        data[len] = 0;
        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, (char*)data);
        if (err) return;

        const char* cmd = doc["cmd"] | "";

        if (strcmp(cmd, "joy") == 0) {
            joyInput.vx = doc["vx"] | 0.0f;
            joyInput.vz = doc["vz"] | 0.0f;
            joyInput.active = (fabsf(joyInput.vx) > 0.05f || fabsf(joyInput.vz) > 0.05f);

            if (joyInput.active) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.action = Action::JOY;
            } else {
                gaitCtrl.action = Action::STOP;
            }
            lastCmdMs = millis();
        }
        else if (strcmp(cmd, "params") == 0) {
            if (!doc["kp"].isNull())       pid.kp = doc["kp"];
            if (!doc["ki"].isNull())       pid.ki = doc["ki"];
            if (!doc["kd"].isNull())       pid.kd = doc["kd"];
            // Clamp stride/turn params to safe hardware ranges
            if (!doc["stride"].isNull())   gaitCtrl.stride       = constrain((float)doc["stride"],   STRIDE_MIN,      STRIDE_MAX);
            if (!doc["turn_min"].isNull()) gaitCtrl.strideTurnMin= constrain((float)doc["turn_min"],  TURN_STRIDE_MIN, TURN_STRIDE_MAX);
            if (!doc["turn_max"].isNull()) gaitCtrl.strideTurnMax= constrain((float)doc["turn_max"],  TURN_STRIDE_MIN, TURN_STRIDE_MAX);
            if (!doc["ground"].isNull()) {
                // FIX: groundHeight only affects trajectory offsets, NOT the IK standing reference.
                // The standing reference is fixed to GEOM_GND (calibrated hardware geometry).
                // Clamping to reasonable mechanical range.
                gaitCtrl.groundHeight = constrain((float)doc["ground"], 30.0f, 80.0f);
                // Do NOT call rebuildLeg() here — that would change stand angles mid-walk.
                // rebuildLeg() is only needed if you want to re-calibrate for a new ground height.
            }
            Serial.printf("[PARAMS] Kp:%.4f Ki:%.4f Kd:%.4f Stride:%.1f TurnMin:%.1f TurnMax:%.1f Ground:%.1f\n",
                          pid.kp, pid.ki, pid.kd, gaitCtrl.stride,
                          gaitCtrl.strideTurnMin, gaitCtrl.strideTurnMax, gaitCtrl.groundHeight);
        }
        else if (strcmp(cmd, "mode") == 0) {
            const char* m = doc["mode"] | "";
            if (strcmp(m, "follow_line") == 0) {
                currentMode = ControlMode::LINE_FOLLOW;
                gaitCtrl.action = Action::WALK_FWD;
            } else if (strcmp(m, "trot") == 0) {
                gaitCtrl.gait = Gait::TROT;
            } else if (strcmp(m, "walk") == 0) {
                gaitCtrl.gait = Gait::WALK;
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
                gaitCtrl.action = Action::WALK_FWD;
            } else if (strcmp(act, "back") == 0 || strcmp(act, "bwd") == 0) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.action = Action::WALK_BWD;
            } else if (strcmp(act, "left") == 0) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.action = Action::TURN_LEFT;
            } else if (strcmp(act, "right") == 0) {
                currentMode = ControlMode::MANUAL_JOY;
                gaitCtrl.action = Action::TURN_RIGHT;
            } else {
                currentMode = ControlMode::STOP;
                gaitCtrl.action = Action::STOP;
                flag_standPose = true;  // deferred hardware call
            }
            lastCmdMs = millis();
        }
        else if (strcmp(cmd, "stop") == 0) {
            currentMode = ControlMode::STOP;
            gaitCtrl.action = Action::STOP;
            flag_standPose = true;  // deferred hardware call
            lastCmdMs = millis();
        }
    }
}

void onWsEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
               AwsEventType type, void* arg, uint8_t* data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        Serial.printf("[WS] Client #%u connected\n", client->id());
        lastCmdMs = millis();  // reset failsafe timer on new connection
    } else if (type == WS_EVT_DISCONNECT) {
        Serial.printf("[WS] Client #%u disconnected\n", client->id());
        // Failsafe: stop robot immediately when browser disconnects
        if (ws.count() == 0) {
            currentMode = ControlMode::STOP;
            gaitCtrl.action = Action::STOP;
            flag_standPose = true;
        }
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
    servos.standPose();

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

    lastGaitUs = micros();
    lastWsMs   = millis();
    lastSnsMs  = millis();
}

// -----------------------------------------------------------------------------
//  Main Loop
// -----------------------------------------------------------------------------
void loop() {
    ws.cleanupClients();
    unsigned long nowUs = micros();
    unsigned long nowMs = millis();

    // ── Deferred hardware commands from WS callback ─────────────────────────
    // These flags were set by the async_tcp task; we execute them safely here
    // on the main core which owns the I2C bus.
    if (flag_standPose) {
        flag_standPose = false;
        servos.standPose();
    }
    if (flag_rebuildLeg) {
        flag_rebuildLeg = false;
        gaitCtrl.rebuildLeg();
    }
    if (flag_readColor) {
        flag_readColor = false;
        uint8_t c = sensors_read_color();
        Serial.printf("[COLOR] On-demand reading: %u (0=Red, 1=Green, 2=Blue)\n", c);
        broadcastTelemetry();
    }

    // ── Command timeout failsafe ────────────────────────────────────────────
    // If the robot is moving but no command was received recently, stop it.
    if (currentMode != ControlMode::STOP && gaitCtrl.action != Action::STOP) {
        if ((nowMs - lastCmdMs) > CMD_TIMEOUT_MS) {
            Serial.println("[FAILSAFE] Command timeout — stopping robot");
            currentMode = ControlMode::STOP;
            gaitCtrl.action = Action::STOP;
            servos.standPose();
        }
    }

    // 1. Sensor Read Loop (every 20 ms / 50 Hz)
    if (nowMs - lastSnsMs >= 20) {
        lastSnsMs = nowMs;
        sensors_read();
        computeLineError();
    }

    // 2. Gait & Kinematics Control Loop (50 Hz)
    if (nowUs - lastGaitUs >= GAIT_LOOP_US) {
        float dt = (nowUs - lastGaitUs) / 1000000.0f;
        lastGaitUs = nowUs;

        if (currentMode == ControlMode::LINE_FOLLOW) {
            // PID Closed-Loop Line Following
            float p_term = pid.kp * pid.error_mm;
            pid.integral += pid.error_mm * dt;
            pid.integral = fmaxf(-0.5f, fminf(0.5f, pid.integral)); // Anti-windup
            float i_term = pid.ki * pid.integral;
            float d_term = pid.kd * (pid.error_mm - pid.last_error) / dt;
            pid.last_error = pid.error_mm;

            float steering = p_term + i_term + d_term;
            steering = fmaxf(-pid.max_steering, fminf(pid.max_steering, steering));

            // Differential stride scaling based on steering correction
            float scaleL = 1.0f + steering;
            float scaleR = 1.0f - steering;
            scaleL = fmaxf(gaitCtrl.strideTurnMin / gaitCtrl.stride, fminf(gaitCtrl.strideTurnMax / gaitCtrl.stride, scaleL));
            scaleR = fmaxf(gaitCtrl.strideTurnMin / gaitCtrl.stride, fminf(gaitCtrl.strideTurnMax / gaitCtrl.stride, scaleR));

            // Per-side stride lengths that compute() will actually use
            float strdL = gaitCtrl.stride * scaleL;
            float strdR = gaitCtrl.stride * scaleR;

            // Advance gait phase
            gaitPhase += pid.speed * dt;
            if (gaitPhase >= 1.0f) gaitPhase -= 1.0f;

            // Compute joint deltas with per-side stride applied
            gaitCtrl.compute(gaitPhase, currentTargets, currentLegInfo, {}, strdL, strdR);
            servos.write(currentTargets);
        }
        else if (currentMode == ControlMode::MANUAL_JOY) {
            if (joyInput.active || gaitCtrl.action != Action::STOP) {
                float spd = joyInput.active ? fmaxf(fabsf(joyInput.vx), fabsf(joyInput.vz)) * pid.speed : pid.speed;
                gaitPhase += spd * dt;
                if (gaitPhase >= 1.0f) gaitPhase -= 1.0f;

                gaitCtrl.compute(gaitPhase, currentTargets, currentLegInfo, joyInput);
                servos.write(currentTargets);
            } else {
                servos.standPose();
            }
        }
        else { // STOP
            servos.standPose();
        }
    }

    // 3. WebSocket Telemetry Push (20 Hz)
    if (nowMs - lastWsMs >= WS_SEND_MS) {
        lastWsMs = nowMs;
        broadcastTelemetry();
    }
}
