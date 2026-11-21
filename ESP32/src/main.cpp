// =============================================================================
//  main.cpp  –  ESP32-S3 Quadruped Robot Core Controller
//  PlatformIO / Arduino Framework
// =============================================================================

#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"
#include <Arduino.h>
#include <ArduinoJson.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "config.h"
#include "kinematics.h"
#include "sensors.h"
#include "servo_ctrl.h"
#include "settings.h"
#include "web_ui_gz.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// -----------------------------------------------------------------------------
//  OLED Display on I2C0 & Physical Buttons
// -----------------------------------------------------------------------------
// clkAfter = 400 kHz: the library's default (100 kHz) would leave the shared
// IMU/ToF bus at 100 kHz after every OLED transfer.
Adafruit_SSD1306 oled(OLED_WIDTH, OLED_HEIGHT, &Wire, -1, 400000UL, 400000UL);
bool g_oledOk = false;

// -----------------------------------------------------------------------------
//  Global Network & Server Objects
// -----------------------------------------------------------------------------
AsyncWebServer server(WEB_PORT);
AsyncWebSocket ws("/ws");
WiFiUDP udpTelemetry;

// UDP Telemetry Target Configuration
IPAddress g_targetUdpIp(255, 255, 255, 255);
uint16_t g_targetUdpPort = TELEMETRY_UDP_PORT;
bool g_hasSpecificUdpTarget = false;

ServoController servos;
GaitController gaitCtrl;

// PID Line-Following Controller State (gains live in g_settings.line)
struct PIDState {
  float speed = DEFAULT_LINE_SPEED;

  float integral = 0.0f;        // mm*s
  float last_error = 0.0f;      // mm
  bool have_prev = false;       // last_error valid (false after reset / line lost)
  uint32_t last_sample_ms = 0;  // line tracker sample the PID last ran on
  float error_mm = 0.0f;
  bool on_line = false;
} pid;

// -----------------------------------------------------------------------------
//  FreeRTOS Inter-Task Communication & Data Structures
// -----------------------------------------------------------------------------

// Runtime control mode
enum class ControlMode : uint8_t {
  STOP = 0,
  MANUAL = 1,
  LINE_FOLLOW = 2,    // Smooth PID, no 90 deg turns
  LINE_FOLLOW_90 = 3, // Autonomous line follow WITH 90 deg turn spot turning
  WALL_FOLLOW_AUTO = 4,
  WALL_FOLLOW_LEFT = 5,
  WALL_FOLLOW_RIGHT = 6
};
ControlMode currentMode = ControlMode::STOP;

// Robot distance/height controls
float groundDistance = DEFAULT_GROUND_HEIGHT;
float legLiftHeight = DEFAULT_LIFT_HEIGHT;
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
  APPLY_SETTINGS,
  CLIENT_LOST // A WebSocket client disconnected
};

struct RobotCommand {
  CmdType type;
  bool viaWs; // Sent by a WebSocket client (manual drive needs its heartbeat)
  char text[32];
  struct {
    float kp, ki, kd;
    float stride, ground, lift;
    int cycle_ms;
    float speed;
    bool has_kp, has_ki, has_kd, has_stride, has_ground, has_lift, has_cycle_ms,
        has_speed;
  } params;
  struct {
    float values[8];
    bool save;
  } trims;
};

// Thread-safe FreeRTOS primitives
static QueueHandle_t g_cmdQueue = NULL;
static SemaphoreHandle_t g_wsMutex = NULL;

volatile bool flag_readColor = false;

// Manual-drive failsafe: the web UI sends {"cmd":"hb"} every 150 ms while a
// move is held. Manual motion started over WebSocket stops if no WebSocket
// message arrives for CMD_TIMEOUT_MS (Wi-Fi drop, tab closed, browser froze).
volatile uint32_t g_lastWsRxMs = 0; // Written by the AsyncTCP task
bool g_manualViaWs = false;         // Current MANUAL motion came from WebSocket

// IMU calibration requested: runs once the robot is standing still
bool g_imuCalPending = false;

JointTargets currentTargets;
LegInfo currentLegInfo[4];

// Forward Declarations
void resetWallFollowState();
void resetLineFollowState();

// -----------------------------------------------------------------------------
//  Settings Sync Helper
// -----------------------------------------------------------------------------
void applyAllSettings() {
  pid.speed = g_settings.line.speed;

  groundDistance = g_settings.gait.ground_height;
  legLiftHeight = g_settings.gait.lift_height;
  gaitCtrl.setGroundDistance(groundDistance);
  gaitCtrl.setStepHeight(legLiftHeight);
  gaitCtrl.stepLength = g_settings.gait.stride;

  // Gripper calibration: grab/release angles are used by the next sequence;
  // a new home angle is swept to now if no sequence is running.
  gaitCtrl.grabAngle = g_settings.gripper.grab_angle;
  gaitCtrl.releaseAngle = g_settings.gripper.release_angle;
  if (!gaitCtrl.grabBusy()) {
    gaitCtrl.grabServoTarget = g_settings.gripper.home_angle;
  }
}

String serializeSettingsJson() {
  JsonDocument doc;
  doc["status"] = "ok";

  JsonObject gait = doc["gait"].to<JsonObject>();
  gait["ground"] = g_settings.gait.ground_height;
  gait["lift"] = g_settings.gait.lift_height;
  gait["stride"] = g_settings.gait.stride;
  gait["cycle_ms"] = gaitCtrl.cycleMs;
  gait["speed"] = pid.speed / DEFAULT_LINE_SPEED;

  JsonObject line = doc["line"].to<JsonObject>();
  line["kp"] = g_settings.line.kp;
  line["ki"] = g_settings.line.ki;
  line["kd"] = g_settings.line.kd;
  line["max_steer"] = g_settings.line.max_steer;
  line["speed"] = g_settings.line.speed;
  line["junction_forward_mm"] = g_settings.line.junction_forward_mm;

  JsonObject wall = doc["wall"].to<JsonObject>();
  wall["kp"] = g_settings.wall.kp;
  wall["ki"] = g_settings.wall.ki;
  wall["kd"] = g_settings.wall.kd;
  wall["max_steer"] = g_settings.wall.max_steer;
  wall["speed"] = g_settings.wall.speed;
  wall["target_dist"] = g_settings.wall.target_dist_mm;
  wall["min_dist"] = g_settings.wall.min_dist_mm;
  wall["max_dist"] = g_settings.wall.max_dist_mm;

  JsonObject tof = doc["tof"].to<JsonObject>();
  tof["front_offset"] = g_settings.tof.front_offset_mm;
  tof["left_offset"] = g_settings.tof.left_offset_mm;
  tof["right_offset"] = g_settings.tof.right_offset_mm;
  tof["lpf_alpha"] = g_settings.tof.lpf_alpha;

  JsonObject gripper = doc["gripper"].to<JsonObject>();
  gripper["home"] = g_settings.gripper.home_angle;
  gripper["grab"] = g_settings.gripper.grab_angle;
  gripper["release"] = g_settings.gripper.release_angle;

  JsonArray trims = doc["trims"].to<JsonArray>();
  for (int i = 0; i < 8; i++) {
    trims.add(g_settings.servo_trim[i]);
  }

  JsonObject udp = doc["udp"].to<JsonObject>();
  udp["port"] = TELEMETRY_UDP_PORT;
  udp["target_ip"] = g_targetUdpIp.toString();
  udp["target_port"] = g_targetUdpPort;
  udp["is_unicast"] = g_hasSpecificUdpTarget;

  String out;
  serializeJson(doc, out);
  return out;
}

void sendAllSettingsWs(AsyncWebSocketClient *client = nullptr) {
  String out = serializeSettingsJson();
  if (xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    if (client && client->status() == WS_CONNECTED && client->canSend()) {
      client->text(out);
    } else {
      for (const auto &c : ws.getClients()) {
        if (c && c->status() == WS_CONNECTED && c->canSend()) {
          c->text(out);
        }
      }
    }
    xSemaphoreGive(g_wsMutex);
  }
}

// -----------------------------------------------------------------------------
//  Autonomous IMU-Guided Maneuvers (5 Precise Turn Kinematics)
// -----------------------------------------------------------------------------
enum class ManeuverType : uint8_t {
  NONE = 0,
  TURN_LEFT_90,    // 1. Standalone 90° turn left (Right pos, Left neg stride)
  TURN_RIGHT_90,   // 2. Standalone 90° turn right (Left pos, Right neg stride)
  TURN_LEFT_LINE,  // 3. Move forward NVS mm -> Turn left 60° -> Lock line with
                   // center sensors
  TURN_RIGHT_LINE, // 4. Move forward NVS mm -> Turn right 60° -> Lock line with
                   // center sensors
  UTURN_180, // 5. Standalone U-turn: rotate 180° from IMU
  UTURN_LINE // 6. U-turn line: rotate 120° from IMU -> Lock line with center
             // sensors
};

enum class ManeuverSubState : uint8_t {
  IDLE = 0,
  FORWARD_MM, // Move forward junction_forward_mm
  IMU_TURN,   // Spot pivot turn until IMU yaw reaches angle
  LINE_SEEK   // Continue pivot turn until center sensors (0x18) detect line
};

struct ManeuverController {
  ManeuverType type = ManeuverType::NONE;
  ManeuverSubState state = ManeuverSubState::IDLE;
  float startYaw = 0.0f;
  float targetAngleDeg = 0.0f;
  float turnDirection = 0.0f; // -1.0 for Left, +1.0 for Right
  float forwardMmGoal = 0.0f;
  unsigned long stateStartMs = 0;
  ControlMode returnMode = ControlMode::STOP;

  bool isActive() const { return type != ManeuverType::NONE; }

  void start(ManeuverType m, ControlMode resumeMode = ControlMode::STOP) {
    if (gaitCtrl.grabBusy()) {
      Serial.println(F("[MANEUVER] Ignored: grab/release sequence running"));
      return;
    }
    gaitCtrl.setGait(GAIT_TROT);
    type = m;
    returnMode = resumeMode;
    stateStartMs = millis();
    startYaw = sensors.getYaw();

    switch (m) {
    case ManeuverType::TURN_LEFT_90:
      // Standalone Turn Left (Right positive stride, left negative stride)
      state = ManeuverSubState::IMU_TURN;
      targetAngleDeg = IMU_TURN_LEFT_90_DEG; // 90.0 deg
      turnDirection = -1.0f;
      gaitCtrl.strideTarget = 0.0f;
      gaitCtrl.turnTarget = -1.0f;
      gaitCtrl.liftTarget = 1.0f;
      Serial.println(F("[MANEUVER] Starting Standalone 90° Turn Left (IMU "
                       "Kalman-guided)..."));
      break;

    case ManeuverType::TURN_RIGHT_90:
      // Standalone Turn Right (Left positive stride, right negative stride)
      state = ManeuverSubState::IMU_TURN;
      targetAngleDeg = IMU_TURN_RIGHT_90_DEG; // 90.0 deg
      turnDirection = +1.0f;
      gaitCtrl.strideTarget = 0.0f;
      gaitCtrl.turnTarget = +1.0f;
      gaitCtrl.liftTarget = 1.0f;
      Serial.println(F("[MANEUVER] Starting Standalone 90° Turn Right (IMU "
                       "Kalman-guided)..."));
      break;

    case ManeuverType::TURN_LEFT_LINE:
      // Turn Left Line: forward NVS mm -> 60° IMU turn -> line acquisition
      state = ManeuverSubState::FORWARD_MM;
      forwardMmGoal = g_settings.line.junction_forward_mm;
      targetAngleDeg = IMU_TURN_LINE_PRE_DEG; // 60.0 deg
      turnDirection = -1.0f;
      gaitCtrl.resetDistanceWalked();
      gaitCtrl.walkForward();
      Serial.printf(
          "[MANEUVER] Turn Left Line: moving forward %.1f mm from NVS...\n",
          forwardMmGoal);
      break;

    case ManeuverType::TURN_RIGHT_LINE:
      // Turn Right Line: forward NVS mm -> 60° IMU turn -> line acquisition
      state = ManeuverSubState::FORWARD_MM;
      forwardMmGoal = g_settings.line.junction_forward_mm;
      targetAngleDeg = IMU_TURN_LINE_PRE_DEG; // 60.0 deg
      turnDirection = +1.0f;
      gaitCtrl.resetDistanceWalked();
      gaitCtrl.walkForward();
      Serial.printf(
          "[MANEUVER] Turn Right Line: moving forward %.1f mm from NVS...\n",
          forwardMmGoal);
      break;

    case ManeuverType::UTURN_180:
      // Standalone U-turn: rotate 180° from IMU
      state = ManeuverSubState::IMU_TURN;
      targetAngleDeg = IMU_UTURN_DEG; // 180.0 deg
      turnDirection = -1.0f;
      gaitCtrl.strideTarget = 0.0f;
      gaitCtrl.turnTarget = -1.0f;
      gaitCtrl.liftTarget = 1.0f;
      Serial.println(F(
          "[MANEUVER] Starting Standalone U-Turn 180° (IMU Kalman-guided)..."));
      break;

    case ManeuverType::UTURN_LINE:
      // U-turn Line: rotate 120° from IMU then optical line lock
      state = ManeuverSubState::IMU_TURN;
      targetAngleDeg = IMU_UTURN_LINE_PRE_DEG; // 120.0 deg
      turnDirection = -1.0f;
      gaitCtrl.strideTarget = 0.0f;
      gaitCtrl.turnTarget = -1.0f;
      gaitCtrl.liftTarget = 1.0f;
      Serial.println(F("[MANEUVER] Starting U-Turn Line: 120° from IMU then "
                       "optical line lock..."));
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

  // Drop a running maneuver without touching the gait or mode: the caller
  // (a new manual/mode command) takes over the legs.
  void cancel() {
    if (isActive())
      Serial.println(F("[MANEUVER] Cancelled by new command"));
    type = ManeuverType::NONE;
    state = ManeuverSubState::IDLE;
  }

  void update(uint8_t irMask, float currentYaw) {
    if (!isActive())
      return;
    unsigned long now = millis();
    float deltaYaw = fabsf(currentYaw - startYaw);

    switch (state) {
    case ManeuverSubState::FORWARD_MM:
      if (gaitCtrl.getDistanceWalked() >= forwardMmGoal ||
          (now - stateStartMs) >= 4000) {
        state = ManeuverSubState::IMU_TURN;
        startYaw = currentYaw; // Reset baseline for turn phase
        stateStartMs = now;
        gaitCtrl.strideTarget = 0.0f;
        gaitCtrl.turnTarget = turnDirection;
        gaitCtrl.liftTarget = 1.0f;
        Serial.printf(
            "[MANEUVER] Fwd done (%.1fmm). Starting %s turn for %.1f deg...\n",
            gaitCtrl.getDistanceWalked(),
            (turnDirection < 0 ? "Left" : "Right"), targetAngleDeg);
      }
      break;

    case ManeuverSubState::IMU_TURN:
      gaitCtrl.strideTarget = 0.0f;
      gaitCtrl.turnTarget = turnDirection;
      gaitCtrl.liftTarget = 1.0f;

      if (deltaYaw >= targetAngleDeg || (now - stateStartMs) >= 8000) {
        if (type == ManeuverType::TURN_LEFT_LINE ||
            type == ManeuverType::TURN_RIGHT_LINE ||
            type == ManeuverType::UTURN_LINE) {
          state = ManeuverSubState::LINE_SEEK;
          stateStartMs = now;
          Serial.printf("[MANEUVER] Pre-turn %.1f° reached. Turning until "
                        "center sensor on line...\n",
                        targetAngleDeg);
        } else {
          Serial.printf("[MANEUVER] Turn completed! Reached %.1f deg (target: "
                        "%.1f deg)\n",
                        deltaYaw, targetAngleDeg);
          type = ManeuverType::NONE;
          state = ManeuverSubState::IDLE;
          currentMode = returnMode;
          if (currentMode == ControlMode::STOP) {
            gaitCtrl.stop();
          } else {
            gaitCtrl.walkForward();
          }
        }
      }
      break;

    case ManeuverSubState::LINE_SEEK:
      gaitCtrl.strideTarget = 0.0f;
      gaitCtrl.turnTarget = turnDirection;
      gaitCtrl.liftTarget = 1.0f;

      // Center sensors S4 (bit 4, 0x10) or S5 (bit 3, 0x08) -> bitmask 0x18
      if ((irMask & 0x18) != 0 || (now - stateStartMs) >= 4000) {
        Serial.println(F("[MANEUVER] Center sensors (S4/S5) locked onto line! "
                         "Maneuver complete."));
        type = ManeuverType::NONE;
        state = ManeuverSubState::IDLE;
        resetLineFollowState();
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
//  Command Processor (Runs strictly on Core 1 inside motionTask)
// -----------------------------------------------------------------------------
void processCommand(const RobotCommand &cmd) {
  switch (cmd.type) {
  case CmdType::ACTION:
    if (strcmp(cmd.text, "front") == 0 || strcmp(cmd.text, "fwd") == 0) {
      g_maneuver.cancel();
      currentMode = ControlMode::MANUAL;
      gaitCtrl.setGait(GAIT_TROT);
      gaitCtrl.walkForward();
    } else if (strcmp(cmd.text, "back") == 0 || strcmp(cmd.text, "bwd") == 0) {
      g_maneuver.cancel();
      currentMode = ControlMode::MANUAL;
      gaitCtrl.setGait(GAIT_TROT);
      gaitCtrl.walkBackward();
    } else if (strcmp(cmd.text, "turn_left") == 0 ||
               strcmp(cmd.text, "left_90") == 0) {
      // Autonomous 90° Turn Left (Right positive stride, left negative stride)
      g_maneuver.start(ManeuverType::TURN_LEFT_90, ControlMode::STOP);
    } else if (strcmp(cmd.text, "turn_right") == 0 ||
               strcmp(cmd.text, "right_90") == 0) {
      // Autonomous 90° Turn Right (Left positive stride, right negative stride)
      g_maneuver.start(ManeuverType::TURN_RIGHT_90, ControlMode::STOP);
    } else if (strcmp(cmd.text, "turn_left_line") == 0) {
      // Autonomous Turn Left Line: forward NVS mm -> 60° IMU turn -> line seek
      g_maneuver.start(ManeuverType::TURN_LEFT_LINE, ControlMode::STOP);
    } else if (strcmp(cmd.text, "turn_right_line") == 0) {
      // Autonomous Turn Right Line: forward NVS mm -> 60° IMU turn -> line seek
      g_maneuver.start(ManeuverType::TURN_RIGHT_LINE, ControlMode::STOP);
    } else if (strcmp(cmd.text, "left") == 0) {
      g_maneuver.cancel();
      currentMode = ControlMode::MANUAL;
      gaitCtrl.setGait(GAIT_TROT);
      gaitCtrl.turnLeft();
    } else if (strcmp(cmd.text, "right") == 0) {
      g_maneuver.cancel();
      currentMode = ControlMode::MANUAL;
      gaitCtrl.setGait(GAIT_TROT);
      gaitCtrl.turnRight();
    } else if (strcmp(cmd.text, "uturn_line") == 0) {
      // Autonomous U-turn line: 120° IMU turn then optical line lock
      g_maneuver.start(ManeuverType::UTURN_LINE, ControlMode::STOP);
    } else if (strcmp(cmd.text, "uturn") == 0) {
      // Autonomous 180° U-turn from IMU
      g_maneuver.start(ManeuverType::UTURN_180, ControlMode::STOP);
    } else {
      // Soft stop: gait amplitudes ramp to zero over RAMP_MS (no leg snap)
      g_maneuver.stop();
      currentMode = ControlMode::STOP;
      gaitCtrl.stop();
    }
    if (currentMode == ControlMode::MANUAL) {
      g_manualViaWs = cmd.viaWs;
    }
    lastCmdMs = millis();
    break;

  case CmdType::U_TURN:
    g_maneuver.start(ManeuverType::UTURN_180, ControlMode::STOP);
    lastCmdMs = millis();
    break;

  case CmdType::MODE:
    // The grab/release sequence owns the legs until it finishes (stop aborts it)
    if (gaitCtrl.grabBusy()) {
      Serial.println(F("[CMD] Mode change ignored: grab/release sequence running"));
      break;
    }
    if (strcmp(cmd.text, "follow_line") == 0) {
      g_maneuver.cancel();
      currentMode = ControlMode::LINE_FOLLOW;
      resetLineFollowState();
      gaitCtrl.setGait(GAIT_TROT);
      gaitCtrl.walkForward();
    } else if (strcmp(cmd.text, "follow_line_90") == 0) {
      g_maneuver.cancel();
      currentMode = ControlMode::LINE_FOLLOW_90;
      resetLineFollowState();
      gaitCtrl.setGait(GAIT_TROT);
      gaitCtrl.walkForward();
    } else if (strcmp(cmd.text, "follow_wall_auto") == 0 ||
               strcmp(cmd.text, "follow_wall") == 0 ||
               strcmp(cmd.text, "wall_auto") == 0 ||
               strcmp(cmd.text, "wall") == 0) {
      g_maneuver.cancel();
      currentMode = ControlMode::WALL_FOLLOW_AUTO;
      resetWallFollowState();
      gaitCtrl.setGait(GAIT_TROT);
      gaitCtrl.stepLength = g_settings.gait.stride;
      gaitCtrl.walkForward();
    } else if (strcmp(cmd.text, "follow_wall_left") == 0 ||
               strcmp(cmd.text, "wall_left") == 0) {
      g_maneuver.cancel();
      currentMode = ControlMode::WALL_FOLLOW_LEFT;
      resetWallFollowState();
      gaitCtrl.setGait(GAIT_TROT);
      gaitCtrl.stepLength = g_settings.gait.stride;
      gaitCtrl.walkForward();
    } else if (strcmp(cmd.text, "follow_wall_right") == 0 ||
               strcmp(cmd.text, "wall_right") == 0) {
      g_maneuver.cancel();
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
      g_maneuver.cancel();
      gaitCtrl.setGait(GAIT_TROT);
      gaitCtrl.walkForward();
    }
    lastCmdMs = millis();
    break;

  case CmdType::PARAMS:
    // Live (unsaved) line PID gains, same bounds as RobotSettings::loadLine()
    if (cmd.params.has_kp)
      g_settings.line.kp = constrain(cmd.params.kp, 0.0f, 1.0f);
    if (cmd.params.has_ki)
      g_settings.line.ki = constrain(cmd.params.ki, 0.0f, 1.0f);
    if (cmd.params.has_kd)
      g_settings.line.kd = constrain(cmd.params.kd, 0.0f, 1.0f);
    if (cmd.params.has_stride)
      gaitCtrl.stepLength = cmd.params.stride;
    if (cmd.params.has_ground) {
      groundDistance = cmd.params.ground;
      gaitCtrl.setGroundDistance(groundDistance);
    }
    if (cmd.params.has_lift) {
      legLiftHeight = cmd.params.lift;
      gaitCtrl.setStepHeight(legLiftHeight);
    }
    if (cmd.params.has_cycle_ms)
      gaitCtrl.cycleMs = constrain(cmd.params.cycle_ms, (int)GAIT_CYCLE_MIN_MS,
                                   (int)GAIT_CYCLE_MAX_MS);
    if (cmd.params.has_speed) {
      pid.speed = cmd.params.speed * DEFAULT_LINE_SPEED;
    }
    break;

  case CmdType::TRIMS:
    for (int i = 0; i < 8; i++) {
      float t = cmd.trims.values[i];
      // Same bounds as RobotSettings::loadTrims()
      servos.servoTrim[i] = isnan(t) ? 0.0f : constrain(t, -15.0f, 15.0f);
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
    g_maneuver.stop();
    currentMode = ControlMode::STOP;
    if (gaitCtrl.grabBusy()) {
      gaitCtrl.abortGrab();
    } else {
      // Soft stop: gait amplitudes ramp to zero over RAMP_MS (no leg snap)
      gaitCtrl.stop();
    }
    lastCmdMs = millis();
    break;

  case CmdType::READ_COLOR:
    flag_readColor = true;
    break;

  case CmdType::CALIBRATE_IMU:
    // The bias is only valid if measured standing still: stop any motion
    // (a running grab finishes first) and calibrate once at rest.
    if (!gaitCtrl.grabBusy()) {
      g_maneuver.stop();
      currentMode = ControlMode::STOP;
      gaitCtrl.stop();
    }
    g_imuCalPending = true;
    Serial.println(F("[IMU] Calibration requested; runs once the robot stands still."));
    break;

  case CmdType::RESET_TRIMS:
    for (int i = 0; i < 8; i++) {
      servos.servoTrim[i] = 0.0f;
    }
    g_settings.saveTrims();
    servos.write(currentTargets);
    sendAllSettingsWs();
    lastCmdMs = millis();
    break;

  case CmdType::APPLY_SETTINGS:
    applyAllSettings();
    break;

  case CmdType::CLIENT_LOST:
    if (currentMode == ControlMode::MANUAL && g_manualViaWs &&
        !g_maneuver.isActive()) {
      Serial.println(F("[FAILSAFE] WebSocket client lost -> stopping manual drive"));
      currentMode = ControlMode::STOP;
      gaitCtrl.stop();
    }
    break;
  }
}

// -----------------------------------------------------------------------------
//  Line Following Controllers (With and Without 90° Junctions)
// -----------------------------------------------------------------------------
// Junction debouncer (LINE_FOLLOW_90): a turn starts only after the same
// direction is seen on JUNCTION_CONFIRM_SAMPLES consecutive line samples.
// Direction: -1 = left (LEFT_TURN or T_JUNCTION), +1 = right, 0 = none.
static int8_t s_juncDir = 0;
static uint8_t s_juncCount = 0;
static uint32_t s_juncSampleMs = 0;

static int8_t junctionDir(JunctionType j) {
  if (j == JunctionType::LEFT_TURN || j == JunctionType::T_JUNCTION) return -1;
  if (j == JunctionType::RIGHT_TURN) return +1;
  return 0;
}

// Feeds new line samples to the debouncer; returns the confirmed direction.
static int8_t confirmedJunctionDir() {
  const LineSnapshot &ln = sensors.line;
  if (ln.timestamp_ms != s_juncSampleMs) {
    s_juncSampleMs = ln.timestamp_ms;
    const int8_t dir = junctionDir(ln.junction);
    if (dir != 0 && dir == s_juncDir) {
      if (s_juncCount < 255) s_juncCount++;
    } else {
      s_juncDir = dir;
      s_juncCount = (dir != 0) ? 1 : 0;
    }
  }
  return (s_juncCount >= JUNCTION_CONFIRM_SAMPLES) ? s_juncDir : 0;
}

// Reset line PID and junction debouncer (entering line follow, after a
// junction maneuver)
void resetLineFollowState() {
  pid.integral = 0.0f;
  pid.last_error = 0.0f;
  pid.have_prev = false;
  pid.last_sample_ms = sensors.line.timestamp_ms;
  s_juncDir = 0;
  s_juncCount = 0;
  s_juncSampleMs = sensors.line.timestamp_ms;
}

// Full PID on the line error (mm) using g_settings.line gains. Runs once per
// new line tracker sample (~30 Hz) with the real sample interval; between
// samples, and while the line is lost, the last steer target is held.
void updateLinePid() {
  const LineSnapshot &ln = sensors.line;
  if (ln.timestamp_ms == pid.last_sample_ms)
    return; // No new sample since the last PID step
  const float dt = (float)(ln.timestamp_ms - pid.last_sample_ms) / 1000.0f;
  pid.last_sample_ms = ln.timestamp_ms;

  if (!ln.on_line) {
    pid.have_prev = false; // No derivative kick when the line comes back
    return;                // Integral frozen while lost
  }

  const float err = (float)ln.error_mm;
  const float kp = g_settings.line.kp;
  const float ki = g_settings.line.ki;
  const float kd = g_settings.line.kd;
  const float maxSteer = g_settings.line.max_steer;

  float deriv = 0.0f;
  if (pid.have_prev) {
    const float h = constrain(dt, 0.01f, 0.2f);
    pid.integral += err * h;
    deriv = (err - pid.last_error) / h;
  }
  // Anti-windup: the I term alone can never exceed max steer
  if (ki > 0.0f) {
    const float lim = maxSteer / ki;
    pid.integral = constrain(pid.integral, -lim, lim);
  } else {
    pid.integral = 0.0f;
  }
  pid.last_error = err;
  pid.have_prev = true;

  const float steering = kp * err + ki * pid.integral + kd * deriv;
  gaitCtrl.steerTarget = constrain(steering, -maxSteer, maxSteer);
}

void executeLineFollow(bool handle90Turns) {
  const bool onLine = sensors.line.on_line;

  // Mode B: Autonomous Line Follow WITH 90° Junction Handling
  if (handle90Turns) {
    const int8_t dir = confirmedJunctionDir();
    if (dir < 0) {
      Serial.println(F("[LINE 90] Confirmed Left/T Junction -> Initiating Turn "
                       "Left Line maneuver"));
      g_maneuver.start(ManeuverType::TURN_LEFT_LINE,
                       ControlMode::LINE_FOLLOW_90);
      return;
    } else if (dir > 0) {
      Serial.println(F("[LINE 90] Confirmed Right Junction -> Initiating Turn "
                       "Right Line maneuver"));
      g_maneuver.start(ManeuverType::TURN_RIGHT_LINE,
                       ControlMode::LINE_FOLLOW_90);
      return;
    }
    if (s_juncCount > 0) {
      // Possible junction under the array, not yet confirmed: walk on with the
      // current steer and keep the junction-skewed centroid out of the PID.
      pid.last_sample_ms = sensors.line.timestamp_ms;
      pid.have_prev = false;
      gaitCtrl.strideTarget = 1.0f;
      gaitCtrl.turnTarget = 0.0f;
      gaitCtrl.liftTarget = 1.0f;
      return;
    }
  }

  // Mode A (smooth curves) and Mode B tracking share the same PID
  updateLinePid();
  if (onLine) {
    gaitCtrl.strideTarget = 1.0f;
    gaitCtrl.turnTarget = 0.0f;
    gaitCtrl.liftTarget = 1.0f;
  } else {
    // Line lost: slow down, keep the last steer to swing back onto the line
    gaitCtrl.strideTarget = handle90Turns ? 0.5f : 0.4f;
    gaitCtrl.liftTarget = 1.0f;
  }
}

// -----------------------------------------------------------------------------
//  Wall Following Controller with Gap Rejection & IMU Heading Hold
// -----------------------------------------------------------------------------
static float s_wallTargetYaw = 0.0f;
static bool s_wallImuLocked = false;

// ToF wall PID state. It belongs to one error source (1=left, 2=right,
// 3=dual, 0=none); switching source resets it so the derivative never
// differences two different error definitions.
static uint8_t s_wallPidSrc = 0;
static bool s_wallHavePrev = false;
static uint32_t s_wallLastSampleMs = 0;
static float s_wallPrevErr = 0.0f;
static float s_wallIntegral = 0.0f;
static float s_wallPidOut = 0.0f;

// Active wall following telemetry state
// wallSource: 0=NONE, 1=LEFT_TOF, 2=RIGHT_TOF, 3=DUAL_TOF, 4=IMU_HOLD
uint8_t g_wallSource = 0;
int16_t g_wallErr = 0; // 0.1 mm precision for ToF (1,2,3), 0.1 deg precision for IMU (4)

static void resetWallPid(uint8_t src) {
  s_wallPidSrc = src;
  s_wallHavePrev = false;
  s_wallLastSampleMs = 0;
  s_wallPrevErr = 0.0f;
  s_wallIntegral = 0.0f;
  s_wallPidOut = 0.0f;
}

// One PID step per new ToF sample (~30 Hz) using the real sample interval.
// Between samples the last output is held, so the 50 Hz control loop never
// sees a zero-then-spike derivative from repeated readings.
static float wallPidStep(uint8_t src, float err, uint32_t sampleMs, float kp,
                         float ki, float kd) {
  if (src != s_wallPidSrc)
    resetWallPid(src);
  if (s_wallHavePrev && sampleMs == s_wallLastSampleMs)
    return s_wallPidOut;

  float deriv = 0.0f;
  if (s_wallHavePrev) {
    const float dt =
        constrain((float)(sampleMs - s_wallLastSampleMs) / 1000.0f, 0.01f, 0.2f);
    s_wallIntegral = constrain(s_wallIntegral + err * dt, -50.0f, 50.0f);
    deriv = (err - s_wallPrevErr) / dt;
  }
  s_wallPrevErr = err;
  s_wallLastSampleMs = sampleMs;
  s_wallHavePrev = true;
  s_wallPidOut = err * kp + s_wallIntegral * ki + deriv * kd;
  return s_wallPidOut;
}

void resetWallFollowState() {
  s_wallTargetYaw = sensors.getYaw();
  s_wallImuLocked = false;
  resetWallPid(0);
  g_wallSource = 0;
  g_wallErr = 0;
}

void executeWallFollow(ControlMode mode) {
  uint16_t dL_wall = sensors.tof.left_wall_mm;
  uint16_t dR_wall = sensors.tof.right_wall_mm;

  const float targetWall = g_settings.wall.target_dist_mm;
  const float kp = g_settings.wall.kp;
  const float ki = g_settings.wall.ki;
  const float kd = g_settings.wall.kd;
  const float maxSteer = g_settings.wall.max_steer;

  // Check if left/right wall is present using dedicated wall follow reading
  // (valid strictly in [WALL_FOLLOW_MIN, WALL_FOLLOW_MAX], else 0xFFFF)
  // Front sensor detection is disabled for wall follow
  bool leftHasWall = (dL_wall != 0xFFFF);
  bool rightHasWall = (dR_wall != 0xFFFF);

  float steer = 0.0f;
  float stride = 1.0f;

  if (!leftHasWall && !rightHasWall) {
    // If both walls are absent: move forward holding heading with the IMU
    // Kalman filter
    if (!s_wallImuLocked) {
      s_wallTargetYaw = sensors.getYaw();
      s_wallImuLocked = true;
      resetWallPid(0);
      Serial.printf("[WALL] Both walls absent -> Locking IMU heading hold at "
                    "yaw = %.1f°\n",
                    s_wallTargetYaw);
    }

    // Heading error wrapped to [-180, +180] deg
    float currentYaw = sensors.getYaw();
    float yawDiff = currentYaw - s_wallTargetYaw;
    while (yawDiff > 180.0f)
      yawDiff -= 360.0f;
    while (yawDiff < -180.0f)
      yawDiff += 360.0f;

    // Proportional heading hold correction
    steer = -WALL_IMU_KP * yawDiff;
    stride = 1.0f;

    g_wallSource = 4; // IMU_HOLD
    g_wallErr = (int16_t)roundf(yawDiff * 10.0f); // 0.1 deg
  } else {
    // At least one wall is present: track wall with PID using dedicated wall
    // follow reading
    s_wallImuLocked = false;
    s_wallTargetYaw = sensors.getYaw();

    float err = 0.0f;
    if (mode == ControlMode::WALL_FOLLOW_LEFT ||
        (mode == ControlMode::WALL_FOLLOW_AUTO && leftHasWall &&
         !rightHasWall)) {
      if (leftHasWall) {
        err = (float)dL_wall - targetWall;
        steer = -wallPidStep(1, err, sensors.tof.left_sample_ms, kp, ki, kd);
        g_wallSource = 1; // LEFT_TOF
        g_wallErr = (int16_t)roundf(err * 10.0f); // 0.1 mm
      } else {
        resetWallPid(0);
        steer = -0.2f;
        g_wallSource = 1; // LEFT_TOF seeking
        g_wallErr = 0;
      }
    } else if (mode == ControlMode::WALL_FOLLOW_RIGHT ||
               (mode == ControlMode::WALL_FOLLOW_AUTO && rightHasWall &&
                !leftHasWall)) {
      if (rightHasWall) {
        err = (float)dR_wall - targetWall;
        steer = wallPidStep(2, err, sensors.tof.right_sample_ms, kp, ki, kd);
        g_wallSource = 2; // RIGHT_TOF
        g_wallErr = (int16_t)roundf(err * 10.0f); // 0.1 mm
      } else {
        resetWallPid(0);
        steer = 0.2f;
        g_wallSource = 2; // RIGHT_TOF seeking
        g_wallErr = 0;
      }
    } else if (mode == ControlMode::WALL_FOLLOW_AUTO && leftHasWall &&
               rightHasWall) {
      // Corridor centering: err = dL_wall - dR_wall
      err = (float)dL_wall - (float)dR_wall;
      // Both sides come from the same read cycle; a new sample on either side
      // advances the PID once.
      const uint32_t sampleMs =
          max(sensors.tof.left_sample_ms, sensors.tof.right_sample_ms);
      steer = -wallPidStep(3, err, sampleMs, kp * 0.75f, ki, kd);
      g_wallSource = 3; // DUAL_TOF
      g_wallErr = (int16_t)roundf(err * 10.0f); // 0.1 mm
    }
    stride = 1.0f;
  }

  gaitCtrl.steerTarget = fmaxf(-maxSteer, fminf(maxSteer, steer));
  gaitCtrl.strideTarget = stride;
  gaitCtrl.turnTarget = 0.0f;
  gaitCtrl.liftTarget = 1.0f;
  gaitCtrl.stepLength = g_settings.gait.stride;
}

// -----------------------------------------------------------------------------
//  Subsystem Update Handlers (Single-Loop Cooperative Execution)
// -----------------------------------------------------------------------------

// Wrap an angle to [-180, +180) deg (for display / 16-bit telemetry; the
// controllers keep using the continuous yaw)
static float wrapDeg180(float deg) {
  deg = fmodf(deg + 180.0f, 360.0f);
  if (deg < 0.0f)
    deg += 360.0f;
  return deg - 180.0f;
}

// Helper to convert current control mode to display string
const char* getModeDisplayStr(ControlMode mode) {
  switch (mode) {
    case ControlMode::STOP:             return "STOPPED";
    case ControlMode::MANUAL:           return "MANUAL";
    case ControlMode::LINE_FOLLOW:      return "LINE PID";
    case ControlMode::LINE_FOLLOW_90:   return "LINE 90";
    case ControlMode::WALL_FOLLOW_AUTO: return "WALL AUTO";
    case ControlMode::WALL_FOLLOW_LEFT: return "WALL LEFT";
    case ControlMode::WALL_FOLLOW_RIGHT:return "WALL RIGHT";
    default:                            return "UNKNOWN";
  }
}

// Update OLED Display (called at 4 Hz). A full frame is ~24 ms of blocking
// I2C on the IMU/ToF bus, so the frame is only pushed when the text changed.
void updateOLED() {
  if (!g_oledOk) return;

  // Line 1: WiFi status in 1 character + IP / Network Header
  // 'S' = Station connected, 'A' = SoftAP active, 'D' = Disconnected
  const bool staOk = (WiFi.status() == WL_CONNECTED);
  char wifiChar = staOk ? 'S' : ((WiFi.getMode() & WIFI_AP) ? 'A' : 'D');
  char l1[32], l3[32], l4[32];
  snprintf(l1, sizeof(l1), "[%c] %s", wifiChar,
           staOk ? WiFi.localIP().toString().c_str() : "Zeven_AP");

  // Line 2: Running Mode Display (large, prominent)
  const char *l2 = getModeDisplayStr(currentMode);

  // Line 3: Key Telemetry Summary (Yaw & body height)
  snprintf(l3, sizeof(l3), "Yaw:%+6.1f B:%dmm", wrapDeg180(sensors.getYaw()), (int)groundDistance);

  // Line 4: Wall source/error, line error, or hint
  if (currentMode == ControlMode::WALL_FOLLOW_AUTO || currentMode == ControlMode::WALL_FOLLOW_LEFT || currentMode == ControlMode::WALL_FOLLOW_RIGHT) {
    snprintf(l4, sizeof(l4), "W:%s E:%+.1f", (g_wallSource == 4 ? "IMU" : (g_wallSource == 1 ? "L" : (g_wallSource == 2 ? "R" : "D"))), (float)g_wallErr / 10.0f);
  } else if (currentMode == ControlMode::LINE_FOLLOW || currentMode == ControlMode::LINE_FOLLOW_90) {
    snprintf(l4, sizeof(l4), "Line Err: %+dmm", (int)sensors.line.error_mm);
  } else {
    snprintf(l4, sizeof(l4), "Btn0:Start/Stop");
  }

  static char lastFrame[4 * 32] = "";
  char frame[4 * 32];
  snprintf(frame, sizeof(frame), "%s|%s|%s|%s", l1, l2, l3, l4);
  if (strcmp(frame, lastFrame) == 0) return; // Nothing changed: skip the transfer
  strcpy(lastFrame, frame);

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print(l1);
  oled.setTextSize(2);
  oled.setCursor(0, 16);
  oled.print(l2);
  oled.setTextSize(1);
  oled.setCursor(0, 38);
  oled.print(l3);
  oled.setCursor(0, 50);
  oled.print(l4);
  oled.display();
}

// Physical Button Handlers (Button 0 on GPIO 39, Button 1 on GPIO 40)
void updateButtons() {
  static bool btn0Last = HIGH;
  static bool btn1Last = HIGH;
  static uint32_t btn0PressMs = 0;
  static uint32_t btn1PressMs = 0;
  uint32_t now = millis();

  bool btn0Now = digitalRead(PIN_BUTTON0);
  bool btn1Now = digitalRead(PIN_BUTTON1);

  // Button 0 (GPIO 39): START / STOP Toggle
  if (btn0Last == HIGH && btn0Now == LOW && (now - btn0PressMs > 250)) {
    btn0PressMs = now;
    RobotCommand rcmd;
    memset(&rcmd, 0, sizeof(rcmd));

    if (currentMode == ControlMode::STOP) {
      // Start moving forward in trot gait (or line follow if ready)
      rcmd.type = CmdType::ACTION;
      strncpy(rcmd.text, "fwd", sizeof(rcmd.text) - 1);
      Serial.println(F("[BUTTON 0] Pressed -> START ROBOT (FWD)"));
    } else {
      // Emergency halt
      rcmd.type = CmdType::STOP;
      Serial.println(F("[BUTTON 0] Pressed -> STOP ROBOT"));
    }
    xQueueSend(g_cmdQueue, &rcmd, 0);
  }
  btn0Last = btn0Now;

  // Button 1 (GPIO 40): Mode Toggle or auxiliary action
  if (btn1Last == HIGH && btn1Now == LOW && (now - btn1PressMs > 250)) {
    btn1PressMs = now;
    RobotCommand rcmd;
    memset(&rcmd, 0, sizeof(rcmd));
    rcmd.type = CmdType::MODE;

    if (currentMode == ControlMode::STOP || currentMode == ControlMode::MANUAL) {
      strncpy(rcmd.text, "follow_line", sizeof(rcmd.text) - 1);
      Serial.println(F("[BUTTON 1] Pressed -> Toggle to LINE FOLLOW"));
    } else if (currentMode == ControlMode::LINE_FOLLOW) {
      strncpy(rcmd.text, "follow_line_90", sizeof(rcmd.text) - 1);
      Serial.println(F("[BUTTON 1] Pressed -> Toggle to LINE FOLLOW 90"));
    } else if (currentMode == ControlMode::LINE_FOLLOW_90) {
      strncpy(rcmd.text, "follow_wall_auto", sizeof(rcmd.text) - 1);
      Serial.println(F("[BUTTON 1] Pressed -> Toggle to WALL FOLLOW AUTO"));
    } else {
      rcmd.type = CmdType::STOP;
      Serial.println(F("[BUTTON 1] Pressed -> Revert to STOP"));
    }
    xQueueSend(g_cmdQueue, &rcmd, 0);
  }
  btn1Last = btn1Now;
}

// 1. 500 Hz IMU Acquisition & Kalman Yaw Heading Integration
inline void updateIMU() { sensors.updateIMU(); }

// 2. 30 Hz Sensors (Yahboom 8-Ch Line Tracker on I2C1 + 3x Laser ToF Array on
// I2C0)
void updateSensors() {
  sensors.updateLine();
  sensors.updateToF();
  pid.on_line = sensors.line.on_line;
  pid.error_mm = (float)sensors.line.error_mm;

  // On-demand color sensor read
  if (flag_readColor) {
    flag_readColor = false;
    sensors.readColor();
    Serial.printf("[COLOR] S1 (GPIO 9/11): %u (R:%u G:%u B:%u | dark:%u) | S2 "
                  "(GPIO 10/3): %u (R:%u G:%u B:%u | dark:%u)\n",
                  sensors.color.s1.color_id, sensors.color.s1.r,
                  sensors.color.s1.g, sensors.color.s1.b, sensors.color.s1.dark,
                  sensors.color.s2.color_id, sensors.color.s2.r,
                  sensors.color.s2.g, sensors.color.s2.b,
                  sensors.color.s2.dark);
  }
}

// 3. 50 Hz Servo Motors, Gait Kinematics & Closed-Loop Steering
void updateServos() {
  // A. Process queued commands from REST / WebSocket
  RobotCommand cmd;
  while (xQueueReceive(g_cmdQueue, &cmd, 0) == pdTRUE) {
    processCommand(cmd);
  }

  // A2. Manual-drive failsafe: stop if the WebSocket heartbeat goes quiet.
  // Read the shared timestamp before millis() and compare signed, so an
  // update from the AsyncTCP task in between can't look like a huge gap.
  if (currentMode == ControlMode::MANUAL && g_manualViaWs &&
      !g_maneuver.isActive()) {
    const uint32_t lastRx = g_lastWsRxMs;
    if ((int32_t)(millis() - lastRx) > (int32_t)CMD_TIMEOUT_MS) {
      Serial.println(F("[FAILSAFE] No WebSocket heartbeat -> stopping manual drive"));
      currentMode = ControlMode::STOP;
      g_manualViaWs = false;
    }
  }

  // B. Closed-Loop Autonomous Maneuvers & Steering
  if (g_maneuver.isActive()) {
    g_maneuver.update(sensors.line.raw_mask, sensors.getYaw());
  } else if (currentMode == ControlMode::LINE_FOLLOW) {
    executeLineFollow(false); // WITHOUT 90° turns
  } else if (currentMode == ControlMode::LINE_FOLLOW_90) {
    executeLineFollow(true); // WITH 90° turns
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

  // D. Deferred IMU calibration: only once fully at rest in the stand pose
  // (blocks ~2.2 s; servos hold the stand pose meanwhile)
  if (g_imuCalPending && gaitCtrl.robotAtRest() && !gaitCtrl.grabBusy() &&
      gaitCtrl.poseSent) {
    g_imuCalPending = false;
    sensors.calibrateIMU(500);
  }
}

// -----------------------------------------------------------------------------
//  Compact Binary Telemetry Packet (73 bytes, zero heap overhead)
//  Layout must match the DataView decoder in web_ui.h and test_udp_telemetry.py
// -----------------------------------------------------------------------------
struct __attribute__((packed)) BinaryTelemetryPacket {
  uint8_t magic;         // 0xAA (1 byte)
  uint8_t type;          // 0x01 = telemetry (1 byte)
  int16_t angles[8];     // 0.1 deg precision (-1800..+1800) -> 16 bytes
  int16_t grabDeg;       // 0.1 deg precision                -> 2 bytes
  uint8_t grabState;     // 0..6                             -> 1 byte
  uint8_t irMask;        // 8-bit tracking sensor mask       -> 1 byte
  int16_t line_err;      // 0.1 mm precision                 -> 2 bytes
  uint8_t junction;      // 0..4 (JunctionType enum)         -> 1 byte
  uint16_t tofRawMm[3];  // Front, Left, Right raw mm        -> 6 bytes
  uint16_t tofLpfMm[3];  // Front, Left, Right LPF mm        -> 6 bytes
  int16_t ax, ay, az;    // mg (-2000..+2000)                -> 6 bytes
  int16_t gx, gy, gz;    // 0.1 deg/s                        -> 6 bytes
  int16_t pitch_deg;     // deg (-180..+180)                 -> 2 bytes
  int16_t roll_deg;      // deg (-180..+180)                 -> 2 bytes
  int16_t yaw_deg;       // 0.1 deg, wrapped to -1800..+1799 -> 2 bytes
  uint8_t colorId;       // Sensor 1: 0=Red, 1=Green, 2=Blue -> 1 byte
  uint16_t colorRgb[3];  // Sensor 1: R, G, B intensities    -> 6 bytes
  uint8_t color2Id;      // Sensor 2: 0=Red, 1=Green, 2=Blue -> 1 byte
  uint16_t color2Rgb[3]; // Sensor 2: R, G, B intensities    -> 6 bytes
  uint8_t ctrlMode;      // ControlMode enum                 -> 1 byte
  uint8_t wallSource;    // 0=NONE, 1=LEFT_TOF, 2=RIGHT_TOF, 3=DUAL_TOF, 4=IMU_HOLD -> 1 byte
  int16_t wallErr;       // 0.1 mm precision (ToF) or 0.1 deg (IMU) -> 2 bytes
};
static_assert(sizeof(BinaryTelemetryPacket) == 73,
              "Telemetry layout changed: update web_ui.h decoder and test_udp_telemetry.py");

// 4. 10 Hz Telemetry Broadcast (Raw Binary UDP Port 8888 & WebSocket /ws)
void updateTelemetry() {
  // A. UDP registration: a client sends "PING" to port 8888 to receive unicast
  // telemetry. Any other packet is ignored, e.g. another robot's broadcast
  // telemetry on the same port, which used to steal the stream. Drain several
  // packets per tick so a busy network can't build up a backlog.
  for (int i = 0; i < 8; i++) {
    if (udpTelemetry.parsePacket() <= 0)
      break;
    char rxBuf[8];
    const int len = udpTelemetry.read(rxBuf, sizeof(rxBuf));
    if (len < 4 || memcmp(rxBuf, "PING", 4) != 0)
      continue;
    const IPAddress ip = udpTelemetry.remoteIP();
    const uint16_t port = udpTelemetry.remotePort();
    if (!g_hasSpecificUdpTarget || ip != g_targetUdpIp ||
        port != g_targetUdpPort) {
      g_targetUdpIp = ip;
      g_targetUdpPort = port;
      g_hasSpecificUdpTarget = true;
      Serial.printf("[UDP] Telemetry client registered: %s:%u\n",
                    ip.toString().c_str(), port);
    }
  }

  // B. Build binary packet directly from sensors & servos
  BinaryTelemetryPacket pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic = 0xAA;
  pkt.type = 0x01;

  for (int i = 0; i < 8; i++) {
    pkt.angles[i] = (int16_t)roundf(servos.lastDeg(i) * 10.0f);
  }
  pkt.grabDeg = (int16_t)roundf(servos.lastDeg(CH_GRAB) * 10.0f);
  pkt.grabState = (uint8_t)gaitCtrl.grabState;
  pkt.irMask = sensors.line.raw_mask;
  pkt.line_err = (int16_t)roundf(sensors.line.error_mm * 10.0f);
  pkt.junction = (uint8_t)sensors.line.junction;

  pkt.tofRawMm[0] = sensors.tof.front_raw_mm;
  pkt.tofRawMm[1] = sensors.tof.left_raw_mm;
  pkt.tofRawMm[2] = sensors.tof.right_raw_mm;

  pkt.tofLpfMm[0] = sensors.tof.front_lpf_mm;
  pkt.tofLpfMm[1] = sensors.tof.left_lpf_mm;
  pkt.tofLpfMm[2] = sensors.tof.right_lpf_mm;

  pkt.ax = sensors.imu.ax;
  pkt.ay = sensors.imu.ay;
  pkt.az = sensors.imu.az;
  pkt.gx = sensors.imu.gx;
  pkt.gy = sensors.imu.gy;
  pkt.gz = sensors.imu.gz;

  pkt.pitch_deg = sensors.imu.pitch_deg;
  pkt.roll_deg = sensors.imu.roll_deg;
  // Wrapped: the continuous yaw would overflow int16 after ~9 full turns
  pkt.yaw_deg = (int16_t)constrain(
      (int32_t)roundf(wrapDeg180(sensors.imu.yaw_deg) * 10.0f), -1800, 1799);

  pkt.colorId = sensors.color.s1.color_id;
  pkt.colorRgb[0] = sensors.color.s1.r;
  pkt.colorRgb[1] = sensors.color.s1.g;
  pkt.colorRgb[2] = sensors.color.s1.b;

  pkt.color2Id = sensors.color.s2.color_id;
  pkt.color2Rgb[0] = sensors.color.s2.r;
  pkt.color2Rgb[1] = sensors.color.s2.g;
  pkt.color2Rgb[2] = sensors.color.s2.b;

  pkt.ctrlMode = (uint8_t)currentMode;
  pkt.wallSource = (currentMode == ControlMode::WALL_FOLLOW_AUTO ||
                    currentMode == ControlMode::WALL_FOLLOW_LEFT ||
                    currentMode == ControlMode::WALL_FOLLOW_RIGHT)
                       ? g_wallSource
                       : 0;
  pkt.wallErr = (pkt.wallSource != 0) ? g_wallErr : 0;

  // C. Send over UDP (Broadcast or registered unicast IP)
  IPAddress destIp =
      g_hasSpecificUdpTarget
          ? g_targetUdpIp
          : (WiFi.status() == WL_CONNECTED ? WiFi.broadcastIP()
                                           : IPAddress(192, 168, 4, 255));

  udpTelemetry.beginPacket(destIp, g_targetUdpPort);
  udpTelemetry.write((const uint8_t *)&pkt, sizeof(pkt));
  udpTelemetry.endPacket();

  // D. Also push to connected WebSocket clients
  if (ws.count() > 0) {
    if (xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      for (const auto &client : ws.getClients()) {
        if (client && client->status() == WS_CONNECTED && client->canSend()) {
          client->binary((uint8_t *)&pkt, sizeof(pkt));
        }
      }
      xSemaphoreGive(g_wsMutex);
    }
  }
}

// -----------------------------------------------------------------------------
//  WebSocket Command Handler
// -----------------------------------------------------------------------------
void handleWebSocketMessage(void *arg, uint8_t *data, size_t len) {
  AwsFrameInfo *info = (AwsFrameInfo *)arg;
  if (info->final && info->index == 0 && info->len == len &&
      info->opcode == WS_TEXT) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, (const char *)data, len);
    if (err)
      return;

    // Any valid message (including "hb") keeps manual drive alive
    g_lastWsRxMs = millis();

    const char *cmd = doc["cmd"] | "";

    RobotCommand rcmd;
    memset(&rcmd, 0, sizeof(rcmd));
    rcmd.viaWs = true;

    if (strcmp(cmd, "hb") == 0) {
      // Heartbeat only (sent by the UI while a move is held)
    } else if (strcmp(cmd, "uturn") == 0) {
      rcmd.type = CmdType::U_TURN;
      xQueueSend(g_cmdQueue, &rcmd, 0);
    } else if (strcmp(cmd, "action") == 0) {
      rcmd.type = CmdType::ACTION;
      strncpy(rcmd.text, doc["action"] | "stop", sizeof(rcmd.text) - 1);
      xQueueSend(g_cmdQueue, &rcmd, 0);
    } else if (strcmp(cmd, "mode") == 0) {
      rcmd.type = CmdType::MODE;
      strncpy(rcmd.text, doc["mode"] | "", sizeof(rcmd.text) - 1);
      xQueueSend(g_cmdQueue, &rcmd, 0);
    } else if (strcmp(cmd, "params") == 0) {
      rcmd.type = CmdType::PARAMS;
      if (!doc["kp"].isNull()) {
        rcmd.params.kp = doc["kp"];
        rcmd.params.has_kp = true;
      }
      if (!doc["ki"].isNull()) {
        rcmd.params.ki = doc["ki"];
        rcmd.params.has_ki = true;
      }
      if (!doc["kd"].isNull()) {
        rcmd.params.kd = doc["kd"];
        rcmd.params.has_kd = true;
      }
      if (!doc["stride"].isNull()) {
        rcmd.params.stride =
            constrain((float)doc["stride"], STRIDE_MIN, STRIDE_MAX);
        rcmd.params.has_stride = true;
      }
      if (!doc["ground"].isNull()) {
        rcmd.params.ground = constrain(
            (float)doc["ground"], GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX);
        rcmd.params.has_ground = true;
      }
      if (!doc["lift"].isNull()) {
        rcmd.params.lift =
            constrain((float)doc["lift"], LIFT_HEIGHT_MIN, LIFT_HEIGHT_MAX);
        rcmd.params.has_lift = true;
      }
      if (!doc["cycle_ms"].isNull()) {
        rcmd.params.cycle_ms = constrain((int)doc["cycle_ms"],
                                         (int)GAIT_CYCLE_MIN_MS,
                                         (int)GAIT_CYCLE_MAX_MS);
        rcmd.params.has_cycle_ms = true;
      }
      if (!doc["speed"].isNull()) {
        rcmd.params.speed = (float)doc["speed"];
        rcmd.params.has_speed = true;
      }
      xQueueSend(g_cmdQueue, &rcmd, 0);
    } else if (strcmp(cmd, "get_settings") == 0) {
      sendAllSettingsWs();
    } else if (strcmp(cmd, "save_all") == 0) {
      g_settings.saveAll();
      sendAllSettingsWs();
    } else if (strcmp(cmd, "reload_all") == 0) {
      g_settings.loadAll();
      rcmd.type = CmdType::APPLY_SETTINGS;
      xQueueSend(g_cmdQueue, &rcmd, 0);
      sendAllSettingsWs();
    } else if (strcmp(cmd, "factory_reset") == 0) {
      g_settings.resetToFactory();
      rcmd.type = CmdType::APPLY_SETTINGS;
      xQueueSend(g_cmdQueue, &rcmd, 0);
      sendAllSettingsWs();
    } else if (strcmp(cmd, "set_gait") == 0) {
      if (!doc["ground"].isNull())
        g_settings.gait.ground_height = constrain(
            (float)doc["ground"], GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX);
      if (!doc["lift"].isNull())
        g_settings.gait.lift_height =
            constrain((float)doc["lift"], LIFT_HEIGHT_MIN, LIFT_HEIGHT_MAX);
      if (!doc["stride"].isNull())
        g_settings.gait.stride =
            constrain((float)doc["stride"], STRIDE_MIN, STRIDE_MAX);
      g_settings.sanitizeGait();
      if (doc["save"] | false)
        g_settings.saveGait();
      rcmd.type = CmdType::APPLY_SETTINGS;
      xQueueSend(g_cmdQueue, &rcmd, 0);
      sendAllSettingsWs();
    } else if (strcmp(cmd, "set_line_pid") == 0) {
      if (!doc["kp"].isNull())
        g_settings.line.kp = doc["kp"];
      if (!doc["ki"].isNull())
        g_settings.line.ki = doc["ki"];
      if (!doc["kd"].isNull())
        g_settings.line.kd = doc["kd"];
      if (!doc["max_steer"].isNull())
        g_settings.line.max_steer = doc["max_steer"];
      if (!doc["speed"].isNull())
        g_settings.line.speed = doc["speed"];
      if (!doc["junction_forward_mm"].isNull())
        g_settings.line.junction_forward_mm =
            constrain((float)doc["junction_forward_mm"], 0.0f, 300.0f);
      else if (!doc["junc_fwd"].isNull())
        g_settings.line.junction_forward_mm =
            constrain((float)doc["junc_fwd"], 0.0f, 300.0f);
      g_settings.sanitizeLine();
      if (doc["save"] | false)
        g_settings.saveLine();
      rcmd.type = CmdType::APPLY_SETTINGS;
      xQueueSend(g_cmdQueue, &rcmd, 0);
      sendAllSettingsWs();
    } else if (strcmp(cmd, "set_wall_pid") == 0) {
      if (!doc["kp"].isNull())
        g_settings.wall.kp = doc["kp"];
      if (!doc["ki"].isNull())
        g_settings.wall.ki = doc["ki"];
      if (!doc["kd"].isNull())
        g_settings.wall.kd = doc["kd"];
      if (!doc["max_steer"].isNull())
        g_settings.wall.max_steer = doc["max_steer"];
      if (!doc["speed"].isNull())
        g_settings.wall.speed = doc["speed"];
      if (!doc["target_dist"].isNull())
        g_settings.wall.target_dist_mm =
            constrain((float)doc["target_dist"], 30.0f, 300.0f);
      else if (!doc["target"].isNull())
        g_settings.wall.target_dist_mm =
            constrain((float)doc["target"], 30.0f, 300.0f);
      if (!doc["min_dist"].isNull())
        g_settings.wall.min_dist_mm =
            constrain((float)doc["min_dist"], 10.0f, 300.0f);
      if (!doc["max_dist"].isNull())
        g_settings.wall.max_dist_mm =
            constrain((float)doc["max_dist"], 30.0f, 600.0f);
      g_settings.sanitizeWall();
      if (doc["save"] | false)
        g_settings.saveWall();
      rcmd.type = CmdType::APPLY_SETTINGS;
      xQueueSend(g_cmdQueue, &rcmd, 0);
      sendAllSettingsWs();
    } else if (strcmp(cmd, "set_tof_cal") == 0) {
      if (!doc["front_offset"].isNull())
        g_settings.tof.front_offset_mm = constrain((int16_t)doc["front_offset"],
                                                   (int16_t)-500, (int16_t)100);
      if (!doc["left_offset"].isNull())
        g_settings.tof.left_offset_mm =
            constrain((int16_t)doc["left_offset"], (int16_t)-300, (int16_t)300);
      if (!doc["right_offset"].isNull())
        g_settings.tof.right_offset_mm = constrain((int16_t)doc["right_offset"],
                                                   (int16_t)-300, (int16_t)300);
      if (!doc["lpf_alpha"].isNull())
        g_settings.tof.lpf_alpha =
            constrain((float)doc["lpf_alpha"], 0.01f, 1.0f);
      g_settings.sanitizeToF();
      if (doc["save"] | false)
        g_settings.saveToF();
      sendAllSettingsWs();
    } else if (strcmp(cmd, "set_gripper_cal") == 0) {
      if (!doc["home"].isNull())
        g_settings.gripper.home_angle =
            constrain((float)doc["home"], 0.0f, 180.0f);
      if (!doc["grab"].isNull())
        g_settings.gripper.grab_angle =
            constrain((float)doc["grab"], 0.0f, 180.0f);
      if (!doc["release"].isNull())
        g_settings.gripper.release_angle =
            constrain((float)doc["release"], 0.0f, 180.0f);
      g_settings.sanitizeGripper();
      if (doc["save"] | false)
        g_settings.saveGripper();
      rcmd.type = CmdType::APPLY_SETTINGS;
      xQueueSend(g_cmdQueue, &rcmd, 0);
      sendAllSettingsWs();
    } else if (strcmp(cmd, "trims") == 0) {
      JsonArray arr = doc["trims"].as<JsonArray>();
      if (!arr.isNull() && arr.size() >= 8) {
        rcmd.type = CmdType::TRIMS;
        for (int i = 0; i < 8; i++) {
          rcmd.trims.values[i] = arr[i].as<float>();
        }
        rcmd.trims.save = doc["save"] | false;
        xQueueSend(g_cmdQueue, &rcmd, 0);
      }
    } else if (strcmp(cmd, "get_trims") == 0) {
      sendAllSettingsWs();
    } else if (strcmp(cmd, "grab") == 0) {
      rcmd.type = CmdType::GRAB;
      xQueueSend(g_cmdQueue, &rcmd, 0);
    } else if (strcmp(cmd, "release") == 0) {
      rcmd.type = CmdType::RELEASE;
      xQueueSend(g_cmdQueue, &rcmd, 0);
    } else if (strcmp(cmd, "abort_grab") == 0) {
      rcmd.type = CmdType::ABORT_GRAB;
      xQueueSend(g_cmdQueue, &rcmd, 0);
    } else if (strcmp(cmd, "stop") == 0) {
      rcmd.type = CmdType::STOP;
      xQueueSend(g_cmdQueue, &rcmd, 0);
    } else if (strcmp(cmd, "read_color") == 0) {
      rcmd.type = CmdType::READ_COLOR;
      xQueueSend(g_cmdQueue, &rcmd, 0);
    } else if (strcmp(cmd, "calibrate_imu") == 0) {
      rcmd.type = CmdType::CALIBRATE_IMU;
      xQueueSend(g_cmdQueue, &rcmd, 0);
    } else if (strcmp(cmd, "reset_trims") == 0) {
      rcmd.type = CmdType::RESET_TRIMS;
      xQueueSend(g_cmdQueue, &rcmd, 0);
    }
  }
}

void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    Serial.printf("[WS] Client #%u connected from %s (Heap: %u)\n",
                  client->id(), client->remoteIP().toString().c_str(),
                  ESP.getFreeHeap());
    lastCmdMs = millis();
    sendAllSettingsWs(client);
  } else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("[WS] Client #%u disconnected\n", client->id());
    RobotCommand rcmd{};
    rcmd.type = CmdType::CLIENT_LOST;
    xQueueSend(g_cmdQueue, &rcmd, 0);
  } else if (type == WS_EVT_DATA) {
    handleWebSocketMessage(arg, data, len);
  }
}

// -----------------------------------------------------------------------------
//  HTTP / REST API Setup
// -----------------------------------------------------------------------------
// AsyncWebServer can deliver a POST body in several chunks (index/total).
// A single-chunk body is used in place; a split one is assembled in
// request->_tempObject, which the server frees when the request ends.
// Returns true with body/bodyLen set once the whole body has arrived.
constexpr size_t REST_MAX_BODY = 4096;

static bool collectBody(AsyncWebServerRequest *request, uint8_t *data,
                        size_t len, size_t index, size_t total,
                        const uint8_t *&body, size_t &bodyLen) {
  if (index == 0 && len == total) {
    body = data;
    bodyLen = len;
    return true;
  }
  const bool last = (index + len >= total);
  if (total > REST_MAX_BODY) {
    if (last)
      request->send(413, "application/json",
                    "{\"status\":\"error\",\"message\":\"Body too large\"}");
    return false;
  }
  if (index == 0)
    request->_tempObject = malloc(total);
  if (request->_tempObject == nullptr) {
    if (last)
      request->send(500, "application/json",
                    "{\"status\":\"error\",\"message\":\"Out of memory\"}");
    return false;
  }
  if (index < total)
    memcpy((uint8_t *)request->_tempObject + index, data,
           min(len, total - index));
  if (!last)
    return false;
  body = (const uint8_t *)request->_tempObject;
  bodyLen = total;
  return true;
}

using JsonPostHandler = void (*)(AsyncWebServerRequest *, JsonDocument &);

// Registers a JSON POST endpoint: assembles the body, answers 400 for an
// empty body or invalid JSON, otherwise calls handler with the parsed doc.
static void onJsonPost(const char *uri, JsonPostHandler handler) {
  server.on(
      uri, HTTP_POST,
      [](AsyncWebServerRequest *request) {
        // The body callback never runs for an empty body, so answer here
        if (request->contentLength() == 0)
          request->send(400, "application/json",
                        "{\"status\":\"error\",\"message\":\"Empty body\"}");
      },
      NULL,
      [handler](AsyncWebServerRequest *request, uint8_t *data, size_t len,
                size_t index, size_t total) {
        const uint8_t *body = nullptr;
        size_t bodyLen = 0;
        if (!collectBody(request, data, len, index, total, body, bodyLen))
          return;
        JsonDocument doc;
        if (deserializeJson(doc, body, bodyLen)) {
          request->send(400, "application/json",
                        "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
          return;
        }
        handler(request, doc);
      });
}

void setupRestApi() {
  // 1. GET /api/settings - Retrieve all calibration constants
  server.on("/api/settings", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "application/json", serializeSettingsJson());
  });

  // 2. POST /api/settings - Update and save all settings
  onJsonPost(
      "/api/settings", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        if (doc["gait"].is<JsonObject>()) {
          JsonObject g = doc["gait"];
          if (!g["ground"].isNull())
            g_settings.gait.ground_height = constrain(
                (float)g["ground"], GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX);
          if (!g["lift"].isNull())
            g_settings.gait.lift_height =
                constrain((float)g["lift"], LIFT_HEIGHT_MIN, LIFT_HEIGHT_MAX);
          if (!g["stride"].isNull())
            g_settings.gait.stride =
                constrain((float)g["stride"], STRIDE_MIN, STRIDE_MAX);
        }
        if (doc["line"].is<JsonObject>()) {
          JsonObject l = doc["line"];
          if (!l["kp"].isNull())
            g_settings.line.kp = l["kp"];
          if (!l["ki"].isNull())
            g_settings.line.ki = l["ki"];
          if (!l["kd"].isNull())
            g_settings.line.kd = l["kd"];
          if (!l["max_steer"].isNull())
            g_settings.line.max_steer = l["max_steer"];
          if (!l["speed"].isNull())
            g_settings.line.speed = l["speed"];
          if (!l["junction_forward_mm"].isNull())
            g_settings.line.junction_forward_mm =
                constrain((float)l["junction_forward_mm"], 0.0f, 300.0f);
          else if (!l["junc_fwd"].isNull())
            g_settings.line.junction_forward_mm =
                constrain((float)l["junc_fwd"], 0.0f, 300.0f);
        }
        if (doc["wall"].is<JsonObject>()) {
          JsonObject w = doc["wall"];
          if (!w["kp"].isNull())
            g_settings.wall.kp = w["kp"];
          if (!w["ki"].isNull())
            g_settings.wall.ki = w["ki"];
          if (!w["kd"].isNull())
            g_settings.wall.kd = w["kd"];
          if (!w["max_steer"].isNull())
            g_settings.wall.max_steer = w["max_steer"];
          if (!w["speed"].isNull())
            g_settings.wall.speed = w["speed"];
          if (!w["target_dist"].isNull())
            g_settings.wall.target_dist_mm =
                constrain((float)w["target_dist"], 30.0f, 300.0f);
          else if (!w["target"].isNull())
            g_settings.wall.target_dist_mm =
                constrain((float)w["target"], 30.0f, 300.0f);
          if (!w["min_dist"].isNull())
            g_settings.wall.min_dist_mm =
                constrain((float)w["min_dist"], 10.0f, 300.0f);
          if (!w["max_dist"].isNull())
            g_settings.wall.max_dist_mm =
                constrain((float)w["max_dist"], 30.0f, 600.0f);
        }
        if (doc["tof"].is<JsonObject>()) {
          JsonObject t = doc["tof"];
          if (!t["front_offset"].isNull())
            g_settings.tof.front_offset_mm = constrain(
                (int16_t)t["front_offset"], (int16_t)-500, (int16_t)100);
          if (!t["left_offset"].isNull())
            g_settings.tof.left_offset_mm = constrain(
                (int16_t)t["left_offset"], (int16_t)-300, (int16_t)300);
          if (!t["right_offset"].isNull())
            g_settings.tof.right_offset_mm = constrain(
                (int16_t)t["right_offset"], (int16_t)-300, (int16_t)300);
          if (!t["lpf_alpha"].isNull())
            g_settings.tof.lpf_alpha =
                constrain((float)t["lpf_alpha"], 0.01f, 1.0f);
        }
        if (doc["gripper"].is<JsonObject>()) {
          JsonObject gr = doc["gripper"];
          if (!gr["home"].isNull())
            g_settings.gripper.home_angle =
                constrain((float)gr["home"], 0.0f, 180.0f);
          if (!gr["grab"].isNull())
            g_settings.gripper.grab_angle =
                constrain((float)gr["grab"], 0.0f, 180.0f);
          if (!gr["release"].isNull())
            g_settings.gripper.release_angle =
                constrain((float)gr["release"], 0.0f, 180.0f);
        }
        if (doc["trims"].is<JsonArray>()) {
          JsonArray arr = doc["trims"];
          for (int i = 0; i < 8 && i < (int)arr.size(); i++) {
            g_settings.servo_trim[i] =
                constrain(arr[i].as<float>(), -15.0f, 15.0f);
          }
        }

        g_settings.sanitizeAll();
        bool save = doc["save"] | true;
        if (save)
          g_settings.saveAll();

        RobotCommand rcmd{};
        rcmd.type = CmdType::APPLY_SETTINGS;
        xQueueSend(g_cmdQueue, &rcmd, 0);

        sendAllSettingsWs();
        request->send(200, "application/json",
                      "{\"status\":\"ok\",\"message\":\"Settings updated "
                      "successfully\"}");
      });

  // 3. POST /api/settings/gait - Calibrate Gait Kinematics
  onJsonPost(
      "/api/settings/gait", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        if (!doc["ground"].isNull())
          g_settings.gait.ground_height = constrain(
              (float)doc["ground"], GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX);
        if (!doc["lift"].isNull())
          g_settings.gait.lift_height =
              constrain((float)doc["lift"], LIFT_HEIGHT_MIN, LIFT_HEIGHT_MAX);
        if (!doc["stride"].isNull())
          g_settings.gait.stride =
              constrain((float)doc["stride"], STRIDE_MIN, STRIDE_MAX);
        g_settings.sanitizeGait();
        if (doc["save"] | true)
          g_settings.saveGait();

        RobotCommand rcmd{};
        rcmd.type = CmdType::APPLY_SETTINGS;
        xQueueSend(g_cmdQueue, &rcmd, 0);
        sendAllSettingsWs();
        request->send(
            200, "application/json",
            "{\"status\":\"ok\",\"message\":\"Gait settings saved\"}");
      });

  // 4. POST /api/settings/line - Calibrate Line Following PID
  onJsonPost(
      "/api/settings/line", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        if (!doc["kp"].isNull())
          g_settings.line.kp = doc["kp"];
        if (!doc["ki"].isNull())
          g_settings.line.ki = doc["ki"];
        if (!doc["kd"].isNull())
          g_settings.line.kd = doc["kd"];
        if (!doc["max_steer"].isNull())
          g_settings.line.max_steer = doc["max_steer"];
        if (!doc["speed"].isNull())
          g_settings.line.speed = doc["speed"];
        if (!doc["junction_forward_mm"].isNull())
          g_settings.line.junction_forward_mm =
              constrain((float)doc["junction_forward_mm"], 0.0f, 300.0f);
        else if (!doc["junc_fwd"].isNull())
          g_settings.line.junction_forward_mm =
              constrain((float)doc["junc_fwd"], 0.0f, 300.0f);
        g_settings.sanitizeLine();
        if (doc["save"] | true)
          g_settings.saveLine();

        RobotCommand rcmd{};
        rcmd.type = CmdType::APPLY_SETTINGS;
        xQueueSend(g_cmdQueue, &rcmd, 0);
        sendAllSettingsWs();
        request->send(
            200, "application/json",
            "{\"status\":\"ok\",\"message\":\"Line PID settings saved\"}");
      });

  // 5. POST /api/settings/wall - Calibrate Wall Following PID & Distances
  onJsonPost(
      "/api/settings/wall", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        if (!doc["kp"].isNull())
          g_settings.wall.kp = doc["kp"];
        if (!doc["ki"].isNull())
          g_settings.wall.ki = doc["ki"];
        if (!doc["kd"].isNull())
          g_settings.wall.kd = doc["kd"];
        if (!doc["max_steer"].isNull())
          g_settings.wall.max_steer = doc["max_steer"];
        if (!doc["speed"].isNull())
          g_settings.wall.speed = doc["speed"];
        if (!doc["target_dist"].isNull())
          g_settings.wall.target_dist_mm =
              constrain((float)doc["target_dist"], 30.0f, 300.0f);
        else if (!doc["target"].isNull())
          g_settings.wall.target_dist_mm =
              constrain((float)doc["target"], 30.0f, 300.0f);
        if (!doc["min_dist"].isNull())
          g_settings.wall.min_dist_mm =
              constrain((float)doc["min_dist"], 10.0f, 300.0f);
        if (!doc["max_dist"].isNull())
          g_settings.wall.max_dist_mm =
              constrain((float)doc["max_dist"], 30.0f, 600.0f);
        g_settings.sanitizeWall();
        if (doc["save"] | true)
          g_settings.saveWall();

        RobotCommand rcmd{};
        rcmd.type = CmdType::APPLY_SETTINGS;
        xQueueSend(g_cmdQueue, &rcmd, 0);
        sendAllSettingsWs();
        request->send(
            200, "application/json",
            "{\"status\":\"ok\",\"message\":\"Wall PID settings saved\"}");
      });

  // 6. POST /api/settings/tof - Calibrate ToF Offsets & LPF Alpha
  onJsonPost(
      "/api/settings/tof", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        if (!doc["front_offset"].isNull())
          g_settings.tof.front_offset_mm = constrain(
              (int16_t)doc["front_offset"], (int16_t)-500, (int16_t)100);
        if (!doc["left_offset"].isNull())
          g_settings.tof.left_offset_mm = constrain(
              (int16_t)doc["left_offset"], (int16_t)-300, (int16_t)300);
        if (!doc["right_offset"].isNull())
          g_settings.tof.right_offset_mm = constrain(
              (int16_t)doc["right_offset"], (int16_t)-300, (int16_t)300);
        if (!doc["lpf_alpha"].isNull())
          g_settings.tof.lpf_alpha =
              constrain((float)doc["lpf_alpha"], 0.01f, 1.0f);
        g_settings.sanitizeToF();
        if (doc["save"] | true)
          g_settings.saveToF();

        sendAllSettingsWs();
        request->send(
            200, "application/json",
            "{\"status\":\"ok\",\"message\":\"ToF calibration saved\"}");
      });

  // 7. POST /api/settings/gripper - Calibrate Gripper Angles
  onJsonPost(
      "/api/settings/gripper", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        if (!doc["home"].isNull())
          g_settings.gripper.home_angle =
              constrain((float)doc["home"], 0.0f, 180.0f);
        if (!doc["grab"].isNull())
          g_settings.gripper.grab_angle =
              constrain((float)doc["grab"], 0.0f, 180.0f);
        if (!doc["release"].isNull())
          g_settings.gripper.release_angle =
              constrain((float)doc["release"], 0.0f, 180.0f);
        g_settings.sanitizeGripper();
        if (doc["save"] | true)
          g_settings.saveGripper();

        RobotCommand rcmd{};
        rcmd.type = CmdType::APPLY_SETTINGS;
        xQueueSend(g_cmdQueue, &rcmd, 0);
        sendAllSettingsWs();
        request->send(
            200, "application/json",
            "{\"status\":\"ok\",\"message\":\"Gripper calibration saved\"}");
      });

  // 8. POST /api/settings/trims - Calibrate Servo Trims
  onJsonPost(
      "/api/settings/trims", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        if (!doc["trims"].is<JsonArray>()) {
          request->send(
              400, "application/json",
              "{\"status\":\"error\",\"message\":\"Invalid trims array\"}");
          return;
        }
        JsonArray arr = doc["trims"];
        RobotCommand rcmd{};
        rcmd.type = CmdType::TRIMS;
        // Channels missing from a short array keep their current trim
        for (int i = 0; i < 8; i++) {
          rcmd.trims.values[i] = (i < (int)arr.size())
                                     ? arr[i].as<float>()
                                     : g_settings.servo_trim[i];
        }
        rcmd.trims.save = doc["save"] | true;
        xQueueSend(g_cmdQueue, &rcmd, 0);

        sendAllSettingsWs();
        request->send(
            200, "application/json",
            "{\"status\":\"ok\",\"message\":\"Trims updated and saved\"}");
      });

  // 9. POST /api/settings/save - Save All to NVS
  server.on("/api/settings/save", HTTP_POST,
            [](AsyncWebServerRequest *request) {
              g_settings.saveAll();
              sendAllSettingsWs();
              request->send(200, "application/json",
                            "{\"status\":\"ok\",\"message\":\"All settings "
                            "saved to NVS Flash\"}");
            });

  // 10. POST /api/settings/reload - Reload from NVS
  server.on("/api/settings/reload", HTTP_POST,
            [](AsyncWebServerRequest *request) {
              g_settings.loadAll();
              RobotCommand rcmd{};
              rcmd.type = CmdType::APPLY_SETTINGS;
              xQueueSend(g_cmdQueue, &rcmd, 0);
              sendAllSettingsWs();
              request->send(200, "application/json",
                            "{\"status\":\"ok\",\"message\":\"Settings "
                            "reloaded from NVS Flash\"}");
            });

  // 11. POST /api/settings/reset - Factory Reset
  server.on(
      "/api/settings/reset", HTTP_POST, [](AsyncWebServerRequest *request) {
        g_settings.resetToFactory();
        RobotCommand rcmd{};
        rcmd.type = CmdType::APPLY_SETTINGS;
        xQueueSend(g_cmdQueue, &rcmd, 0);
        sendAllSettingsWs();
        request->send(
            200, "application/json",
            "{\"status\":\"ok\",\"message\":\"Reset to factory defaults\"}");
      });

  // 12. GET /api/sensors - Real-time JSON snapshot
  server.on("/api/sensors", HTTP_GET, [](AsyncWebServerRequest *request) {
    JsonDocument doc;
    doc["status"] = "ok";
    JsonObject line = doc["line"].to<JsonObject>();
    line["mask"] = sensors.line.raw_mask;
    line["error_mm"] = sensors.line.error_mm;
    line["junction"] = junctionToString(sensors.line.junction);
    line["on_line"] = sensors.line.on_line;

    JsonObject tof = doc["tof"].to<JsonObject>();
    tof["front_lpf"] = sensors.tof.front_lpf_mm;
    tof["front_raw"] = sensors.tof.front_raw_mm;
    tof["left_lpf"] = sensors.tof.left_lpf_mm;
    tof["left_raw"] = sensors.tof.left_raw_mm;
    tof["right_lpf"] = sensors.tof.right_lpf_mm;
    tof["right_raw"] = sensors.tof.right_raw_mm;
    tof["left_wall"] = sensors.tof.left_wall_mm;
    tof["right_wall"] = sensors.tof.right_wall_mm;

    JsonObject imu = doc["imu"].to<JsonObject>();
    imu["pitch"] = sensors.imu.pitch_deg;
    imu["roll"] = sensors.imu.roll_deg;
    imu["yaw"] = sensors.getYaw();
    imu["ax"] = sensors.imu.ax;
    imu["ay"] = sensors.imu.ay;
    imu["az"] = sensors.imu.az;
    imu["gx"] = sensors.imu.gx;
    imu["gy"] = sensors.imu.gy;
    imu["gz"] = sensors.imu.gz;

    JsonObject color = doc["color"].to<JsonObject>();
    color["id"] = sensors.color.s1.color_id;
    color["r"] = sensors.color.s1.r;
    color["g"] = sensors.color.s1.g;
    color["b"] = sensors.color.s1.b;

    JsonObject col1 = color["s1"].to<JsonObject>();
    col1["id"] = sensors.color.s1.color_id;
    col1["r"] = sensors.color.s1.r;
    col1["g"] = sensors.color.s1.g;
    col1["b"] = sensors.color.s1.b;
    col1["dark"] = sensors.color.s1.dark;

    JsonObject col2 = color["s2"].to<JsonObject>();
    col2["id"] = sensors.color.s2.color_id;
    col2["r"] = sensors.color.s2.r;
    col2["g"] = sensors.color.s2.g;
    col2["b"] = sensors.color.s2.b;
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

  // 13. POST /api/imu/calibrate - Calibrate IMU in standing pose
  // Queued to the main loop (never touch I2C from the AsyncTCP task); the
  // robot stops and calibrates once it is standing still.
  server.on("/api/imu/calibrate", HTTP_POST,
            [](AsyncWebServerRequest *request) {
              RobotCommand rcmd{};
              rcmd.type = CmdType::CALIBRATE_IMU;
              xQueueSend(g_cmdQueue, &rcmd, 0);
              request->send(202, "application/json",
                            "{\"status\":\"queued\",\"message\":\"IMU "
                            "calibration runs once the robot stands still\"}");
            });

  // 14. POST /api/action - Motion execution
  onJsonPost(
      "/api/action", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        const char *act = doc["action"] | "stop";
        RobotCommand rcmd{};
        rcmd.type = CmdType::ACTION;
        strncpy(rcmd.text, act, sizeof(rcmd.text) - 1);
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\"}");
      });

  // 14. POST /api/mode - Mode selection
  onJsonPost(
      "/api/mode", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        const char *m = doc["mode"] | "stop";
        RobotCommand rcmd{};
        rcmd.type = CmdType::MODE;
        strncpy(rcmd.text, m, sizeof(rcmd.text) - 1);
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\"}");
      });

  // 14a. POST /api/stop - Emergency halt and neutral stance
  server.on("/api/stop", HTTP_POST, [](AsyncWebServerRequest *request) {
    RobotCommand rcmd{};
    rcmd.type = CmdType::STOP;
    xQueueSend(g_cmdQueue, &rcmd, 0);
    request->send(200, "application/json",
                  "{\"status\":\"ok\",\"mode\":\"STOP\"}");
  });

  // 14b. POST /api/line_follow - Trigger Line Following with or without 90 deg
  // turns
  onJsonPost(
      "/api/line_follow", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        bool enable90 = doc["enable_90"] | false;
        RobotCommand rcmd{};
        rcmd.type = CmdType::MODE;
        strncpy(rcmd.text, enable90 ? "follow_line_90" : "follow_line",
                sizeof(rcmd.text) - 1);
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json",
                      enable90
                          ? "{\"status\":\"ok\",\"mode\":\"LINE_FOLLOW_90\"}"
                          : "{\"status\":\"ok\",\"mode\":\"LINE_FOLLOW\"}");
      });

  // 14b2. POST /api/wall_follow - Trigger Wall Follow Mode (auto, left, right)
  onJsonPost(
      "/api/wall_follow", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        const char *wmode = doc["mode"] | "auto";
        RobotCommand rcmd{};
        rcmd.type = CmdType::MODE;
        if (strcmp(wmode, "left") == 0)
          strncpy(rcmd.text, "follow_wall_left", sizeof(rcmd.text) - 1);
        else if (strcmp(wmode, "right") == 0)
          strncpy(rcmd.text, "follow_wall_right", sizeof(rcmd.text) - 1);
        else
          strncpy(rcmd.text, "follow_wall_auto", sizeof(rcmd.text) - 1);
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json",
                      String("{\"status\":\"ok\",\"mode\":\"") +
                          rcmd.text + "\"}");
      });

  // 14c. POST /api/turn/left - Autonomous 90° Turn Left (Right pos, Left neg
  // stride, IMU Kalman)
  server.on("/api/turn/left", HTTP_POST, [](AsyncWebServerRequest *request) {
    RobotCommand rcmd{};
    rcmd.type = CmdType::ACTION;
    strncpy(rcmd.text, "turn_left", sizeof(rcmd.text) - 1);
    xQueueSend(g_cmdQueue, &rcmd, 0);
    request->send(200, "application/json",
                  "{\"status\":\"ok\",\"turn\":\"TURN_LEFT_90\"}");
  });

  // 14d. POST /api/turn/right - Autonomous 90° Turn Right (Left pos, Right neg
  // stride, IMU Kalman)
  server.on("/api/turn/right", HTTP_POST, [](AsyncWebServerRequest *request) {
    RobotCommand rcmd{};
    rcmd.type = CmdType::ACTION;
    strncpy(rcmd.text, "turn_right", sizeof(rcmd.text) - 1);
    xQueueSend(g_cmdQueue, &rcmd, 0);
    request->send(200, "application/json",
                  "{\"status\":\"ok\",\"turn\":\"TURN_RIGHT_90\"}");
  });

  // 14e. POST /api/turn/left_line - Turn Left Line (fwd NVS mm -> 60° IMU ->
  // center line)
  server.on("/api/turn/left_line", HTTP_POST,
            [](AsyncWebServerRequest *request) {
              RobotCommand rcmd{};
              rcmd.type = CmdType::ACTION;
              strncpy(rcmd.text, "turn_left_line", sizeof(rcmd.text) - 1);
              xQueueSend(g_cmdQueue, &rcmd, 0);
              request->send(200, "application/json",
                            "{\"status\":\"ok\",\"turn\":\"TURN_LEFT_LINE\"}");
            });

  // 14f. POST /api/turn/right_line - Turn Right Line (fwd NVS mm -> 60° IMU ->
  // center line)
  server.on("/api/turn/right_line", HTTP_POST,
            [](AsyncWebServerRequest *request) {
              RobotCommand rcmd{};
              rcmd.type = CmdType::ACTION;
              strncpy(rcmd.text, "turn_right_line", sizeof(rcmd.text) - 1);
              xQueueSend(g_cmdQueue, &rcmd, 0);
              request->send(200, "application/json",
                            "{\"status\":\"ok\",\"turn\":\"TURN_RIGHT_LINE\"}");
            });

  // 14g. POST /api/turn/uturn - Autonomous 180° U-Turn (IMU Kalman)
  server.on("/api/turn/uturn", HTTP_POST, [](AsyncWebServerRequest *request) {
    RobotCommand rcmd{};
    rcmd.type = CmdType::ACTION;
    strncpy(rcmd.text, "uturn", sizeof(rcmd.text) - 1);
    xQueueSend(g_cmdQueue, &rcmd, 0);
    request->send(200, "application/json",
                  "{\"status\":\"ok\",\"turn\":\"UTURN_180\"}");
  });

  // 14h. POST /api/turn/uturn_line - Autonomous U-Turn Line (120° IMU + optical
  // line lock)
  server.on("/api/turn/uturn_line", HTTP_POST,
            [](AsyncWebServerRequest *request) {
              RobotCommand rcmd{};
              rcmd.type = CmdType::ACTION;
              strncpy(rcmd.text, "uturn_line", sizeof(rcmd.text) - 1);
              xQueueSend(g_cmdQueue, &rcmd, 0);
              request->send(200, "application/json",
                            "{\"status\":\"ok\",\"turn\":\"UTURN_LINE\"}");
            });

  // 15. POST /api/gripper - Gripper triggers
  onJsonPost(
      "/api/gripper", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        const char *c = doc["cmd"] | "";
        RobotCommand rcmd{};
        if (strcmp(c, "grab") == 0)
          rcmd.type = CmdType::GRAB;
        else if (strcmp(c, "release") == 0)
          rcmd.type = CmdType::RELEASE;
        else if (strcmp(c, "abort") == 0)
          rcmd.type = CmdType::ABORT_GRAB;
        else {
          request->send(400, "application/json",
                        "{\"status\":\"error\",\"message\":\"Unknown cmd\"}");
          return;
        }
        xQueueSend(g_cmdQueue, &rcmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\"}");
      });

  // 16. POST /api/udp/target - Register client IP/port for dedicated UDP
  // streaming
  onJsonPost(
      "/api/udp/target", [](AsyncWebServerRequest *request, JsonDocument &doc) {
        const char *ipStr = doc["ip"] | "";
        uint16_t port = doc["port"] | TELEMETRY_UDP_PORT;
        IPAddress ip;
        if (ip.fromString(ipStr)) {
          g_targetUdpIp = ip;
          g_targetUdpPort = port;
          g_hasSpecificUdpTarget = true;
          Serial.printf("[UDP] Unicast target registered: %s:%u\n", ipStr,
                        port);
          request->send(200, "application/json",
                        "{\"status\":\"ok\",\"message\":\"UDP target set\"}");
        } else {
          g_hasSpecificUdpTarget = false;
          request->send(
              200, "application/json",
              "{\"status\":\"ok\",\"message\":\"Reverted to broadcast UDP\"}");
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
  g_wsMutex = xSemaphoreCreateMutex();
  g_cmdQueue = xQueueCreate(16, sizeof(RobotCommand));

  // 1. Load NVS Flash Settings & Apply to System
  Serial.println("[INIT] Loading NVS Settings from Flash...");
  g_settings.loadAll();
  // gaitCtrl was constructed before NVS was loaded: re-read gait & gripper
  gaitCtrl.initFromSettings();
  applyAllSettings();

  // 2. Initialize Direct ESP32-S3 PWM Servos
  Serial.println("[INIT] Initializing Direct ESP32-S3 Hardware PWM Servos "
                 "(LEDC & MCPWM)...");
  servos.begin();

  // Set neutral position (90 deg) first
  for (uint8_t ch = 0; ch < 8; ch++) {
    servos.writeAngle(ch, 90.0f);
  }
  delay(400);

  // Initialize Physical Buttons (GPIO 39 & GPIO 40)
  pinMode(PIN_BUTTON0, INPUT_PULLUP);
  pinMode(PIN_BUTTON1, INPUT_PULLUP);

  // 3. Initialize Sensors (Dual I2C, 3x ToF, BMI160, Color, Indicator LED)
  Serial.println("[INIT] Initializing sensors (Dual I2C + GPIO)...");
  sensors_begin();

  // Initialize I2C0 OLED Display
  if (oled.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR)) {
    g_oledOk = true;
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(0, 0);
    oled.println("EN2533 Zeven Quad");
    oled.println("Booting...");
    oled.display();
    Serial.println("[OK] I2C0 SSD1306 OLED initialized at 0x3C.");
  } else {
    Serial.println("[WARN] OLED not detected at 0x3C.");
  }

  // Stand up sequence
  gaitCtrl.setGroundDistance(groundDistance);
  int startH = (int)HIGHT_LOW;
  int endH = (int)groundDistance;
  int stepDir = (endH >= startH) ? 1 : -1;
  for (int h = startH; h != endH + stepDir; h += stepDir) {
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
    Serial.printf("\n[WIFI] Connected! IP: %s\n",
                  WiFi.localIP().toString().c_str());
  } else {
    Serial.println(
        "\n[WIFI] Connection failed. Starting AP: Zeven_ESP32_Robot");
    WiFi.mode(WIFI_AP);
    WiFi.softAP("Zeven_ESP32_Robot", "12345678");
    Serial.printf("[WIFI] AP IP: %s\n", WiFi.softAPIP().toString().c_str());
  }

  // 5. Setup UDP Telemetry Socket
  udpTelemetry.begin(TELEMETRY_UDP_PORT);
  Serial.printf("[UDP] Telemetry stream initialized on port %u\n",
                TELEMETRY_UDP_PORT);

  // 6. Setup Async Web Server, WebSocket & REST API
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    AsyncWebServerResponse *response = request->beginResponse_P(
        200, "text/html", INDEX_HTML_GZ, INDEX_HTML_GZ_LEN);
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

  // Calibrate IMU while standing stationary in ready pose (500 cycles)
  Serial.println("[IMU] Robot standing stable. Calibrating IMU zero-rate bias "
                 "& reference attitude (500 cycles)...");
  sensors.calibrateIMU(500);

  // 7. Single-Loop Cooperative Architecture (No FreeRTOS background tasks)
  Serial.println("[SYSTEM] Single-Loop Architecture Initialized: 500Hz IMU, "
                 "50Hz Servos, 30Hz Sensors.");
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
  uint32_t nowMs = millis();

  // 1. IMU Acquisition & Kalman Filter (500 Hz -> every 2,000 µs)
  static uint32_t lastImuUs = 0;
  if ((uint32_t)(nowUs - lastImuUs) >= IMU_LOOP_US) {
    lastImuUs = nowUs;
    updateIMU();
  }

  // 2. Servo Motors, Gait Kinematics & Closed-Loop Steering (50 Hz -> every
  // 20,000 µs)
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

  // 4a. OLED status display (4 Hz; frame pushed only when the text changed)
  static uint32_t lastOledMs = 0;
  if (nowMs - lastOledMs >= 250) {
    lastOledMs = nowMs;
    updateOLED();
  }

  // 4b. Physical Push Buttons (Button 0 on GPIO 39, Button 1 on GPIO 40)
  static uint32_t lastBtnMs = 0;
  if (nowMs - lastBtnMs >= 20) { // Poll buttons every 20ms
    lastBtnMs = nowMs;
    updateButtons();
  }

  // 5. Periodic WebSocket Housekeeping (every 50 ms)
  static uint32_t lastWsCleanupMs = 0;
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
    Serial.printf("[HEARTBEAT] Single Loop | Core %d | Heap: %u | WS: %u | "
                  "Yaw: %.1f° | Rates: IMU 500Hz, Servo 50Hz, Sns 30Hz\n",
                  xPortGetCoreID(), ESP.getFreeHeap(), ws.count(),
                  sensors.getYaw());
  }

  // Yield CPU to background WiFi / network stack
  yield();
}