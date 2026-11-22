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
  float integral = 0.0f;        // mm*s
  float last_error = 0.0f;      // mm
  bool have_prev = false;       // last_error valid (false after reset / line lost)
  uint32_t last_sample_ms = 0;  // line tracker sample the PID last ran on
} pid;

// -----------------------------------------------------------------------------
//  Control Modes, Commands & Shared State
// -----------------------------------------------------------------------------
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

static bool isWallMode(ControlMode m) {
  return m == ControlMode::WALL_FOLLOW_AUTO || m == ControlMode::WALL_FOLLOW_LEFT ||
         m == ControlMode::WALL_FOLLOW_RIGHT;
}

// Commands queued from the web/REST/buttons to the main loop
enum class CmdType {
  ACTION,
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
    float kp, ki, kd, stride, ground, lift;
    int cycle_ms;
    bool has_kp, has_ki, has_kd, has_stride, has_ground, has_lift, has_cycle_ms;
  } params;
  struct {
    float values[8];
    bool save;
  } trims;
};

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

// Forward Declarations
void resetWallFollowState();
void resetLineFollowState();

// Queue a command without payload for the main loop
static void queueCmd(CmdType type, const char *text = nullptr, bool viaWs = false) {
  RobotCommand cmd{};
  cmd.type = type;
  cmd.viaWs = viaWs;
  if (text)
    strncpy(cmd.text, text, sizeof(cmd.text) - 1);
  xQueueSend(g_cmdQueue, &cmd, 0);
}

// Queue new servo trims; channels missing from a short array keep their trim
static void queueTrims(JsonArrayConst arr, bool save) {
  RobotCommand cmd{};
  cmd.type = CmdType::TRIMS;
  for (size_t i = 0; i < 8; i++) {
    cmd.trims.values[i] = (i < arr.size()) ? arr[i].as<float>() : g_settings.servo_trim[i];
  }
  cmd.trims.save = save;
  xQueueSend(g_cmdQueue, &cmd, 0);
}

// Wrap an angle to [-180, +180) deg (for display / 16-bit telemetry; the
// controllers keep using the continuous yaw)
static float wrapDeg180(float deg) {
  deg = fmodf(deg + 180.0f, 360.0f);
  if (deg < 0.0f)
    deg += 360.0f;
  return deg - 180.0f;
}

// -----------------------------------------------------------------------------
//  Settings Sync & Editing
// -----------------------------------------------------------------------------
void applyAllSettings() {
  gaitCtrl.setGroundDistance(g_settings.gait.ground_height);
  gaitCtrl.setStepHeight(g_settings.gait.lift_height);
  gaitCtrl.stepLength = g_settings.gait.stride;

  // Gripper calibration: grab/release angles are used by the next sequence;
  // a new home angle is swept to now if no sequence is running.
  gaitCtrl.grabAngle = g_settings.gripper.grab_angle;
  gaitCtrl.releaseAngle = g_settings.gripper.release_angle;
  if (!gaitCtrl.grabBusy()) {
    gaitCtrl.grabServoTarget = g_settings.gripper.home_angle;
  }
}

// Settings groups editable over WebSocket ("set_*") and REST
// (POST /api/settings/<group>). apply: re-apply to the gait/gripper afterwards.
struct SettingsEndpoint {
  SettingsGroup group;
  const char *wsCmd;
  bool apply;
};
static const SettingsEndpoint SETTINGS_ENDPOINTS[] = {
    {SettingsGroup::GAIT, "set_gait", true},
    {SettingsGroup::LINE, "set_line_pid", true},
    {SettingsGroup::WALL, "set_wall_pid", true},
    {SettingsGroup::TOF, "set_tof_cal", false},
    {SettingsGroup::GRIPPER, "set_gripper_cal", true},
};

String serializeSettingsJson() {
  JsonDocument doc;
  doc["status"] = "ok";
  doc["type"] = "settings"; // The web UI only applies WS messages tagged "settings"
  for (const SettingsEndpoint &e : SETTINGS_ENDPOINTS) {
    g_settings.toJson(e.group, doc[SETTINGS_JSON_NAME[(int)e.group]].to<JsonObject>());
  }
  doc["gait"]["cycle_ms"] = gaitCtrl.cycleMs;
  JsonArray trims = doc["trims"].to<JsonArray>();
  for (float t : g_settings.servo_trim) {
    trims.add(t);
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

// A settings edit from WS/REST: copy + bounds-check the fields, save if
// asked, re-apply, and push the new settings to all WebSocket clients
static void applySettingsEdit(const SettingsEndpoint &e, JsonVariantConst obj, bool save) {
  g_settings.fromJson(e.group, obj);
  if (save)
    g_settings.save(e.group);
  if (e.apply)
    queueCmd(CmdType::APPLY_SETTINGS);
  sendAllSettingsWs();
}

// Whole-settings operations (WS command, REST path)
enum class SettingsOp { SAVE, RELOAD, RESET };
static const struct {
  const char *wsCmd;
  const char *path;
  SettingsOp op;
  const char *message;
} SETTINGS_OPS[] = {
    {"save_all", "/api/settings/save", SettingsOp::SAVE, "All settings saved to NVS Flash"},
    {"reload_all", "/api/settings/reload", SettingsOp::RELOAD, "Settings reloaded from NVS Flash"},
    {"factory_reset", "/api/settings/reset", SettingsOp::RESET, "Reset to factory defaults"},
};

static void runSettingsOp(SettingsOp op) {
  if (op == SettingsOp::SAVE) {
    g_settings.saveAll();
  } else {
    if (op == SettingsOp::RELOAD)
      g_settings.loadAll();
    else
      g_settings.resetToFactory();
    queueCmd(CmdType::APPLY_SETTINGS);
  }
  sendAllSettingsWs();
}

// -----------------------------------------------------------------------------
//  Autonomous IMU-Guided Maneuvers
// -----------------------------------------------------------------------------
enum class ManeuverType : uint8_t {
  NONE = 0,
  TURN_LEFT_90,    // Standalone 90° turn left
  TURN_RIGHT_90,   // Standalone 90° turn right
  TURN_LEFT_LINE,  // Forward NVS mm -> turn left 60° -> lock line with center sensors
  TURN_RIGHT_LINE, // Forward NVS mm -> turn right 60° -> lock line with center sensors
  UTURN_180,       // Standalone U-turn: rotate 180° from IMU
  UTURN_LINE       // Rotate 120° from IMU -> lock line with center sensors
};

// Per-maneuver parameters, indexed by ManeuverType
struct ManeuverDef {
  const char *name;
  float angleDeg;    // IMU-measured turn angle
  float direction;   // -1 left, +1 right
  bool forwardFirst; // walk junction_forward_mm before turning
  bool seekLine;     // then keep turning until the center sensors see the line
};
static const ManeuverDef MANEUVERS[] = {
    {"None", 0.0f, 0.0f, false, false},
    {"Turn Left 90", IMU_TURN_LEFT_90_DEG, -1.0f, false, false},
    {"Turn Right 90", IMU_TURN_RIGHT_90_DEG, +1.0f, false, false},
    {"Turn Left Line", IMU_TURN_LINE_PRE_DEG, -1.0f, true, true},
    {"Turn Right Line", IMU_TURN_LINE_PRE_DEG, +1.0f, true, true},
    {"U-Turn 180", IMU_UTURN_DEG, -1.0f, false, false},
    {"U-Turn Line", IMU_UTURN_LINE_PRE_DEG, -1.0f, false, true},
};
static_assert(sizeof(MANEUVERS) / sizeof(MANEUVERS[0]) == (size_t)ManeuverType::UTURN_LINE + 1,
              "MANEUVERS must match ManeuverType");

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
  unsigned long stateStartMs = 0;
  ControlMode returnMode = ControlMode::STOP;

  bool isActive() const { return type != ManeuverType::NONE; }
  const ManeuverDef &def() const { return MANEUVERS[(int)type]; }

  void start(ManeuverType m, ControlMode resumeMode = ControlMode::STOP) {
    if (gaitCtrl.grabBusy()) {
      Serial.println(F("[MANEUVER] Ignored: grab/release sequence running"));
      return;
    }
    gaitCtrl.setGait(GAIT_TROT);
    type = m;
    returnMode = resumeMode;
    if (def().forwardFirst) {
      gaitCtrl.resetDistanceWalked();
      gaitCtrl.walkForward();
      enter(ManeuverSubState::FORWARD_MM);
      Serial.printf("[MANEUVER] %s: moving forward %.1f mm...\n", def().name,
                    g_settings.line.junction_forward_mm);
    } else {
      enter(ManeuverSubState::IMU_TURN);
      Serial.printf("[MANEUVER] %s: turning %.0f deg (IMU-guided, %.1f s limit)...\n",
                    def().name, def().angleDeg, turnTimeoutMs() / 1000.0f);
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
    const unsigned long elapsed = millis() - stateStartMs;
    const float turned = fabsf(currentYaw - startYaw);

    switch (state) {
    case ManeuverSubState::FORWARD_MM:
      if (gaitCtrl.getDistanceWalked() >= g_settings.line.junction_forward_mm ||
          elapsed >= 4000) {
        Serial.printf("[MANEUVER] Fwd done (%.1fmm). Turning %.1f deg...\n",
                      gaitCtrl.getDistanceWalked(), def().angleDeg);
        enter(ManeuverSubState::IMU_TURN);
      }
      break;

    case ManeuverSubState::IMU_TURN:
      pivot();
      if (turned >= def().angleDeg || elapsed >= turnTimeoutMs()) {
        if (turned >= def().angleDeg) {
          Serial.printf("[MANEUVER] %s: turned %.1f deg (target %.1f deg)\n", def().name,
                        turned, def().angleDeg);
        } else {
          Serial.printf("[MANEUVER] %s: TIMED OUT after %lu ms at %.1f of %.1f deg "
                        "(pivot too slow?)\n", def().name, elapsed, turned, def().angleDeg);
        }
        if (def().seekLine) {
          Serial.println(F("[MANEUVER] Turning on until a center sensor sees the line..."));
          enter(ManeuverSubState::LINE_SEEK);
        } else {
          finish();
        }
      }
      break;

    case ManeuverSubState::LINE_SEEK:
      pivot();
      // Center sensors S4 (bit 4, 0x10) or S5 (bit 3, 0x08) -> bitmask 0x18
      if ((irMask & 0x18) != 0 || elapsed >= 4000) {
        if (irMask & 0x18) {
          Serial.println(F("[MANEUVER] Center sensors (S4/S5) locked onto line! "
                           "Maneuver complete."));
        } else {
          Serial.printf("[MANEUVER] %s: line not found within 4 s of seeking, "
                        "stopping the turn\n", def().name);
        }
        resetLineFollowState();
        finish();
      }
      break;

    default:
      break;
    }
  }

private:
  // An IMU turn gets IMU_TURN_TIMEOUT_MS_PER_90 per 90° (180° -> 16 s), never
  // less than one 90° budget, so long turns are not cut short by a fixed cap
  uint32_t turnTimeoutMs() const {
    const uint32_t scaled =
        (uint32_t)(def().angleDeg / 90.0f * (float)IMU_TURN_TIMEOUT_MS_PER_90);
    return max(IMU_TURN_TIMEOUT_MS_PER_90, scaled);
  }

  // Switch sub-state; a turn phase takes its yaw baseline and starts pivoting
  void enter(ManeuverSubState s) {
    state = s;
    stateStartMs = millis();
    if (s == ManeuverSubState::IMU_TURN) {
      startYaw = sensors.getYaw();
      pivot();
    }
  }

  void pivot() {
    gaitCtrl.strideTarget = 0.0f;
    gaitCtrl.turnTarget = def().direction;
    gaitCtrl.liftTarget = 1.0f;
  }

  // Done: resume the mode the maneuver was started from
  void finish() {
    type = ManeuverType::NONE;
    state = ManeuverSubState::IDLE;
    currentMode = returnMode;
    if (currentMode == ControlMode::STOP)
      gaitCtrl.stop();
    else
      gaitCtrl.walkForward();
  }
};

static ManeuverController g_maneuver;

// -----------------------------------------------------------------------------
//  Command Processor (runs in the main loop)
// -----------------------------------------------------------------------------
// ACTION names that start an autonomous maneuver
static const struct {
  const char *name;
  ManeuverType type;
} MANEUVER_ACTIONS[] = {
    {"turn_left", ManeuverType::TURN_LEFT_90},        {"left_90", ManeuverType::TURN_LEFT_90},
    {"turn_right", ManeuverType::TURN_RIGHT_90},      {"right_90", ManeuverType::TURN_RIGHT_90},
    {"turn_left_line", ManeuverType::TURN_LEFT_LINE}, {"turn_right_line", ManeuverType::TURN_RIGHT_LINE},
    {"uturn", ManeuverType::UTURN_180},               {"uturn_line", ManeuverType::UTURN_LINE},
};

// ACTION names for manual driving
static const struct {
  const char *name;
  void (GaitController::*move)();
} MANUAL_ACTIONS[] = {
    {"front", &GaitController::walkForward}, {"fwd", &GaitController::walkForward},
    {"walk", &GaitController::walkForward},  {"back", &GaitController::walkBackward},
    {"bwd", &GaitController::walkBackward},  {"left", &GaitController::turnLeft},
    {"right", &GaitController::turnRight},
};

// MODE names for the autonomous follow modes
static const struct {
  const char *name;
  ControlMode mode;
} FOLLOW_MODES[] = {
    {"follow_line", ControlMode::LINE_FOLLOW},
    {"follow_line_90", ControlMode::LINE_FOLLOW_90},
    {"follow_wall_auto", ControlMode::WALL_FOLLOW_AUTO},
    {"follow_wall", ControlMode::WALL_FOLLOW_AUTO},
    {"wall_auto", ControlMode::WALL_FOLLOW_AUTO},
    {"wall", ControlMode::WALL_FOLLOW_AUTO},
    {"follow_wall_left", ControlMode::WALL_FOLLOW_LEFT},
    {"wall_left", ControlMode::WALL_FOLLOW_LEFT},
    {"follow_wall_right", ControlMode::WALL_FOLLOW_RIGHT},
    {"wall_right", ControlMode::WALL_FOLLOW_RIGHT},
};

// Soft stop of everything: the gait ramps to rest over RAMP_MS (no leg snap);
// a running grab is aborted
static void stopAll() {
  g_maneuver.stop();
  currentMode = ControlMode::STOP;
  gaitCtrl.stop();
}

void processCommand(const RobotCommand &cmd) {
  switch (cmd.type) {
  case CmdType::ACTION:
    for (const auto &a : MANEUVER_ACTIONS) {
      if (strcmp(cmd.text, a.name) == 0) {
        g_maneuver.start(a.type, ControlMode::STOP);
        return;
      }
    }
    for (const auto &a : MANUAL_ACTIONS) {
      if (strcmp(cmd.text, a.name) == 0) {
        g_maneuver.cancel();
        currentMode = ControlMode::MANUAL;
        g_manualViaWs = cmd.viaWs;
        gaitCtrl.setGait(GAIT_TROT);
        (gaitCtrl.*a.move)();
        return;
      }
    }
    // "stop", or anything unknown (logged so a misnamed command is visible)
    if (strcmp(cmd.text, "stop") != 0)
      Serial.printf("[CMD] Unknown action '%s' -> stopping\n", cmd.text);
    stopAll();
    break;

  case CmdType::MODE:
    // The grab/release sequence owns the legs until it finishes (stop aborts it)
    if (gaitCtrl.grabBusy()) {
      Serial.println(F("[CMD] Mode change ignored: grab/release sequence running"));
      break;
    }
    if (strcmp(cmd.text, "trot") == 0 || strcmp(cmd.text, "creep") == 0) {
      gaitCtrl.setGait(cmd.text[0] == 'c' ? GAIT_CREEP : GAIT_TROT);
      break;
    }
    if (strcmp(cmd.text, "walk") == 0) { // Same as ACTION "walk"
      RobotCommand walk = cmd;
      walk.type = CmdType::ACTION;
      processCommand(walk);
      break;
    }
    for (const auto &m : FOLLOW_MODES) {
      if (strcmp(cmd.text, m.name) == 0) {
        g_maneuver.cancel();
        currentMode = m.mode;
        resetLineFollowState();
        resetWallFollowState();
        gaitCtrl.setGait(GAIT_TROT);
        if (isWallMode(m.mode))
          gaitCtrl.stepLength = g_settings.gait.stride;
        gaitCtrl.walkForward();
        break;
      }
    }
    break;

  case CmdType::PARAMS:
    // Live (unsaved) tuning; line gains get the stored settings' bounds
    if (cmd.params.has_kp)
      g_settings.line.kp = cmd.params.kp;
    if (cmd.params.has_ki)
      g_settings.line.ki = cmd.params.ki;
    if (cmd.params.has_kd)
      g_settings.line.kd = cmd.params.kd;
    g_settings.sanitize(SettingsGroup::LINE);
    if (cmd.params.has_stride)
      gaitCtrl.stepLength = constrain(cmd.params.stride, STRIDE_MIN, STRIDE_MAX);
    if (cmd.params.has_ground)
      gaitCtrl.setGroundDistance(cmd.params.ground);
    if (cmd.params.has_lift)
      gaitCtrl.setStepHeight(cmd.params.lift);
    if (cmd.params.has_cycle_ms)
      gaitCtrl.cycleMs = constrain(cmd.params.cycle_ms, (int)GAIT_CYCLE_MIN_MS,
                                   (int)GAIT_CYCLE_MAX_MS);
    break;

  case CmdType::TRIMS:
    memcpy(g_settings.servo_trim, cmd.trims.values, sizeof(g_settings.servo_trim));
    g_settings.sanitize(SettingsGroup::TRIMS);
    if (cmd.trims.save)
      g_settings.save(SettingsGroup::TRIMS);
    servos.write(currentTargets);
    break;

  case CmdType::RESET_TRIMS:
    memset(g_settings.servo_trim, 0, sizeof(g_settings.servo_trim));
    g_settings.save(SettingsGroup::TRIMS);
    servos.write(currentTargets);
    sendAllSettingsWs();
    break;

  case CmdType::GRAB:
  case CmdType::RELEASE:
    if (gaitCtrl.grabBusy())
      break;
    if (!gaitCtrl.robotAtRest()) { // Must stand still first
      currentMode = ControlMode::STOP;
      gaitCtrl.stop();
    } else if (cmd.type == CmdType::GRAB) {
      gaitCtrl.startGrab();
    } else {
      gaitCtrl.startRelease();
    }
    break;

  case CmdType::ABORT_GRAB:
    gaitCtrl.abortGrab();
    break;

  case CmdType::STOP:
    stopAll();
    break;

  case CmdType::READ_COLOR:
    flag_readColor = true;
    break;

  case CmdType::CALIBRATE_IMU:
    // The bias is only valid if measured standing still: stop any motion
    // (a running grab finishes first) and calibrate once at rest.
    if (!gaitCtrl.grabBusy())
      stopAll();
    g_imuCalPending = true;
    Serial.println(F("[IMU] Calibration requested; runs once the robot stands still."));
    break;

  case CmdType::APPLY_SETTINGS:
    applyAllSettings();
    break;

  case CmdType::CLIENT_LOST:
    if (currentMode == ControlMode::MANUAL && g_manualViaWs && !g_maneuver.isActive()) {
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
  // Wall distances valid only inside [min_dist, max_dist], else 0xFFFF
  const uint16_t dL = sensors.tof.wall_mm[TOF_LEFT];
  const uint16_t dR = sensors.tof.wall_mm[TOF_RIGHT];
  const bool leftHasWall = (dL != 0xFFFF);
  const bool rightHasWall = (dR != 0xFFFF);
  const WallSettings &w = g_settings.wall;
  float steer = 0.0f;

  if (!leftHasWall && !rightHasWall) {
    // Both walls absent: hold the heading from the moment they vanished
    if (!s_wallImuLocked) {
      s_wallTargetYaw = sensors.getYaw();
      s_wallImuLocked = true;
      resetWallPid(0);
      Serial.printf("[WALL] Both walls absent -> Locking IMU heading hold at "
                    "yaw = %.1f°\n", s_wallTargetYaw);
    }
    const float yawDiff = wrapDeg180(sensors.getYaw() - s_wallTargetYaw);
    steer = -WALL_IMU_KP * yawDiff;
    g_wallSource = 4; // IMU_HOLD
    g_wallErr = (int16_t)roundf(yawDiff * 10.0f); // 0.1 deg
  } else {
    s_wallImuLocked = false;
    s_wallTargetYaw = sensors.getYaw();

    if (mode == ControlMode::WALL_FOLLOW_AUTO && leftHasWall && rightHasWall) {
      // Corridor centering: err = dL - dR. Both sides come from the same read
      // cycle; a new sample on either side advances the PID once.
      const float err = (float)dL - (float)dR;
      const uint32_t sampleMs =
          max(sensors.tof.sample_ms[TOF_LEFT], sensors.tof.sample_ms[TOF_RIGHT]);
      steer = -wallPidStep(3, err, sampleMs, w.kp * 0.75f, w.ki, w.kd);
      g_wallSource = 3; // DUAL_TOF
      g_wallErr = (int16_t)roundf(err * 10.0f); // 0.1 mm
    } else {
      // Track one wall: the requested side, or in AUTO the only wall seen.
      // The target is half the wall size, i.e. the corridor centre line.
      // Steering sign: a too-far left wall needs a left (negative) steer.
      const bool useLeft = (mode == ControlMode::WALL_FOLLOW_LEFT) ||
                           (mode == ControlMode::WALL_FOLLOW_AUTO && leftHasWall);
      const uint8_t idx = useLeft ? TOF_LEFT : TOF_RIGHT;
      const float side = useLeft ? -1.0f : 1.0f;
      const uint16_t d = useLeft ? dL : dR;
      g_wallSource = useLeft ? 1 : 2; // LEFT_TOF / RIGHT_TOF
      if (d != 0xFFFF) {
        const float err = (float)d - w.wall_size_mm * 0.5f;
        steer = side * wallPidStep(g_wallSource, err, sensors.tof.sample_ms[idx],
                                   w.kp, w.ki, w.kd);
        g_wallErr = (int16_t)roundf(err * 10.0f); // 0.1 mm
      } else {
        // Requested wall not seen yet: drift towards it
        resetWallPid(0);
        steer = side * 0.2f;
        g_wallErr = 0;
      }
    }
  }

  gaitCtrl.steerTarget = constrain(steer, -w.max_steer, w.max_steer);
  gaitCtrl.strideTarget = 1.0f;
  gaitCtrl.turnTarget = 0.0f;
  gaitCtrl.liftTarget = 1.0f;
  gaitCtrl.stepLength = g_settings.gait.stride;
}

// -----------------------------------------------------------------------------
//  Subsystem Update Handlers (Single-Loop Cooperative Execution)
// -----------------------------------------------------------------------------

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
  snprintf(l3, sizeof(l3), "Yaw:%+6.1f B:%dmm", wrapDeg180(sensors.getYaw()), (int)gaitCtrl.bodyHeightTarget);

  // Line 4: Wall source/error, line error, or hint
  if (isWallMode(currentMode)) {
    static const char *const WALL_SRC[5] = {"D", "L", "R", "D", "IMU"};
    snprintf(l4, sizeof(l4), "W:%s E:%+.1f", WALL_SRC[g_wallSource % 5], (float)g_wallErr / 10.0f);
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

// Physical buttons (active LOW, 250 ms debounce). Returns true on a press.
static bool buttonPressed(uint8_t pin, bool &last, uint32_t &pressMs, uint32_t now) {
  const bool level = digitalRead(pin);
  const bool pressed = (last == HIGH && level == LOW && now - pressMs > 250);
  if (pressed)
    pressMs = now;
  last = level;
  return pressed;
}

// Button 0: start (walk forward) / stop. Button 1: cycle
// STOP/MANUAL -> LINE -> LINE 90 -> WALL AUTO -> STOP.
void updateButtons() {
  static bool last0 = HIGH, last1 = HIGH;
  static uint32_t press0 = 0, press1 = 0;
  const uint32_t now = millis();

  if (buttonPressed(PIN_BUTTON0, last0, press0, now)) {
    const bool start = (currentMode == ControlMode::STOP);
    Serial.println(start ? F("[BUTTON 0] Pressed -> START ROBOT (FWD)")
                         : F("[BUTTON 0] Pressed -> STOP ROBOT"));
    if (start)
      queueCmd(CmdType::ACTION, "fwd");
    else
      queueCmd(CmdType::STOP);
  }

  if (buttonPressed(PIN_BUTTON1, last1, press1, now)) {
    const char *next = nullptr;
    if (currentMode == ControlMode::STOP || currentMode == ControlMode::MANUAL)
      next = "follow_line";
    else if (currentMode == ControlMode::LINE_FOLLOW)
      next = "follow_line_90";
    else if (currentMode == ControlMode::LINE_FOLLOW_90)
      next = "follow_wall_auto";
    Serial.printf("[BUTTON 1] Pressed -> %s\n", next ? next : "STOP");
    if (next)
      queueCmd(CmdType::MODE, next);
    else
      queueCmd(CmdType::STOP);
  }
}

// 30 Hz: line tracker (I2C1), ToF array (I2C0), on-demand color read
void updateSensors() {
  sensors.updateLine();
  sensors.updateToF();
  if (flag_readColor) {
    flag_readColor = false;
    sensors.readColor();
    for (int s = 0; s < 2; s++) {
      const ColorReading &c = sensors.color[s];
      Serial.printf("[COLOR] S%d: %u (R:%u G:%u B:%u | dark:%u)\n", s + 1, c.color_id,
                    c.rgb[0], c.rgb[1], c.rgb[2], c.dark);
    }
  }
}

// 50 Hz: queued commands, failsafe, autonomous control, gait & servos
void updateServos() {
  // A. Process queued commands from REST / WebSocket / buttons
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
  } else if (currentMode == ControlMode::LINE_FOLLOW ||
             currentMode == ControlMode::LINE_FOLLOW_90) {
    executeLineFollow(currentMode == ControlMode::LINE_FOLLOW_90);
  } else if (isWallMode(currentMode)) {
    executeWallFollow(currentMode);
  } else if (currentMode == ControlMode::STOP && !gaitCtrl.grabBusy()) {
    gaitCtrl.stop();
  }

  // C. Update kinematics & drive hardware servos
  gaitCtrl.update(CONTROL_LOOP_MS, currentTargets);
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

// 10 Hz telemetry: binary packet over UDP (broadcast or registered client)
// and to all WebSocket clients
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
    if (!g_hasSpecificUdpTarget || ip != g_targetUdpIp || port != g_targetUdpPort) {
      g_targetUdpIp = ip;
      g_targetUdpPort = port;
      g_hasSpecificUdpTarget = true;
      Serial.printf("[UDP] Telemetry client registered: %s:%u\n", ip.toString().c_str(), port);
    }
  }

  // B. Build the binary packet
  BinaryTelemetryPacket pkt{};
  pkt.magic = 0xAA;
  pkt.type = 0x01;
  for (int i = 0; i < 8; i++) {
    pkt.angles[i] = (int16_t)roundf(servos.lastDeg(i) * 10.0f);
  }
  pkt.grabDeg = (int16_t)roundf(servos.lastDeg(CH_GRAB) * 10.0f);
  pkt.grabState = (uint8_t)gaitCtrl.grabState;
  pkt.irMask = sensors.line.raw_mask;
  pkt.line_err = sensors.line.error_mm * 10;
  pkt.junction = (uint8_t)sensors.line.junction;
  for (int i = 0; i < 3; i++) {
    pkt.tofRawMm[i] = sensors.tof.raw_mm[i];
    pkt.tofLpfMm[i] = sensors.tof.lpf_mm[i];
    pkt.colorRgb[i] = sensors.color[0].rgb[i];
    pkt.color2Rgb[i] = sensors.color[1].rgb[i];
  }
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
  pkt.colorId = sensors.color[0].color_id;
  pkt.color2Id = sensors.color[1].color_id;
  pkt.ctrlMode = (uint8_t)currentMode;
  if (isWallMode(currentMode) && g_wallSource != 0) {
    pkt.wallSource = g_wallSource;
    pkt.wallErr = g_wallErr;
  }

  // C. Send over UDP (registered unicast client, else broadcast)
  IPAddress destIp = g_hasSpecificUdpTarget ? g_targetUdpIp
                     : (WiFi.status() == WL_CONNECTED ? WiFi.broadcastIP()
                                                      : IPAddress(192, 168, 4, 255));
  udpTelemetry.beginPacket(destIp, g_targetUdpPort);
  udpTelemetry.write((const uint8_t *)&pkt, sizeof(pkt));
  udpTelemetry.endPacket();

  // D. Also push to connected WebSocket clients
  if (ws.count() > 0 && xSemaphoreTake(g_wsMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
    for (const auto &client : ws.getClients()) {
      if (client && client->status() == WS_CONNECTED && client->canSend()) {
        client->binary((uint8_t *)&pkt, sizeof(pkt));
      }
    }
    xSemaphoreGive(g_wsMutex);
  }
}

// -----------------------------------------------------------------------------
//  WebSocket Command Handler (AsyncTCP task: only queue work for the main loop)
// -----------------------------------------------------------------------------
// Commands that map 1:1 to a queued CmdType without payload
static const struct {
  const char *name;
  CmdType type;
} SIMPLE_WS_CMDS[] = {
    {"grab", CmdType::GRAB},
    {"release", CmdType::RELEASE},
    {"abort_grab", CmdType::ABORT_GRAB},
    {"stop", CmdType::STOP},
    {"read_color", CmdType::READ_COLOR},
    {"calibrate_imu", CmdType::CALIBRATE_IMU},
    {"reset_trims", CmdType::RESET_TRIMS},
};

void handleWebSocketMessage(void *arg, uint8_t *data, size_t len) {
  AwsFrameInfo *info = (AwsFrameInfo *)arg;
  if (!info->final || info->index != 0 || info->len != len || info->opcode != WS_TEXT)
    return;
  JsonDocument doc;
  if (deserializeJson(doc, (const char *)data, len))
    return;

  // Any valid message (including "hb") keeps manual drive alive
  g_lastWsRxMs = millis();
  const char *cmd = doc["cmd"] | "";

  if (strcmp(cmd, "hb") == 0) // Heartbeat only (sent while a move is held)
    return;
  if (strcmp(cmd, "action") == 0 || strcmp(cmd, "uturn") == 0) {
    queueCmd(CmdType::ACTION, cmd[0] == 'u' ? "uturn" : (doc["action"] | "stop"), true);
    return;
  }
  if (strcmp(cmd, "mode") == 0) {
    queueCmd(CmdType::MODE, doc["mode"] | "", true);
    return;
  }
  if (strcmp(cmd, "get_settings") == 0 || strcmp(cmd, "get_trims") == 0) {
    sendAllSettingsWs();
    return;
  }
  if (strcmp(cmd, "trims") == 0) {
    JsonArrayConst arr = doc["trims"];
    if (!arr.isNull())
      queueTrims(arr, doc["save"] | false);
    return;
  }
  if (strcmp(cmd, "params") == 0) {
    RobotCommand rcmd{};
    rcmd.type = CmdType::PARAMS;
    auto opt = [&doc](const char *key, float &dst, bool &has) {
      if (doc[key].isNull())
        return;
      dst = doc[key].as<float>();
      has = true;
    };
    opt("kp", rcmd.params.kp, rcmd.params.has_kp);
    opt("ki", rcmd.params.ki, rcmd.params.has_ki);
    opt("kd", rcmd.params.kd, rcmd.params.has_kd);
    opt("stride", rcmd.params.stride, rcmd.params.has_stride);
    opt("ground", rcmd.params.ground, rcmd.params.has_ground);
    opt("lift", rcmd.params.lift, rcmd.params.has_lift);
    if (!doc["cycle_ms"].isNull()) {
      rcmd.params.cycle_ms = doc["cycle_ms"].as<int>();
      rcmd.params.has_cycle_ms = true;
    }
    xQueueSend(g_cmdQueue, &rcmd, 0);
    return;
  }
  for (const auto &c : SIMPLE_WS_CMDS) {
    if (strcmp(cmd, c.name) == 0) {
      queueCmd(c.type, nullptr, true);
      return;
    }
  }
  for (const SettingsEndpoint &e : SETTINGS_ENDPOINTS) {
    if (strcmp(cmd, e.wsCmd) == 0) {
      applySettingsEdit(e, doc.as<JsonVariantConst>(), doc["save"] | false);
      return;
    }
  }
  for (const auto &op : SETTINGS_OPS) {
    if (strcmp(cmd, op.wsCmd) == 0) {
      runSettingsOp(op.op);
      return;
    }
  }
}

void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    Serial.printf("[WS] Client #%u connected from %s (Heap: %u)\n",
                  client->id(), client->remoteIP().toString().c_str(),
                  ESP.getFreeHeap());
    sendAllSettingsWs(client);
  } else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("[WS] Client #%u disconnected\n", client->id());
    queueCmd(CmdType::CLIENT_LOST);
  } else if (type == WS_EVT_DATA) {
    handleWebSocketMessage(arg, data, len);
  }
}

// -----------------------------------------------------------------------------
//  HTTP / REST API Setup
// -----------------------------------------------------------------------------
// {"status":"ok"} plus an optional string field
static void replyOk(AsyncWebServerRequest *request, const char *key = nullptr,
                    const String &value = String()) {
  String body = "{\"status\":\"ok\"";
  if (key)
    body += String(",\"") + key + "\":\"" + value + "\"";
  request->send(200, "application/json", body + "}");
}

static void replyError(AsyncWebServerRequest *request, int code, const char *message) {
  request->send(code, "application/json",
                String("{\"status\":\"error\",\"message\":\"") + message + "\"}");
}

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
      replyError(request, 413, "Body too large");
    return false;
  }
  if (index == 0)
    request->_tempObject = malloc(total);
  if (request->_tempObject == nullptr) {
    if (last)
      replyError(request, 500, "Out of memory");
    return false;
  }
  if (index < total)
    memcpy((uint8_t *)request->_tempObject + index, data, min(len, total - index));
  if (!last)
    return false;
  body = (const uint8_t *)request->_tempObject;
  bodyLen = total;
  return true;
}

using JsonPostHandler = std::function<void(AsyncWebServerRequest *, JsonDocument &)>;

// Registers a JSON POST endpoint: assembles the body, answers 400 for an
// empty body or invalid JSON, otherwise calls handler with the parsed doc.
static void onJsonPost(const String &uri, JsonPostHandler handler) {
  server.on(
      uri.c_str(), HTTP_POST,
      [](AsyncWebServerRequest *request) {
        // The body callback never runs for an empty body, so answer here
        if (request->contentLength() == 0)
          replyError(request, 400, "Empty body");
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
          replyError(request, 400, "Invalid JSON");
          return;
        }
        handler(request, doc);
      });
}

void setupRestApi() {
  // NOTE: a route also matches every URL below it ("/api/settings" catches
  // "/api/settings/gait"), and the first registered match wins: register
  // the specific /api/settings/... routes before /api/settings itself.

  // POST /api/settings/<gait|line|wall|tof|gripper>: flat object of that
  // group's fields; saved unless "save":false
  for (const SettingsEndpoint &e : SETTINGS_ENDPOINTS) {
    const char *name = SETTINGS_JSON_NAME[(int)e.group];
    onJsonPost(String("/api/settings/") + name,
               [e, name](AsyncWebServerRequest *request, JsonDocument &doc) {
                 applySettingsEdit(e, doc.as<JsonVariantConst>(), doc["save"] | true);
                 replyOk(request, "message", String(name) + " settings saved");
               });
  }

  // POST /api/settings/trims {"trims":[...8], "save":bool}
  onJsonPost("/api/settings/trims", [](AsyncWebServerRequest *request, JsonDocument &doc) {
    JsonArrayConst arr = doc["trims"];
    if (arr.isNull()) {
      replyError(request, 400, "Invalid trims array");
      return;
    }
    queueTrims(arr, doc["save"] | true);
    sendAllSettingsWs();
    replyOk(request, "message", "Trims updated and saved");
  });

  // POST /api/settings/<save|reload|reset>
  for (const auto &op : SETTINGS_OPS) {
    server.on(op.path, HTTP_POST, [&op](AsyncWebServerRequest *request) {
      runSettingsOp(op.op);
      replyOk(request, "message", op.message);
    });
  }

  // GET /api/settings, POST /api/settings (groups as nested objects plus a
  // "trims" array; saved unless "save":false)
  server.on("/api/settings", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "application/json", serializeSettingsJson());
  });
  onJsonPost("/api/settings", [](AsyncWebServerRequest *request, JsonDocument &doc) {
    for (const SettingsEndpoint &e : SETTINGS_ENDPOINTS) {
      JsonVariantConst obj = doc[SETTINGS_JSON_NAME[(int)e.group]];
      if (obj.is<JsonObjectConst>())
        g_settings.fromJson(e.group, obj);
    }
    JsonArrayConst trims = doc["trims"];
    for (size_t i = 0; i < 8 && i < trims.size(); i++) {
      g_settings.servo_trim[i] = trims[i].as<float>();
    }
    g_settings.sanitize(SettingsGroup::TRIMS);
    if (doc["save"] | true)
      g_settings.saveAll();
    queueCmd(CmdType::APPLY_SETTINGS);
    sendAllSettingsWs();
    replyOk(request, "message", "Settings updated successfully");
  });

  // GET /api/sensors - Real-time JSON snapshot
  server.on("/api/sensors", HTTP_GET, [](AsyncWebServerRequest *request) {
    JsonDocument doc;
    doc["status"] = "ok";
    JsonObject line = doc["line"].to<JsonObject>();
    line["mask"] = sensors.line.raw_mask;
    line["error_mm"] = sensors.line.error_mm;
    line["junction"] = junctionToString(sensors.line.junction);
    line["on_line"] = sensors.line.on_line;

    static const char *const TOF_NAMES[3] = {"front", "left", "right"};
    JsonObject tof = doc["tof"].to<JsonObject>();
    for (int i = 0; i < 3; i++) {
      const String n = TOF_NAMES[i];
      tof[n + "_lpf"] = sensors.tof.lpf_mm[i];
      tof[n + "_raw"] = sensors.tof.raw_mm[i];
      if (i != TOF_FRONT)
        tof[n + "_wall"] = sensors.tof.wall_mm[i];
    }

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

    // color.s1 / color.s2 per sensor; flat id/r/g/b repeat sensor 1 (legacy)
    JsonObject color = doc["color"].to<JsonObject>();
    for (int s = 0; s < 2; s++) {
      const ColorReading &c = sensors.color[s];
      JsonObject o = color[s == 0 ? "s1" : "s2"].to<JsonObject>();
      o["id"] = c.color_id;
      o["r"] = c.rgb[0];
      o["g"] = c.rgb[1];
      o["b"] = c.rgb[2];
      o["dark"] = c.dark;
    }
    color["id"] = sensors.color[0].color_id;
    color["r"] = sensors.color[0].rgb[0];
    color["g"] = sensors.color[0].rgb[1];
    color["b"] = sensors.color[0].rgb[2];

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

  // POST /api/imu/calibrate - queued to the main loop (never touch I2C from
  // the AsyncTCP task); the robot stops and calibrates once standing still
  server.on("/api/imu/calibrate", HTTP_POST, [](AsyncWebServerRequest *request) {
    queueCmd(CmdType::CALIBRATE_IMU);
    request->send(202, "application/json",
                  "{\"status\":\"queued\",\"message\":\"IMU calibration runs once "
                  "the robot stands still\"}");
  });

  // Body-less command routes: /api/stop and the autonomous turns
  static const struct {
    const char *path;
    CmdType type;
    const char *action;
    const char *key;
    const char *value;
  } FIXED_ROUTES[] = {
      {"/api/stop", CmdType::STOP, nullptr, "mode", "STOP"},
      {"/api/turn/left", CmdType::ACTION, "turn_left", "turn", "TURN_LEFT_90"},
      {"/api/turn/right", CmdType::ACTION, "turn_right", "turn", "TURN_RIGHT_90"},
      {"/api/turn/left_line", CmdType::ACTION, "turn_left_line", "turn", "TURN_LEFT_LINE"},
      {"/api/turn/right_line", CmdType::ACTION, "turn_right_line", "turn", "TURN_RIGHT_LINE"},
      {"/api/turn/uturn", CmdType::ACTION, "uturn", "turn", "UTURN_180"},
      {"/api/turn/uturn_line", CmdType::ACTION, "uturn_line", "turn", "UTURN_LINE"},
  };
  for (const auto &r : FIXED_ROUTES) {
    server.on(r.path, HTTP_POST, [&r](AsyncWebServerRequest *request) {
      queueCmd(r.type, r.action);
      replyOk(request, r.key, r.value);
    });
  }

  // POST /api/action {"action": ...} and /api/mode {"mode": ...}
  onJsonPost("/api/action", [](AsyncWebServerRequest *request, JsonDocument &doc) {
    queueCmd(CmdType::ACTION, doc["action"] | "stop");
    replyOk(request);
  });
  onJsonPost("/api/mode", [](AsyncWebServerRequest *request, JsonDocument &doc) {
    queueCmd(CmdType::MODE, doc["mode"] | "stop");
    replyOk(request);
  });

  // POST /api/line_follow {"enable_90": bool}
  onJsonPost("/api/line_follow", [](AsyncWebServerRequest *request, JsonDocument &doc) {
    const bool enable90 = doc["enable_90"] | false;
    queueCmd(CmdType::MODE, enable90 ? "follow_line_90" : "follow_line");
    replyOk(request, "mode", enable90 ? "LINE_FOLLOW_90" : "LINE_FOLLOW");
  });

  // POST /api/wall_follow {"mode": "auto" | "left" | "right"}
  onJsonPost("/api/wall_follow", [](AsyncWebServerRequest *request, JsonDocument &doc) {
    const char *m = doc["mode"] | "auto";
    const char *mode = (strcmp(m, "left") == 0)    ? "follow_wall_left"
                       : (strcmp(m, "right") == 0) ? "follow_wall_right"
                                                   : "follow_wall_auto";
    queueCmd(CmdType::MODE, mode);
    replyOk(request, "mode", mode);
  });

  // POST /api/gripper {"cmd": "grab" | "release" | "abort"}
  onJsonPost("/api/gripper", [](AsyncWebServerRequest *request, JsonDocument &doc) {
    static const struct {
      const char *name;
      CmdType type;
    } GRIP_CMDS[] = {{"grab", CmdType::GRAB}, {"release", CmdType::RELEASE},
                     {"abort", CmdType::ABORT_GRAB}};
    const char *c = doc["cmd"] | "";
    for (const auto &g : GRIP_CMDS) {
      if (strcmp(c, g.name) == 0) {
        queueCmd(g.type);
        replyOk(request);
        return;
      }
    }
    replyError(request, 400, "Unknown cmd");
  });

  // POST /api/udp/target {"ip": "...", "port": n}: unicast target, or an
  // invalid/missing ip to go back to broadcast
  onJsonPost("/api/udp/target", [](AsyncWebServerRequest *request, JsonDocument &doc) {
    IPAddress ip;
    g_hasSpecificUdpTarget = ip.fromString(doc["ip"] | "");
    if (g_hasSpecificUdpTarget) {
      g_targetUdpIp = ip;
      g_targetUdpPort = doc["port"] | TELEMETRY_UDP_PORT;
      Serial.printf("[UDP] Unicast target registered: %s:%u\n", ip.toString().c_str(),
                    g_targetUdpPort);
    }
    replyOk(request, "message", g_hasSpecificUdpTarget ? "UDP target set" : "Reverted to broadcast UDP");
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

  // Startup buzzer: two short beeps on GPIO 38
  pinMode(BUZZER_PIN, OUTPUT);
  for (int i = 0; i < 2; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(70);
    digitalWrite(BUZZER_PIN, LOW);
    delay(40);
  }

  // 0. FreeRTOS primitives
  g_wsMutex = xSemaphoreCreateMutex();
  g_cmdQueue = xQueueCreate(16, sizeof(RobotCommand));

  // 1. Load NVS settings and apply them to the gait controller
  Serial.println("[INIT] Loading NVS Settings from Flash...");
  g_settings.loadAll();
  gaitCtrl.initFromSettings();
  applyAllSettings();

  // 2. Servos to the neutral pose (uses the trims loaded above)
  Serial.println("[INIT] Initializing Direct ESP32-S3 Hardware PWM Servos "
                 "(LEDC & MCPWM)...");
  servos.begin();
  delay(400);

  // Physical Buttons (GPIO 39 & GPIO 40)
  pinMode(PIN_BUTTON0, INPUT_PULLUP);
  pinMode(PIN_BUTTON1, INPUT_PULLUP);

  // 3. Sensors (Dual I2C, 3x ToF, BMI160, Color, Indicator LED) and OLED
  Serial.println("[INIT] Initializing sensors (Dual I2C + GPIO)...");
  sensors.begin();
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

  // Stand up from HIGHT_LOW to the configured body height
  const int startH = (int)HIGHT_LOW;
  const int endH = (int)gaitCtrl.bodyHeightTarget;
  const int stepDir = (endH >= startH) ? 1 : -1;
  for (int h = startH; h != endH + stepDir; h += stepDir) {
    gaitCtrl.bodyHeightNow = (float)h;
    gaitCtrl.standPose(currentTargets);
    servos.write(currentTargets);
    delay(20);
  }
  gaitCtrl.bodyHeightNow = gaitCtrl.bodyHeightTarget;
  delay(300);

  // 4. Wi-Fi: join the configured network, else start an access point
  Serial.printf("[WIFI] Connecting to %s...\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  for (int attempts = 0; WiFi.status() != WL_CONNECTED && attempts < 15; attempts++) {
    delay(300);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WIFI] Connected! IP: %s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("\n[WIFI] Connection failed. Starting AP: Zeven_ESP32_Robot");
    WiFi.mode(WIFI_AP);
    WiFi.softAP("Zeven_ESP32_Robot", "12345678");
    Serial.printf("[WIFI] AP IP: %s\n", WiFi.softAPIP().toString().c_str());
  }

  // 5. UDP telemetry socket
  udpTelemetry.begin(TELEMETRY_UDP_PORT);
  Serial.printf("[UDP] Telemetry stream initialized on port %u\n", TELEMETRY_UDP_PORT);

  // 6. Async web server: UI, WebSocket and REST API
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    AsyncWebServerResponse *response = request->beginResponse_P(
        200, "text/html", INDEX_HTML_GZ, INDEX_HTML_GZ_LEN);
    response->addHeader("Content-Encoding", "gzip");
    response->addHeader("Cache-Control", "no-cache"); // Always fetch the UI from the current firmware
    request->send(response);
  });
  setupRestApi();
  server.begin();
  Serial.println("[HTTP] Web server & REST API started on port 80.");

  // Start standing still in the ready pose, then calibrate the IMU
  currentMode = ControlMode::STOP;
  gaitCtrl.setGait(GAIT_TROT);
  gaitCtrl.stop();
  Serial.println("[ROBOT] Ready. Standing still, waiting for commands.");
  gaitCtrl.printStatus();
  Serial.println("[IMU] Robot standing stable. Calibrating IMU zero-rate bias "
                 "& reference attitude (500 cycles)...");
  sensors.calibrateIMU(500);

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
    sensors.updateIMU();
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