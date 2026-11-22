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
#include "task1_routes.h"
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
  WALL_FOLLOW_RIGHT = 6,
  TASK1 = 7, // Task 1 grid navigation (Task1Controller)
  TASK2 = 8, // Task 2 wall / opening / line (Task2Controller)
  TASK3 = 9  // Task 3 colour stations / ball place (Task3Controller)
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
  CLIENT_LOST, // A WebSocket client disconnected
  TASK1,       // text: start_north / start_west / ball (simulated) / stop
  TASK2,       // text: start / stop
  TASK3        // text: start / stop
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

// Ball colour (0 red, 1 green, 2 blue; -1 = not read yet), read with colour
// sensor 2 at the start of the grab, while still standing. Task 3 uses it to
// pick the sorting station.
int8_t g_ballColor = -1;
static const char *const BALL_COLOR_NAME[3] = {"RED", "GREEN", "BLUE"};

// Colour detector: colour sensor 2's LED shows the ball colour while a ball is
// held. readColor() switches the LEDs of the sensor(s) it read off, so call this after one.
static const CRGB BALL_RGB[3] = {CRGB(255, 0, 0), CRGB(0, 255, 0), CRGB(0, 0, 255)};
static void showBallColorLed(bool held) {
  if (held && g_ballColor >= 0)
    sensors.setColorLed(1, BALL_RGB[g_ballColor]);
}

// Indicator LED when nothing else is using it: the ball colour while a ball is
// held (from the grab's colour reading), else off
static CRGB indicatorIdleColor() {
  return (gaitCtrl.ballHeld && g_ballColor >= 0) ? BALL_RGB[g_ballColor] : CRGB(CRGB::Black);
}

static void rememberBallColor(const char *where) {
  sensors.readColor(1); // Colour sensor 2 only; blocks ~0.9 s, the robot stands still
  const ColorReading &c = sensors.color[1]; // Colour sensor 2 (LDR GPIO 10 / LED GPIO 3)
  g_ballColor = (int8_t)(c.color_id % 3);
  showBallColorLed(true);
  sensors.setIndicator(BALL_RGB[g_ballColor]); // Indicator shows the ball colour too
  Serial.printf("[BALL] %s: colour sensor 2 reads %s (R%u G%u B%u) -> remembered\n", where,
                BALL_COLOR_NAME[g_ballColor], c.rgb[0], c.rgb[1], c.rgb[2]);
}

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
void updateLinePid();
void executeWallFollow(ControlMode mode);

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
  // a new home angle is swept to now if no sequence is running and no ball is
  // held (a held ball stays locked at the grab angle).
  gaitCtrl.grabAngle = g_settings.gripper.grab_angle;
  gaitCtrl.releaseAngle = g_settings.gripper.release_angle;
  if (!gaitCtrl.grabBusy()) {
    gaitCtrl.grabServoTarget = gaitCtrl.ballHeld ? gaitCtrl.grabAngle : g_settings.gripper.home_angle;
    gaitCtrl.sweepDps = GRAB_SWEEP_DPS;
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
    {SettingsGroup::TASK, "set_task", false}, // Read live by the task controllers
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

// Send a text frame to one client, or to every connected client
static void wsSendText(const String &out, AsyncWebSocketClient *client = nullptr) {
  if (!client && ws.count() == 0)
    return;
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

void sendAllSettingsWs(AsyncWebSocketClient *client = nullptr) {
  wsSendText(serializeSettingsJson(), client);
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
  UTURN_LINE,      // Rotate 120° from IMU -> lock line with center sensors
  TURN_LEFT_LINE_NOFWD // Turn left 60° on the spot -> lock line (no forward walk)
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
    {"Turn Left Line (no fwd)", IMU_TURN_LINE_PRE_DEG, -1.0f, false, true},
};
static_assert(sizeof(MANEUVERS) / sizeof(MANEUVERS[0]) ==
                  (size_t)ManeuverType::TURN_LEFT_LINE_NOFWD + 1,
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
    if (gaitCtrl.robotAtRest()) // Gait can only change while standing (else it just warns)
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
//  Task 1: Grid Navigation
// -----------------------------------------------------------------------------
// START -> walk straight to the first line -> turn onto it (left facing N,
// right facing W) -> drive the search route node by node (junction = node).
// When the front ToF sees the ball holder on a leg: stop, grab the ball (or,
// with TASK1_GRAB_BALL false, blink the indicator red), back off
// g_settings.task.t1_reverse_cm (Tasks tab), U-turn on the line and follow it back to the
// previous node, then take that state's recovery route to node 8 (never
// entering the holder's node). From node 8 (facing N or W) walk into the
// centre of the square north-west of it. Grid model + routes: task1_routes.h.
enum class Task1State : uint8_t {
  IDLE = 0,
  SEEK_LINE,      // Walk straight (IMU heading hold) until the line sensor sees a line
  TURN_ONTO_LINE, // Line turn onto the first line
  FOLLOW,         // Line follow to the next route node (junction = node reached)
  NODE_TURN,      // Line turn at a node towards the next one
  BALL_SIGNAL,    // Ball holder ahead: stop and blink the indicator red
  BALL_STOP,      // Ball holder ahead: stop and wait to stand still (grab enabled)
  BALL_GRAB,      // Grab sequence running
  BALL_REVERSE,   // Walk back g_settings.task.t1_reverse_cm
  BALL_UTURN,     // Line U-turn
  BALL_RETURN,    // Line follow back to the previous node
  SQUARE_LEG1,    // Node 8: follow the line half a square
  SQUARE_TURN,    // 90° IMU turn towards the square
  SQUARE_LEG2,    // Walk (IMU heading hold) into the square centre
  DONE,
  FAILED
};
static const char *const TASK1_STATE_NAMES[] = {
    "IDLE",        "SEEK_LINE",   "TURN_ONTO_LINE", "FOLLOW",      "NODE_TURN", "BALL_SIGNAL",
    "BALL_STOP",   "BALL_GRAB",   "BALL_REVERSE",   "BALL_UTURN",  "BALL_RETURN",
    "SQUARE_LEG1", "SQUARE_TURN", "SQUARE_LEG2",    "DONE",        "FAILED"};
static_assert(sizeof(TASK1_STATE_NAMES) / sizeof(TASK1_STATE_NAMES[0]) ==
                  (size_t)Task1State::FAILED + 1,
              "TASK1_STATE_NAMES must match Task1State");

static bool isJunction(JunctionType j) {
  return j == JunctionType::T_JUNCTION || j == JunctionType::LEFT_TURN ||
         j == JunctionType::RIGHT_TURN;
}

// ---- Helpers shared by the task controllers --------------------------------

// True once `cond` has held on `need` consecutive new sensor samples
// (sampleMs = that sensor's sample timestamp; repeats are not counted)
static bool debounced(bool cond, uint32_t sampleMs, uint32_t &lastMs, uint8_t &count,
                      uint8_t need) {
  if (sampleMs != lastMs) {
    lastMs = sampleMs;
    count = cond ? (uint8_t)min(count + 1, 255) : 0;
  }
  return count >= need;
}

// Front ToF (offset-corrected, filtered) in mm, or -1 if out of range / no sensor
static int frontToFMm() {
  const uint16_t d = sensors.tof.lpf_mm[TOF_FRONT];
  return (sensors.tof.ok[TOF_FRONT] && d != 0xFFFF) ? (int)d : -1;
}
static bool frontToFWithin(uint16_t limitMm) {
  const int d = frontToFMm();
  return d >= 0 && d <= (int)limitMm;
}

// Walking off the line: IMU heading hold (wall follower gain). Walking
// backward the steer turns the robot the other way, so the sign flips.
static void holdImuHeading(float holdYaw, float stride) {
  const float maxSteer = g_settings.line.max_steer;
  const float corr = -WALL_IMU_KP * wrapDeg180(sensors.getYaw() - holdYaw);
  gaitCtrl.steerTarget = constrain(stride >= 0.0f ? corr : -corr, -maxSteer, maxSteer);
  gaitCtrl.strideTarget = stride;
  gaitCtrl.turnTarget = 0.0f;
  gaitCtrl.liftTarget = 1.0f;
}

// Distance the gait still covers after a stop (half a ramp at full stride),
// so distance-based stops land on the target instead of overshooting it
static float gaitRampOutMm() {
  return 0.5f * gaitCtrl.stepLength * (float)RAMP_MS / (float)gaitCtrl.cycleMs;
}

// Task event: serial "[TAG] msg", a WebSocket {"type":"<wsLogType>"} line for
// the UI's event log, and the text kept as the status's "last event"
static void taskEventV(const char *tag, const char *wsLogType, const char *state, char *buf,
                       size_t len, const char *fmt, va_list ap) {
  vsnprintf(buf, len, fmt, ap);
  Serial.printf("[%s] %s\n", tag, buf);
  if (ws.count() == 0)
    return;
  JsonDocument doc;
  doc["type"] = wsLogType;
  doc["t"] = millis();
  doc["state"] = state;
  doc["msg"] = buf;
  String out;
  serializeJson(doc, out);
  wsSendText(out);
}

// Line PID on clean samples. While a junction (or the line just crossed) is
// under the array the centroid is skewed, so the steer is held instead.
static void trackLineHoldingJunctions() {
  if (isJunction(sensors.line.junction)) {
    pid.last_sample_ms = sensors.line.timestamp_ms;
    pid.have_prev = false;
  } else {
    updateLinePid();
  }
  gaitCtrl.strideTarget = sensors.line.on_line ? 1.0f : 0.5f;
  gaitCtrl.turnTarget = 0.0f;
  gaitCtrl.liftTarget = 1.0f;
}

static void startTask2AfterTask1(); // Task 1 -> Task 2 hand-over (TASK1_CHAIN_TASK2)

struct Task1Controller {
  Task1State state = Task1State::IDLE;
  uint32_t stateStartMs = 0;
  Heading facing = HEAD_N;  // Start orientation (button / UI)
  Heading heading = HEAD_N; // Current heading on the grid
  int8_t node = -1;         // Last node reached (-1 = none yet)
  Task1Route route = {0, {}};
  uint8_t routeIdx = 0;     // route.nodes[routeIdx] = node being driven to
  bool recovering = false;  // Driving a recovery route (ball already handled)
  bool thenTask2 = false;   // Full run: start Task 2 when this run is done
  bool ballHandled = false; // Ball grabbed (or signalled) on this run
  int8_t ballNode = -1;     // Node with the ball holder, once seen
  int8_t ballFromNode = -1; // Node the robot came from when it saw the holder
  int8_t squareTurn = 0;    // -1 left / +1 right at the end of SQUARE_LEG1
  float blankMm = 0.0f;     // Junctions are ignored until this far into the leg
  float holdYaw = 0.0f;     // Heading hold target while walking off the line
  float reverseMm = 0.0f;   // Back-off distance for this run (from the Tasks tab)
  bool ledOn = false;       // Red blink phase (BALL_SIGNAL)
  bool ballColorRead = false; // Placeholder grab: colour read on this ball
  char lastEvent[112] = "Idle";
  volatile bool statusDirty = true; // Push the status to the UI now (any task)
  uint32_t lastStatusMs = 0;

  // Debouncers, advanced once per new sensor sample (line / front ToF ~30 Hz)
  uint8_t juncCount = 0, lineCount = 0, ballCount = 0;
  uint32_t juncSampleMs = 0, lineSampleMs = 0, ballSampleMs = 0;

  bool active() const {
    return state != Task1State::IDLE && state != Task1State::DONE &&
           state != Task1State::FAILED;
  }
  const char *stateName() const { return TASK1_STATE_NAMES[(int)state]; }

  // Node the robot is heading for (-1 = none)
  int8_t targetNode() const {
    switch (state) {
    case Task1State::SEEK_LINE:
    case Task1State::TURN_ONTO_LINE:
    case Task1State::FOLLOW:
    case Task1State::NODE_TURN:
      return routeIdx < route.len ? route.nodes[routeIdx] : -1;
    case Task1State::BALL_REVERSE:
    case Task1State::BALL_UTURN:
    case Task1State::BALL_RETURN:
      return ballFromNode;
    default:
      return -1;
    }
  }

  void start(Heading f, bool fullRun = false) {
    if (gaitCtrl.grabBusy()) {
      log("Start refused: grab/release sequence running");
      return;
    }
    thenTask2 = fullRun || TASK1_CHAIN_TASK2;
    facing = heading = f;
    node = -1;
    route = (f == HEAD_N) ? ROUTE_START_NORTH : ROUTE_START_WEST;
    routeIdx = 0;
    recovering = ballHandled = false;
    ballNode = ballFromNode = -1;
    currentMode = ControlMode::TASK1;
    if (gaitCtrl.robotAtRest())
      gaitCtrl.setGait(GAIT_TROT);
    holdYaw = sensors.getYaw();
    lineCount = 0;
    lineSampleMs = sensors.line.timestamp_ms;
    gaitCtrl.walkForward();
    enter(Task1State::SEEK_LINE);
    log("Start facing %s%s: walking straight to the first line", f == HEAD_N ? "NORTH" : "WEST",
        thenTask2 ? " (full run: Task 2 follows)" : "");
  }

  // Stopped from outside (stop button, another mode/command). The caller owns the legs.
  void abort(const char *why) {
    if (!active())
      return;
    enter(Task1State::IDLE);
    log("Stopped (%s)", why);
  }

  // Test hook: act as if the front ToF had just seen the ball holder
  void simulateBall() {
    if (state == Task1State::FOLLOW && !ballHandled && !recovering && routeIdx > 0)
      onBall(true);
    else
      log("Simulated ball ignored: only on a search leg after node 0 (state %s)", stateName());
  }

  void update() {
    const uint32_t elapsed = millis() - stateStartMs;
    switch (state) {
    case Task1State::SEEK_LINE:
      holdImuHeading(holdYaw, 1.0f);
      if (lineSeen()) {
        const int8_t turn = (facing == HEAD_N) ? -1 : +1; // N: turn left, W: turn right
        heading = turnedHeading(heading, turn);
        enter(Task1State::TURN_ONTO_LINE);
        log("Line found -> turning %s onto it (now facing %s), on to node %d",
            turn < 0 ? "left" : "right", HEADING_NAME[heading], route.nodes[0]);
        g_maneuver.start(turn < 0 ? ManeuverType::TURN_LEFT_LINE : ManeuverType::TURN_RIGHT_LINE,
                         ControlMode::TASK1);
      } else if (elapsed > TASK1_SEEK_LINE_TIMEOUT_MS) {
        fail("no line found within %lu s", (unsigned long)(TASK1_SEEK_LINE_TIMEOUT_MS / 1000));
      }
      break;

    case Task1State::TURN_ONTO_LINE:
      if (!g_maneuver.isActive())
        startFollow(Task1State::FOLLOW, 0.0f); // No crossing line near: detect node 0 at once
      break;

    case Task1State::NODE_TURN:
      if (!g_maneuver.isActive())
        startFollow(Task1State::FOLLOW, TASK1_NODE_BLANK_MM);
      break;

    case Task1State::FOLLOW:
    case Task1State::BALL_RETURN: {
      trackLine();
      const bool junction = junctionConfirmed() && gaitCtrl.getDistanceWalked() >= blankMm;
      if (state == Task1State::FOLLOW) {
        // The holder is never at node 0, so look for it from the second leg on
        if (!ballHandled && !recovering && routeIdx > 0 && ballAhead()) {
          onBall(false);
          break;
        }
        if (junction) {
          arrive(route.nodes[routeIdx]);
          break;
        }
      } else if (junction) {
        backAtNode();
        break;
      }
      if (elapsed > TASK1_LEG_TIMEOUT_MS)
        fail("node %d not reached within %lu s", targetNode(),
             (unsigned long)(TASK1_LEG_TIMEOUT_MS / 1000));
      break;
    }

    case Task1State::BALL_SIGNAL: {
      // Placeholder for the grab: once stopped, read and remember the ball colour
      if (!ballColorRead && gaitCtrl.robotAtRest()) {
        ballColorRead = true;
        rememberBallColor("Task 1 ball (grab placeholder)");
        log("Ball colour %s remembered for Task 3", BALL_COLOR_NAME[g_ballColor]);
      }
      // Robot ramps to a stop while the indicator blinks red at 4 Hz
      const bool on = ((elapsed / 125) % 2) == 0;
      if (on != ledOn) {
        ledOn = on;
        sensors.setIndicator(on ? CRGB::Red : CRGB::Black);
      }
      if (elapsed >= TASK1_BALL_SIGNAL_MS)
        afterBall("Ball signalled (red LED)");
      break;
    }

    case Task1State::BALL_STOP:
      if (gaitCtrl.robotAtRest() && gaitCtrl.poseSent) {
        gaitCtrl.startGrab();
        if (gaitCtrl.grabBusy()) {
          enter(Task1State::BALL_GRAB);
          log("Standing still -> grabbing the ball");
        }
      } else if (elapsed > TASK1_STEP_TIMEOUT_MS) {
        fail("robot did not come to rest for the grab");
      }
      break;

    case Task1State::BALL_GRAB:
      if (!gaitCtrl.grabBusy())
        afterBall("Ball grabbed");
      else if (elapsed > TASK1_STEP_TIMEOUT_MS)
        fail("grab sequence did not finish");
      break;

    case Task1State::BALL_REVERSE:
      if (gaitCtrl.getDistanceWalked() >= reverseMm - gaitRampOutMm()) {
        startUturn("Reversed");
      } else if (elapsed > TASK1_STEP_TIMEOUT_MS) {
        fail("reverse did not finish");
      }
      break;

    case Task1State::BALL_UTURN:
      if (!g_maneuver.isActive()) {
        startFollow(Task1State::BALL_RETURN, 0.0f);
        log("U-turn done -> following the line back to node %d", ballFromNode);
      }
      break;

    case Task1State::SQUARE_LEG1:
      trackLine();
      if (gaitCtrl.getDistanceWalked() >= TASK1_SQUARE_LEG1_MM - gaitRampOutMm()) {
        heading = turnedHeading(heading, squareTurn);
        enter(Task1State::SQUARE_TURN);
        log("%.0f mm past node 8 -> turning %s (now facing %s)", TASK1_SQUARE_LEG1_MM,
            squareTurn < 0 ? "left" : "right", HEADING_NAME[heading]);
        g_maneuver.start(squareTurn < 0 ? ManeuverType::TURN_LEFT_90 : ManeuverType::TURN_RIGHT_90,
                         ControlMode::TASK1);
      } else if (elapsed > TASK1_STEP_TIMEOUT_MS) {
        fail("first square leg did not finish");
      }
      break;

    case Task1State::SQUARE_TURN:
      if (!g_maneuver.isActive()) {
        holdYaw = sensors.getYaw();
        gaitCtrl.resetDistanceWalked();
        gaitCtrl.walkForward();
        enter(Task1State::SQUARE_LEG2);
        log("Turn done -> %.0f mm into the square", TASK1_SQUARE_LEG2_MM);
      }
      break;

    case Task1State::SQUARE_LEG2:
      holdImuHeading(holdYaw, 1.0f);
      if (gaitCtrl.getDistanceWalked() >= TASK1_SQUARE_LEG2_MM - gaitRampOutMm()) {
        gaitCtrl.stop();
        currentMode = ControlMode::STOP;
        enter(Task1State::DONE);
        log("Centred on the NW square facing %s - Task 1 complete", HEADING_NAME[heading]);
        if (thenTask2)
          startTask2AfterTask1();
      } else if (elapsed > TASK1_STEP_TIMEOUT_MS) {
        fail("second square leg did not finish");
      }
      break;

    default:
      break;
    }
  }

  // Push the status to the UI: at once on a change, else 4 Hz running / 1 Hz idle
  void publish() {
    const uint32_t now = millis();
    if (!statusDirty && now - lastStatusMs < (active() ? 250u : 1000u))
      return;
    statusDirty = false;
    lastStatusMs = now;
    if (ws.count() == 0)
      return;

    JsonDocument doc;
    doc["type"] = "task1";
    doc["state"] = stateName();
    doc["active"] = active();
    doc["state_ms"] = now - stateStartMs;
    doc["facing"] = HEADING_NAME[facing];
    doc["heading"] = HEADING_NAME[heading];
    doc["node"] = node;
    doc["target"] = targetNode();
    doc["recovering"] = recovering;
    JsonArray r = doc["route"].to<JsonArray>();
    for (uint8_t i = 0; i < route.len; i++)
      r.add(route.nodes[i]);
    doc["route_idx"] = routeIdx;
    doc["ball_node"] = ballNode;
    doc["ball_from"] = ballFromNode;
    doc["ball_handled"] = ballHandled;
    doc["grab_enabled"] = TASK1_GRAB_BALL;
    const uint16_t front = sensors.tof.lpf_mm[TOF_FRONT];
    if (sensors.tof.ok[TOF_FRONT] && front != 0xFFFF)
      doc["front_mm"] = front;
    else
      doc["front_mm"] = nullptr;
    doc["ball_detect_mm"] = TASK1_BALL_DETECT_MM;
    doc["junction"] = junctionToString(sensors.line.junction);
    doc["line_mask"] = sensors.line.raw_mask;
    doc["dist_mm"] = (int)gaitCtrl.getDistanceWalked();
    doc["event"] = lastEvent;
    String out;
    serializeJson(doc, out);
    wsSendText(out);
  }

private:
  void enter(Task1State s) {
    if (state == Task1State::BALL_SIGNAL && s != Task1State::BALL_SIGNAL && ledOn) {
      ledOn = false;
      sensors.setIndicator(indicatorIdleColor());
    }
    state = s;
    stateStartMs = millis();
    statusDirty = true;
  }

  // Event: serial log + WebSocket log line + "last event" in the status
  __attribute__((format(printf, 2, 3))) void log(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    taskEventV("TASK1", "task1_log", stateName(), lastEvent, sizeof(lastEvent), fmt, ap);
    va_end(ap);
    statusDirty = true;
  }

  __attribute__((format(printf, 2, 3))) void fail(const char *fmt, ...) {
    char why[80];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(why, sizeof(why), fmt, ap);
    va_end(ap);
    const char *was = stateName();
    g_maneuver.cancel();
    currentMode = ControlMode::STOP;
    gaitCtrl.stop();
    enter(Task1State::FAILED);
    log("FAILED in %s: %s", was, why);
  }

  // Start a line-following leg; junctions count only after `blank` mm
  void startFollow(Task1State s, float blank) {
    gaitCtrl.resetDistanceWalked();
    blankMm = blank;
    resetLineFollowState();
    juncCount = 0;
    juncSampleMs = sensors.line.timestamp_ms;
    ballCount = 0;
    ballSampleMs = sensors.tof.sample_ms[TOF_FRONT];
    gaitCtrl.walkForward();
    enter(s);
  }

  void trackLine() { trackLineHoldingJunctions(); }

  // Start: the line sensor sees a line on 2 consecutive new samples
  bool lineSeen() {
    return debounced(sensors.line.on_line, sensors.line.timestamp_ms, lineSampleMs, lineCount, 2);
  }

  // Any junction type on JUNCTION_CONFIRM_SAMPLES consecutive new samples
  bool junctionConfirmed() {
    return debounced(isJunction(sensors.line.junction), sensors.line.timestamp_ms, juncSampleMs,
                     juncCount, JUNCTION_CONFIRM_SAMPLES);
  }

  // Ball holder: front ToF at/below TASK1_BALL_DETECT_MM on consecutive new samples
  bool ballAhead() {
    return debounced(frontToFWithin(TASK1_BALL_DETECT_MM), sensors.tof.sample_ms[TOF_FRONT],
                     ballSampleMs, ballCount, TASK1_BALL_CONFIRM_SAMPLES);
  }

  void onBall(bool simulated) {
    ballNode = route.nodes[routeIdx];
    ballFromNode = node;
    ballColorRead = false;
    gaitCtrl.stop();
    enter(TASK1_GRAB_BALL ? Task1State::BALL_STOP : Task1State::BALL_SIGNAL);
    log("%sBall holder ahead at node %d (front ToF %d mm) -> stop, %s", simulated ? "[SIMULATED] " : "",
        ballNode, frontToFMm(), TASK1_GRAB_BALL ? "grab" : "blink red 3 s");
  }

  // Ball grabbed or signalled: back off (Tasks tab distance, read now) before the U-turn
  void afterBall(const char *what) {
    ballHandled = true;
    reverseMm = g_settings.task.t1_reverse_cm * 10.0f;
    if (reverseMm <= 0.0f) {
      log("%s -> no reverse (0 cm set)", what);
      startUturn("Skipped reverse");
      return;
    }
    gaitCtrl.resetDistanceWalked();
    gaitCtrl.walkBackward();
    enter(Task1State::BALL_REVERSE);
    log("%s -> reversing %.1f cm", what, reverseMm / 10.0f);
  }

  void startUturn(const char *what) {
    heading = turnedHeading(heading, 2);
    enter(Task1State::BALL_UTURN);
    log("%s -> line U-turn (now facing %s)", what, HEADING_NAME[heading]);
    g_maneuver.start(ManeuverType::UTURN_LINE, ControlMode::TASK1);
  }

  // Back at the node the robot came from: switch to that state's recovery route
  void backAtNode() {
    const Task1Route *r =
        (ballFromNode >= 0) ? findRecoveryRoute((uint8_t)ballFromNode, heading) : nullptr;
    if (!r) {
      fail("no recovery route for node %d facing %s", ballFromNode, HEADING_NAME[heading]);
      return;
    }
    route = *r;
    routeIdx = 0;
    recovering = true;
    char path[32];
    routeText(path, sizeof(path));
    log("Back at node %d facing %s -> recovery route %s", ballFromNode, HEADING_NAME[heading], path);
    arrive((uint8_t)ballFromNode);
  }

  // Node route.nodes[routeIdx] reached: go straight / turn towards the next one
  void arrive(uint8_t n) {
    node = (int8_t)n;
    if (routeIdx + 1 >= route.len) {
      if (n == 8)
        startSquare();
      else
        fail("route ended at node %d instead of 8", n);
      return;
    }
    const uint8_t next = route.nodes[routeIdx + 1];
    Heading want;
    if (!headingBetween(n, next, want)) {
      fail("route error: node %d -> %d are not neighbours", n, next);
      return;
    }
    const int8_t turn = turnBetween(heading, want);
    if (turn == 2) {
      fail("node %d -> %d would need an about-turn", n, next);
      return;
    }
    routeIdx++;
    static const char *const TURN_NAME[3] = {"turn left", "straight on", "turn right"};
    log("Node %d reached facing %s -> %s to node %d", n, HEADING_NAME[heading],
        TURN_NAME[turn + 1], next);
    if (turn == 0) {
      startFollow(Task1State::FOLLOW, TASK1_NODE_BLANK_MM); // Cross the junction
      return;
    }
    heading = want;
    enter(Task1State::NODE_TURN);
    g_maneuver.start(turn < 0 ? ManeuverType::TURN_LEFT_LINE : ManeuverType::TURN_RIGHT_LINE,
                     ControlMode::TASK1);
  }

  // Node 8 facing N: along the line north, then left (W) into the square.
  // Facing W: along the line west, then right (N).
  void startSquare() {
    if (heading == HEAD_N)
      squareTurn = -1;
    else if (heading == HEAD_W)
      squareTurn = +1;
    else {
      fail("reached node 8 facing %s (expected N or W)", HEADING_NAME[heading]);
      return;
    }
    log("Node 8 reached facing %s -> %.0f mm on, turn %s, %.0f mm into the NW square",
        HEADING_NAME[heading], TASK1_SQUARE_LEG1_MM, squareTurn < 0 ? "left" : "right",
        TASK1_SQUARE_LEG2_MM);
    startFollow(Task1State::SQUARE_LEG1, 1e9f); // Follow the line; no node detection
  }

  void routeText(char *buf, size_t len) const {
    size_t pos = 0;
    buf[0] = '\0';
    for (uint8_t i = 0; i < route.len && pos + 3 < len; i++)
      pos += snprintf(buf + pos, len - pos, i ? "-%d" : "%d", route.nodes[i]);
  }
};

static Task1Controller g_task1;

// -----------------------------------------------------------------------------
//  Task 2: wall follow -> push the box past the left opening -> back to the
//  opening's middle -> turn left -> line
// -----------------------------------------------------------------------------
// 1. Wall follow until the front ToF sees the box within FRONT_OBJECT_DETECT_MM.
// 2. Keep wall following, pushing the box (no walls there: IMU heading hold),
//    until the left wall appears, and then the left ToF shows the
//    opening: no wall for at least TASK2_MIN_GAP (Tasks tab), then a wall again
//    for TASK2_LEFT_WALL_MM. Each edge is placed on the gait odometer at the
//    first sample of its run; a dropout shorter than the confirmation length
//    is ignored on either side. Once the far edge passes the left ToF, the box
//    ahead of the robot is already past the opening.
// 3. Stop, then walk back to the opening's middle, (near + far edge) / 2, plus
//    TASK2_BACK_DIS (signed correction for where the left ToF sits relative to
//    the turning point), holding the IMU heading. The ToF beam blurs both
//    edges by the same amount, so the middle is not shifted by it.
// 4. Turn left 90 deg (IMU).
// 5. Wall follow until the line sensor sees a line.
enum class Task2State : uint8_t {
  IDLE = 0,
  FIND_BLOCK, // Step 1
  FIND_GAP,   // Step 2
  STOPPING,   // Step 3: come to rest before moving to the middle
  BACK,       // Step 3: walk to the opening's middle (normally backwards)
  TURN_LEFT,  // Step 4
  FIND_LINE,  // Step 5
  DONE,
  FAILED
};
static const char *const TASK2_STATE_NAMES[] = {"IDLE",      "FIND_BLOCK", "FIND_GAP",
                                                "STOPPING",  "BACK",       "TURN_LEFT",
                                                "FIND_LINE", "DONE",       "FAILED"};
static const uint8_t TASK2_STEP_OF[] = {0, 1, 2, 3, 3, 4, 5, 6, 0}; // Spec step per state (6 = done)
static_assert(sizeof(TASK2_STATE_NAMES) / sizeof(TASK2_STATE_NAMES[0]) ==
                      (size_t)Task2State::FAILED + 1 &&
                  sizeof(TASK2_STEP_OF) == (size_t)Task2State::FAILED + 1,
              "Task 2 tables must match Task2State");

struct Task2Controller {
  Task2State state = Task2State::IDLE;
  uint32_t stateStartMs = 0;
  char lastEvent[112] = "Idle";
  volatile bool statusDirty = true; // Push the status to the UI now (any task)
  uint32_t lastStatusMs = 0;

  // Step 2: left wall edges on the gait odometer (mm since step 2 began)
  float minGapMm = DEFAULT_TASK2_MIN_GAP_CM * 10.0f; // TASK2_MIN_GAP for this run
  bool wallSeen = false;    // Left wall confirmed since the box (the opening comes after it)
  bool inGap = false;       // Opening confirmed (no wall for >= minGapMm)
  bool rawWall = true;      // Last left ToF sample saw a wall
  float runStartMm = 0.0f;  // Odometer at the first sample of the current raw run
  float gapCandMm = -1.0f;  // Possible near edge (first no-wall sample), -1 = none
  float gapStartMm = -1.0f; // Confirmed near edge
  float endCandMm = -1.0f;  // Possible far edge (first wall sample in the opening), -1 = none
  float gapEndMm = -1.0f;   // Confirmed far edge
  uint32_t leftSampleMs = 0;

  // Step 3: move to the opening's middle
  float moveMm = 0.0f;  // Signed: > 0 = walk back, < 0 = walk forward
  float holdYaw = 0.0f; // IMU heading held while moving

  uint8_t blockCount = 0, lineCount = 0;
  uint32_t blockSampleMs = 0, lineSampleMs = 0;

  bool active() const {
    return state != Task2State::IDLE && state != Task2State::DONE &&
           state != Task2State::FAILED;
  }
  const char *stateName() const { return TASK2_STATE_NAMES[(int)state]; }
  uint8_t step() const { return TASK2_STEP_OF[(int)state]; }
  float gapMiddleMm() const { return 0.5f * (gapStartMm + gapEndMm); }

  void start() {
    if (gaitCtrl.grabBusy()) {
      log("Start refused: grab/release sequence running");
      return;
    }
    if (!sensors.tof.ok[TOF_FRONT] || !sensors.tof.ok[TOF_LEFT]) {
      enter(Task2State::FAILED);
      log("FAILED to start: front or left ToF not working");
      return;
    }
    currentMode = ControlMode::TASK2;
    if (gaitCtrl.robotAtRest())
      gaitCtrl.setGait(GAIT_TROT);
    inGap = false;
    gapCandMm = gapStartMm = gapEndMm = -1.0f;
    moveMm = 0.0f;
    minGapMm = g_settings.task.t2_min_gap_cm * 10.0f;
    resetWallFollowState();
    gaitCtrl.resetDistanceWalked();
    gaitCtrl.walkForward();
    blockCount = 0;
    blockSampleMs = sensors.tof.sample_ms[TOF_FRONT];
    enter(Task2State::FIND_BLOCK);
    log("Step 1: wall follow until the box is within %u mm ahead", FRONT_OBJECT_DETECT_MM);
  }

  // Stopped from outside (stop button, another mode/command). The caller owns the legs.
  void abort(const char *why) {
    if (!active())
      return;
    enter(Task2State::IDLE);
    log("Stopped (%s)", why);
  }

  void update() {
    const uint32_t elapsed = millis() - stateStartMs;
    switch (state) {
    case Task2State::FIND_BLOCK:
      executeWallFollow(ControlMode::WALL_FOLLOW_AUTO);
      if (debounced(frontToFWithin(FRONT_OBJECT_DETECT_MM), sensors.tof.sample_ms[TOF_FRONT],
                    blockSampleMs, blockCount, 3)) {
        const int front = frontToFMm();
        startGapSearch(); // Keep wall following: the wall PID state carries on
        log("Step 2: box ahead at %d mm -> pushing it: left wall, then the opening (no wall >= %.0f mm), then wall %.0f mm",
            front, minGapMm, TASK2_LEFT_WALL_MM);
      } else if (elapsed > TASK2_STEP_TIMEOUT_MS) {
        fail("no box within %u mm ahead in %lu s", FRONT_OBJECT_DETECT_MM,
             (unsigned long)(TASK2_STEP_TIMEOUT_MS / 1000));
      }
      break;

    case Task2State::FIND_GAP:
      executeWallFollow(ControlMode::WALL_FOLLOW_AUTO);
      if (leftOpeningPassed()) {
        gaitCtrl.stop();
        enter(Task2State::STOPPING);
        log("Far edge at %.0f mm -> opening %.0f mm wide (%.0f..%.0f), middle at %.0f mm; stopping",
            gapEndMm, gapEndMm - gapStartMm, gapStartMm, gapEndMm, gapMiddleMm());
      } else if (elapsed > TASK2_STEP_TIMEOUT_MS) {
        fail("no left opening within %lu s", (unsigned long)(TASK2_STEP_TIMEOUT_MS / 1000));
      }
      break;

    case Task2State::STOPPING:
      if (gaitCtrl.robotAtRest())
        startMove();
      else if (elapsed > TASK2_STEP_TIMEOUT_MS)
        fail("robot did not come to rest");
      break;

    case Task2State::BACK:
      holdImuHeading(holdYaw, moveMm > 0.0f ? -1.0f : 1.0f);
      if (gaitCtrl.getDistanceWalked() >= fabsf(moveMm) - gaitRampOutMm())
        startTurn("At the opening's middle");
      else if (elapsed > TASK2_STEP_TIMEOUT_MS)
        fail("move to the opening's middle did not finish");
      break;

    case Task2State::TURN_LEFT:
      if (!g_maneuver.isActive()) {
        resetWallFollowState();
        gaitCtrl.resetDistanceWalked();
        gaitCtrl.walkForward();
        lineCount = 0;
        lineSampleMs = sensors.line.timestamp_ms;
        enter(Task2State::FIND_LINE);
        log("Step 5: turn done -> wall follow until a line is found");
      }
      break;

    case Task2State::FIND_LINE:
      executeWallFollow(ControlMode::WALL_FOLLOW_AUTO);
      if (debounced(sensors.line.on_line, sensors.line.timestamp_ms, lineSampleMs, lineCount, 2)) {
        gaitCtrl.stop();
        currentMode = ControlMode::STOP;
        enter(Task2State::DONE);
        log("Line found (0x%02X) - Task 2 complete", sensors.line.raw_mask);
      } else if (elapsed > TASK2_STEP_TIMEOUT_MS) {
        fail("no line found within %lu s", (unsigned long)(TASK2_STEP_TIMEOUT_MS / 1000));
      }
      break;

    default:
      break;
    }
  }

  // Push the status to the UI: at once on a change, else 4 Hz running / 1 Hz idle
  void publish() {
    const uint32_t now = millis();
    if (!statusDirty && now - lastStatusMs < (active() ? 250u : 1000u))
      return;
    statusDirty = false;
    lastStatusMs = now;
    if (ws.count() == 0)
      return;

    const float odo = gaitCtrl.getDistanceWalked();
    JsonDocument doc;
    doc["type"] = "task2";
    doc["state"] = stateName();
    doc["step"] = step();
    doc["active"] = active();
    doc["state_ms"] = now - stateStartMs;
    const int front = frontToFMm();
    if (front >= 0)
      doc["front_mm"] = front;
    else
      doc["front_mm"] = nullptr;
    const uint16_t left = sensors.tof.wall_mm[TOF_LEFT];
    if (sensors.tof.ok[TOF_LEFT] && left != 0xFFFF)
      doc["left_mm"] = left;
    else
      doc["left_mm"] = nullptr;
    // Opening: searching -> maybe (no wall, not long enough yet) -> open -> passed
    const bool passed = gapEndMm >= 0.0f;
    doc["gap_state"] = passed ? "passed" : inGap ? "open" : gapCandMm >= 0.0f ? "maybe"
                       : wallSeen ? "searching" : "no_wall_yet";
    doc["gap_start_mm"] = (int)roundf(inGap ? gapStartMm : gapCandMm);
    doc["gap_end_mm"] = (int)roundf(gapEndMm);
    doc["no_wall_mm"] = (int)roundf(passed ? gapEndMm - gapStartMm
                                    : inGap ? odo - gapStartMm
                                    : gapCandMm >= 0.0f ? odo - gapCandMm : 0.0f);
    doc["gap_mid_mm"] = (int)roundf(passed ? gapMiddleMm() : -1.0f);
    doc["min_gap_mm"] = (int)roundf(state == Task2State::IDLE ? g_settings.task.t2_min_gap_cm * 10.0f
                                                              : minGapMm);
    doc["wall_need_mm"] = TASK2_LEFT_WALL_MM;
    doc["move_mm"] = (int)roundf(moveMm);
    doc["trim_cm"] = g_settings.task.t2_back_trim_cm;
    doc["dist_mm"] = (int)roundf(odo);
    doc["block_mm"] = FRONT_OBJECT_DETECT_MM;
    doc["line_mask"] = sensors.line.raw_mask;
    doc["event"] = lastEvent;
    String out;
    serializeJson(doc, out);
    wsSendText(out);
  }

private:
  void enter(Task2State s) {
    state = s;
    stateStartMs = millis();
    statusDirty = true;
  }

  __attribute__((format(printf, 2, 3))) void log(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    taskEventV("TASK2", "task2_log", stateName(), lastEvent, sizeof(lastEvent), fmt, ap);
    va_end(ap);
    statusDirty = true;
  }

  __attribute__((format(printf, 2, 3))) void fail(const char *fmt, ...) {
    char why[80];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(why, sizeof(why), fmt, ap);
    va_end(ap);
    const char *was = stateName();
    g_maneuver.cancel();
    currentMode = ControlMode::STOP;
    gaitCtrl.stop();
    enter(Task2State::FAILED);
    log("FAILED in %s: %s", was, why);
  }

  void startGapSearch() {
    gaitCtrl.resetDistanceWalked();
    minGapMm = g_settings.task.t2_min_gap_cm * 10.0f;
    wallSeen = inGap = false;
    rawWall = sensors.tof.wall_mm[TOF_LEFT] != 0xFFFF;
    runStartMm = 0.0f;
    gapCandMm = gapStartMm = endCandMm = gapEndMm = -1.0f;
    leftSampleMs = sensors.tof.sample_ms[TOF_LEFT];
    enter(Task2State::FIND_GAP);
  }

  // Step 2, per new left ToF sample. Where the box is found there is no wall on
  // either side, so first the left wall must appear (unbroken
  // TASK2_LEFT_WALL_MM run); only then is a missing wall the opening.
  // Each edge is a candidate placed at the
  // first sample of the new reading and dropped only if the old reading
  // returns unbroken for TASK2_LEFT_WALL_MM, so glitches don't move it. The
  // near edge is confirmed after minGapMm of mostly no wall since it, the far
  // edge after an unbroken TASK2_LEFT_WALL_MM wall run.
  bool leftOpeningPassed() {
    const ToFSnapshot &t = sensors.tof;
    if (t.sample_ms[TOF_LEFT] == leftSampleMs)
      return false;
    leftSampleMs = t.sample_ms[TOF_LEFT];
    const float odo = gaitCtrl.getDistanceWalked();
    const bool wall = t.wall_mm[TOF_LEFT] != 0xFFFF;
    if (wall != rawWall) { // A new raw run starts at this sample
      rawWall = wall;
      runStartMm = odo;
    }
    const float run = odo - runStartMm;

    if (!wallSeen) {
      if (wall && run >= TASK2_LEFT_WALL_MM) {
        wallSeen = true;
        log("Left wall appeared at %.0f mm -> pushing on, watching for the opening", runStartMm);
      }
      return false;
    }
    if (!inGap) {
      if (!wall) {
        if (gapCandMm < 0.0f)
          gapCandMm = runStartMm; // First no-wall sample: possible near edge
        if (odo - gapCandMm >= minGapMm) {
          inGap = true;
          gapStartMm = gapCandMm;
          log("Opening: no left wall from %.0f mm for %.0f mm (>= %.0f) -> pushing on to its far edge",
              gapStartMm, odo - gapStartMm, minGapMm);
        }
      } else if (gapCandMm >= 0.0f && run >= TASK2_LEFT_WALL_MM) {
        log("Left dropout of %.0f mm ignored (< %.0f mm)", runStartMm - gapCandMm, minGapMm);
        gapCandMm = -1.0f; // The wall really came back: that dropout was not the opening
      }
      return false;
    }
    if (wall) {
      if (endCandMm < 0.0f)
        endCandMm = runStartMm; // First wall sample: possible far edge
      if (run >= TASK2_LEFT_WALL_MM) { // Unbroken wall run confirms (scattered ghosts can't)
        gapEndMm = endCandMm;          // ...but a glitch inside it does not move the edge
        return true;
      }
    } else if (endCandMm >= 0.0f && run >= TASK2_LEFT_WALL_MM) {
      endCandMm = -1.0f; // No wall again for long enough: that reading was a ghost
    }
    return false;
  }

  // At rest past the far edge: walk to the opening's middle (+ correction)
  void startMove() {
    const float odo = gaitCtrl.getDistanceWalked(); // Includes the stop ramp
    const float toMiddle = odo - gapMiddleMm();
    const float trimMm = g_settings.task.t2_back_trim_cm * 10.0f;
    moveMm = toMiddle + trimMm;
    holdYaw = sensors.getYaw();
    log("Step 3: stopped at %.0f mm -> %s %.0f mm (%.0f to the middle %+.0f correction), holding the IMU heading",
        odo, moveMm >= 0.0f ? "back" : "forward", fabsf(moveMm), toMiddle, trimMm);
    if (fabsf(moveMm) < 5.0f) {
      startTurn("Already at the opening's middle");
      return;
    }
    gaitCtrl.resetDistanceWalked();
    if (moveMm > 0.0f)
      gaitCtrl.walkBackward();
    else
      gaitCtrl.walkForward();
    enter(Task2State::BACK);
  }

  void startTurn(const char *what) {
    enter(Task2State::TURN_LEFT);
    log("Step 4: %s -> turning left 90 deg", what);
    g_maneuver.start(ManeuverType::TURN_LEFT_90, ControlMode::TASK2);
  }
};

static Task2Controller g_task2;

static void startTask2AfterTask1() {
  Serial.println(F("[TASK1] Handing over to Task 2"));
  g_task2.start();
}

// -----------------------------------------------------------------------------
//  Task 3: colour stations and ball placing
// -----------------------------------------------------------------------------
// Program, built at start from BOX (Tasks tab: 0/1/2 = red/blue/green station):
//   MoveUntilDetectColor(Red);   if BOX == 0: GoAndPlace
//   MoveUntilDetectColor(Blue);  if BOX == 1: GoAndPlace
//   MoveUntilDetectColor(Green); if BOX == 2: GoAndPlace
//   line follow until a right turn, turn right, line follow until T, stop.
// MoveUntilDetectColor: line follow until T, forward TASK3_DETECT_COLOR_FRONT_DIS,
//   read colour sensor 1 (sensors.color[0]) and show that colour on the indicator for 3 s.
// GoAndPlace: turn left line without the forward step, line follow until T,
//   ball drop (for now: blink green 3 s), back TASK3_BALL_PLACE_BACK_DIS,
//   U-turn line, line follow until T, turn left line.
// Junctions are ignored for TASK3_JUNCTION_BLANK_MM after a turn, which ends
// on or next to the junction it turned at.
enum class T3Op : uint8_t {
  FOLLOW_T,     // Line follow until a T junction
  FOLLOW_RIGHT, // Line follow until a right-turn junction
  FORWARD,      // Walk forward (IMU heading); arg: 0 colour read, 1 before the left turn, 2 to the release, 3 to the finish
  FOLLOW_WALLS, // Line follow until the left and right ToF both see a wall (colour segment)
  DETECT,       // Stop, read colour sensor 0, blink it (arg = station)
  TURN_LEFT_NOFWD,
  TURN_LEFT,
  TURN_RIGHT,
  UTURN,
  DROP,         // Ball release sequence
  BACK,         // Walk back TASK3_BALL_PLACE_BACK_DIS (IMU heading)
  STOP
};
struct T3Step {
  T3Op op;
  int8_t arg;   // DETECT: station 0..2
  uint8_t skip; // DETECT: step after this station's Go&Place (taken when the colour does not match)
};
constexpr uint8_t TASK3_MAX_STEPS = 48;
// Station order and the colour each one expects (colour ids: 0 red, 1 green, 2 blue)
static const char *const T3_STATION_NAME[3] = {"RED", "BLUE", "GREEN"};
static const uint8_t T3_STATION_COLOR[3] = {0, 2, 1};
static const char *const COLOR_NAME[3] = {"RED", "GREEN", "BLUE"};

enum class Task3State : uint8_t { IDLE = 0, RUNNING, DONE, FAILED };
static const char *const TASK3_STATE_NAMES[] = {"IDLE", "RUNNING", "DONE", "FAILED"};

struct Task3Controller {
  Task3State state = Task3State::IDLE;
  T3Step prog[TASK3_MAX_STEPS];
  uint8_t progLen = 0;
  uint8_t pc = 0;     // Current step
  uint8_t phase = 0;  // Sub-phase inside the step (0 = begin)
  uint32_t stepStartMs = 0;
  uint8_t box = 0;    // Station whose colour is the target (for the UI)
  uint8_t targetColor = 0; // Colour id the ball goes to (0 red, 1 green, 2 blue)
  bool placed = false; // Ball released at a station this run
  int8_t colorRead[3] = {-1, -1, -1};
  float blankMm = 0.0f;
  float holdYaw = 0.0f;
  float targetMm = 0.0f;
  bool ledOn = false;
  uint8_t juncCount = 0;
  uint32_t juncSampleMs = 0;
  char lastEvent[112] = "Idle";
  volatile bool statusDirty = true;
  uint32_t lastStatusMs = 0;

  bool active() const { return state == Task3State::RUNNING; }
  const char *stateName() const { return TASK3_STATE_NAMES[(int)state]; }

  // boxOverride: 0/1/2 from a button mode, -1 = BOX from the Tasks tab
  void start(int8_t boxOverride = -1) {
    if (gaitCtrl.grabBusy()) {
      log("Start refused: grab/release sequence running");
      return;
    }
    // Target colour: button override, else the ball colour from the grab, else the
    // Tasks-tab BOX station's colour. Go&Place runs only at a junction whose colour
    // read matches it; other junctions are passed. Colour ids: 0 red, 1 green, 2 blue.
    static const uint8_t STATION_OF_COLOR[3] = {0, 2, 1};
    const char *boxFrom = boxOverride >= 0 ? "button" : g_ballColor >= 0 ? "ball colour" : "Tasks tab";
    if (boxOverride >= 0)
      targetColor = T3_STATION_COLOR[constrain((int)boxOverride, 0, 2)];
    else if (g_ballColor >= 0)
      targetColor = (uint8_t)g_ballColor;
    else
      targetColor = T3_STATION_COLOR[constrain((int)roundf(g_settings.task.t3_box), 0, 2)];
    box = STATION_OF_COLOR[targetColor % 3];
    placed = false;
    buildProgram();
    for (int8_t &c : colorRead)
      c = -1;
    currentMode = ControlMode::TASK3;
    if (gaitCtrl.robotAtRest())
      gaitCtrl.setGait(GAIT_TROT);
    state = Task3State::RUNNING;
    blankMm = 0.0f;
    beginStep(0);
    log("Start: ball colour %s (from the %s): Go&Place at the junction that reads %s",
        COLOR_NAME[targetColor % 3], boxFrom, COLOR_NAME[targetColor % 3]);
  }

  void abort(const char *why) {
    if (!active())
      return;
    setLed(false);
    gaitCtrl.setGroundDistance(g_settings.gait.ground_height); // In case it stopped while lowered
    state = Task3State::IDLE;
    statusDirty = true;
    log("Stopped (%s) at step %u", why, pc + 1);
  }

  void update() {
    if (!active())
      return;
    const T3Step &st = prog[pc];
    const uint32_t elapsed = millis() - stepStartMs;
    switch (st.op) {
    case T3Op::FOLLOW_T:
    case T3Op::FOLLOW_RIGHT: {
      trackLineHoldingJunctions();
      const JunctionType want =
          st.op == T3Op::FOLLOW_T ? JunctionType::T_JUNCTION : JunctionType::RIGHT_TURN;
      const bool seen = debounced(sensors.line.junction == want, sensors.line.timestamp_ms,
                                  juncSampleMs, juncCount, JUNCTION_CONFIRM_SAMPLES);
      if (seen && gaitCtrl.getDistanceWalked() >= blankMm) {
        log("%s junction reached after %.0f mm", st.op == T3Op::FOLLOW_T ? "T" : "Right",
            gaitCtrl.getDistanceWalked());
        nextStep();
      } else if (elapsed > TASK3_STEP_TIMEOUT_MS) {
        fail("no %s junction within %lu s", st.op == T3Op::FOLLOW_T ? "T" : "right",
             (unsigned long)(TASK3_STEP_TIMEOUT_MS / 1000));
      }
      break;
    }

    case T3Op::FORWARD:
    case T3Op::BACK: {
      const float stride = st.op == T3Op::FORWARD ? 1.0f : -1.0f;
      if (phase == 0) { // BACK starts from rest, FORWARD straight from walking
        if (st.op == T3Op::BACK && !gaitCtrl.robotAtRest()) {
          gaitCtrl.stop();
          break;
        }
        targetMm = (st.op == T3Op::BACK ? g_settings.task.t3_place_back_cm : forwardCm(st.arg)) * 10.0f;
        if (targetMm <= 0.0f) {
          nextStep();
          break;
        }
        holdYaw = sensors.getYaw();
        gaitCtrl.resetDistanceWalked();
        phase = 1;
      }
      holdImuHeading(holdYaw, stride);
      if (gaitCtrl.getDistanceWalked() >= targetMm - gaitRampOutMm())
        nextStep();
      else if (elapsed > TASK3_STEP_TIMEOUT_MS)
        fail("%s %.0f mm did not finish", stride > 0 ? "forward" : "back", targetMm);
      break;
    }

    case T3Op::DETECT:
      if (phase == 0) { // Stop, then lower the body to the colour reading height
        gaitCtrl.stop();
        if (gaitCtrl.robotAtRest()) {
          gaitCtrl.setGroundDistance(g_settings.task.t3_read_height);
          phase = 1;
        } else if (elapsed > TASK3_STEP_TIMEOUT_MS) {
          fail("robot did not come to rest for the colour reading");
        }
      } else if (phase == 1) { // Lowered: steady reading
        if (fabsf(gaitCtrl.bodyHeightNow - gaitCtrl.bodyHeightGoal()) < 0.5f) {
          sensors.readColor(0); // Colour sensor 1 only; blocks ~0.9 s while standing low
          showBallColorLed(gaitCtrl.ballHeld);
          const ColorReading &cr = sensors.color[0]; // Colour sensor 1 (LDR GPIO 9 / LED GPIO 11)
          const uint8_t c = cr.color_id;
          colorRead[st.arg] = (int8_t)c;
          log("%s station: colour sensor 1 reads %s (R%u G%u B%u)%s", T3_STATION_NAME[st.arg],
              COLOR_NAME[c % 3], cr.rgb[0], cr.rgb[1], cr.rgb[2],
              c == T3_STATION_COLOR[st.arg] ? "" : "  <-- not the expected colour");
          gaitCtrl.setGroundDistance(g_settings.gait.ground_height); // Back up while showing it
          phase = 2;
          stepStartMs = millis();
        } else if (elapsed > TASK3_STEP_TIMEOUT_MS) {
          fail("body did not reach the colour reading height");
        }
      } else { // Show the colour read on the indicator for TASK3_COLOR_SHOW_MS
        static const CRGB RGB_OF[3] = {CRGB(255, 0, 0), CRGB(0, 255, 0), CRGB(0, 0, 255)};
        if (!ledOn) {
          ledOn = true;
          sensors.setIndicator(RGB_OF[colorRead[st.arg] % 3]);
        }
        if (elapsed >= TASK3_COLOR_SHOW_MS) {
          setLed(false);
          if (!placed && colorRead[st.arg] == (int8_t)targetColor) {
            log("%s junction reads %s = ball colour -> Go&Place", T3_STATION_NAME[st.arg],
                COLOR_NAME[targetColor % 3]);
            nextStep();
          } else {
            log("%s junction reads %s%s -> continue", T3_STATION_NAME[st.arg],
                COLOR_NAME[colorRead[st.arg] % 3], placed ? " (ball already placed)" : " (not the ball colour)");
            blankMm = 0.0f;
            beginStep(st.skip);
          }
        }
      }
      break;

    case T3Op::DROP: // Ball release sequence (tilt, gripper opens slowly, level)
      if (phase == 0) {
        gaitCtrl.stop();
        if (gaitCtrl.robotAtRest() && gaitCtrl.poseSent) {
          gaitCtrl.startRelease();
          if (gaitCtrl.grabBusy()) {
            phase = 1;
            stepStartMs = millis();
            log("Releasing the ball");
          }
        } else if (elapsed > TASK3_STEP_TIMEOUT_MS) {
          fail("robot did not come to rest for the release");
        }
      } else if (!gaitCtrl.grabBusy()) {
        log("Ball released");
        placed = true;
        nextStep();
      } else if (elapsed > TASK3_STEP_TIMEOUT_MS) {
        fail("release sequence did not finish");
      }
      break;

    case T3Op::FOLLOW_WALLS: { // Release point: both side ToFs see the segment walls
      trackLineHoldingJunctions();
      const bool walls = sensors.tof.wall_mm[TOF_LEFT] != 0xFFFF && sensors.tof.wall_mm[TOF_RIGHT] != 0xFFFF;
      const uint32_t sampleMs = max(sensors.tof.sample_ms[TOF_LEFT], sensors.tof.sample_ms[TOF_RIGHT]);
      if (debounced(walls, sampleMs, juncSampleMs, juncCount, 3)) { // No junction blanking here
        log("Walls on both sides (L %u, R %u mm) after %.0f mm", sensors.tof.wall_mm[TOF_LEFT],
            sensors.tof.wall_mm[TOF_RIGHT], gaitCtrl.getDistanceWalked());
        nextStep();
      } else if (elapsed > TASK3_STEP_TIMEOUT_MS) {
        fail("no walls on both sides within %lu s", (unsigned long)(TASK3_STEP_TIMEOUT_MS / 1000));
      }
      break;
    }

    case T3Op::TURN_LEFT_NOFWD:
    case T3Op::TURN_LEFT:
    case T3Op::TURN_RIGHT:
    case T3Op::UTURN:
      if (phase == 0) {
        static const ManeuverType M[] = {ManeuverType::TURN_LEFT_LINE_NOFWD, ManeuverType::TURN_LEFT_LINE,
                                         ManeuverType::TURN_RIGHT_LINE, ManeuverType::UTURN_LINE};
        g_maneuver.start(M[(int)st.op - (int)T3Op::TURN_LEFT_NOFWD], ControlMode::TASK3);
        phase = 1;
      } else if (!g_maneuver.isActive()) {
        blankMm = TASK3_JUNCTION_BLANK_MM; // The turn ends at the junction: skip it
        nextStep(false);
      }
      break;

    case T3Op::STOP:
      gaitCtrl.stop();
      currentMode = ControlMode::STOP;
      state = Task3State::DONE;
      statusDirty = true;
      log(placed ? "Task 3 complete" : "Task 3 complete - WARNING: no junction matched the ball colour, ball not released");
      break;
    }
  }

  void publish() {
    const uint32_t now = millis();
    if (!statusDirty && now - lastStatusMs < (active() ? 250u : 1000u))
      return;
    statusDirty = false;
    lastStatusMs = now;
    if (ws.count() == 0)
      return;
    JsonDocument doc;
    doc["type"] = "task3";
    doc["state"] = stateName();
    doc["active"] = active();
    doc["step_ms"] = now - stepStartMs;
    doc["pc"] = pc;
    doc["box"] = state == Task3State::IDLE ? (int)roundf(g_settings.task.t3_box) : box;
    doc["ball_color"] = g_ballColor;
    JsonArray steps = doc["steps"].to<JsonArray>();
    char label[48];
    for (uint8_t i = 0; i < progLen; i++) {
      stepLabel(prog[i], label, sizeof(label));
      steps.add(label); // char[] is copied
    }
    JsonArray cr = doc["colors"].to<JsonArray>();
    for (int8_t c : colorRead)
      cr.add(c);
    doc["junction"] = junctionToString(sensors.line.junction);
    doc["line_mask"] = sensors.line.raw_mask;
    doc["dist_mm"] = (int)roundf(gaitCtrl.getDistanceWalked());
    doc["event"] = lastEvent;
    String out;
    serializeJson(doc, out);
    wsSendText(out);
  }

private:
  void add(T3Op op, int8_t arg = 0) {
    if (progLen < TASK3_MAX_STEPS)
      prog[progLen++] = {op, arg, 0};
  }

  void buildProgram() {
    progLen = 0;
    for (int8_t station = 0; station < 3; station++) {
      add(T3Op::FOLLOW_T); // MoveUntilDetectColor(station colour)
      add(T3Op::FORWARD);
      const uint8_t detect = progLen;
      add(T3Op::DETECT, station);
      { // GoAndPlace (run only if this junction's colour matches the ball)
        add(T3Op::FORWARD, 1);      // Before the left turn
        add(T3Op::TURN_LEFT_NOFWD);
        add(T3Op::FOLLOW_WALLS);    // Into the colour segment (walls both sides)
        add(T3Op::FORWARD, 2);      // On to the release point
        add(T3Op::DROP);
        add(T3Op::BACK);
        add(T3Op::UTURN);
        add(T3Op::FOLLOW_T);
        add(T3Op::TURN_LEFT);
      }
      prog[detect].skip = progLen; // No match: continue from here
    }
    add(T3Op::FOLLOW_RIGHT);
    add(T3Op::TURN_RIGHT);
    add(T3Op::FOLLOW_T);
    add(T3Op::FORWARD, 3); // Final move past the last T before stopping
    add(T3Op::STOP);
  }

  // FORWARD distances (Tasks tab): 0 past the T for the colour read, 1 before
  // the left turn, 2 from where both walls appear to the release point
  static float forwardCm(int8_t which) {
    return which == 1 ? g_settings.task.t3_pre_turn_cm
         : which == 2 ? g_settings.task.t3_release_fwd_cm
         : which == 3 ? g_settings.task.t3_end_fwd_cm
                      : g_settings.task.t3_color_fwd_cm;
  }

  void stepLabel(const T3Step &st, char *buf, size_t len) const {
    switch (st.op) {
    case T3Op::FOLLOW_T: snprintf(buf, len, "Line follow until T"); break;
    case T3Op::FOLLOW_RIGHT: snprintf(buf, len, "Line follow until right"); break;
    case T3Op::FORWARD:
      snprintf(buf, len, "Forward %.1f cm%s", forwardCm(st.arg),
               st.arg == 1 ? " (before the left turn)" : st.arg == 2 ? " (to the release point)"
               : st.arg == 3 ? " (to the finish)" : "");
      break;
    case T3Op::FOLLOW_WALLS: snprintf(buf, len, "Line follow until walls left and right"); break;
    case T3Op::DETECT: snprintf(buf, len, "Read colour 1 at %s junction: Go&Place if it matches", T3_STATION_NAME[st.arg]); break;
    case T3Op::TURN_LEFT_NOFWD: snprintf(buf, len, "Turn left line (no forward)"); break;
    case T3Op::TURN_LEFT: snprintf(buf, len, "Turn left line"); break;
    case T3Op::TURN_RIGHT: snprintf(buf, len, "Turn right line"); break;
    case T3Op::UTURN: snprintf(buf, len, "U-turn line"); break;
    case T3Op::DROP: snprintf(buf, len, "Release the ball"); break;
    case T3Op::BACK: snprintf(buf, len, "Back %.1f cm", g_settings.task.t3_place_back_cm); break;
    case T3Op::STOP: snprintf(buf, len, "Stop"); break;
    }
  }

  void beginStep(uint8_t i) {
    pc = i;
    phase = 0;
    stepStartMs = millis();
    statusDirty = true;
    const T3Op op = prog[pc].op;
    if (op == T3Op::FOLLOW_T || op == T3Op::FOLLOW_RIGHT || op == T3Op::FOLLOW_WALLS) {
      gaitCtrl.resetDistanceWalked();
      resetLineFollowState();
      juncCount = 0;
      juncSampleMs = sensors.line.timestamp_ms;
      gaitCtrl.walkForward();
    }
  }

  // Next step; clears the junction blanking unless a turn just set it
  void nextStep(bool clearBlank = true) {
    if (clearBlank)
      blankMm = 0.0f;
    if (pc + 1 < progLen)
      beginStep(pc + 1);
  }

  void blink(const CRGB &c, uint32_t elapsed, uint32_t periodMs) {
    const bool on = ((elapsed / periodMs) % 2) == 0;
    if (on != ledOn) {
      ledOn = on;
      sensors.setIndicator(on ? c : CRGB(CRGB::Black));
    }
  }
  void setLed(bool on) {
    if (!on && ledOn)
      sensors.setIndicator(indicatorIdleColor());
    ledOn = on;
  }

  __attribute__((format(printf, 2, 3))) void log(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    char st[16];
    snprintf(st, sizeof(st), "STEP %u", pc + 1);
    taskEventV("TASK3", "task3_log", st, lastEvent, sizeof(lastEvent), fmt, ap);
    va_end(ap);
    statusDirty = true;
  }

  __attribute__((format(printf, 2, 3))) void fail(const char *fmt, ...) {
    char why[80];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(why, sizeof(why), fmt, ap);
    va_end(ap);
    g_maneuver.cancel();
    setLed(false);
    gaitCtrl.setGroundDistance(g_settings.gait.ground_height);
    currentMode = ControlMode::STOP;
    gaitCtrl.stop();
    state = Task3State::FAILED;
    statusDirty = true;
    log("FAILED at step %u: %s", pc + 1, why);
  }
};

static Task3Controller g_task3;

// -----------------------------------------------------------------------------
//  Physical-button mode selector: Button 1 picks, Button 0 starts / stops
// -----------------------------------------------------------------------------
struct ButtonMode {
  const char *name; // Shown on the OLED in the size-2 font (max 10 chars)
  CmdType type;     // Command queued when Button 0 starts it
  const char *text; // Command text (nullptr = none)
};
static const ButtonMode BUTTON_MODES[] = {
    {"ALL NORTH", CmdType::TASK1, "start_north_full"}, // Start to end: Task 1 (facing N) then Task 2
    {"ALL WEST", CmdType::TASK1, "start_west_full"},   // Start to end: Task 1 (facing W) then Task 2
    {"T1 NORTH", CmdType::TASK1, "start_north"},  // Task 1, robot placed facing North
    {"T1 WEST", CmdType::TASK1, "start_west"},    // Task 1, robot placed facing West
    {"TASK 2", CmdType::TASK2, "start"},          // Task 2: wall / left opening / line
    {"T3 RED", CmdType::TASK3, "start_red"},      // Task 3, ball to the red station (BOX 0)
    {"T3 GREEN", CmdType::TASK3, "start_green"},  // Task 3, ball to the green station (BOX 2)
    {"T3 BLUE", CmdType::TASK3, "start_blue"},    // Task 3, ball to the blue station (BOX 1)
    {"LINE", CmdType::MODE, "follow_line"},       // Smooth PID line follow
    {"LINE 90", CmdType::MODE, "follow_line_90"}, // Line follow with 90° junction turns
    {"WALL", CmdType::MODE, "follow_wall_auto"},  // Wall follow (auto: corridor / one wall)
    {"GRAB", CmdType::GRAB, nullptr},             // Ball grab sequence
    {"RELEASE", CmdType::RELEASE, nullptr},       // Ball release (pitch tilt)
    {"COLOR", CmdType::READ_COLOR, nullptr},      // One colour reading (~0.9 s)
};
constexpr uint8_t BUTTON_MODE_COUNT = sizeof(BUTTON_MODES) / sizeof(BUTTON_MODES[0]);
static uint8_t g_buttonMode = 0; // Entry Button 0 starts

// Anything moving or sequencing: Button 0 then means "stop"
static bool robotBusy() {
  return currentMode != ControlMode::STOP || g_maneuver.isActive() || g_task1.active() ||
         g_task2.active() || g_task3.active() || gaitCtrl.grabBusy();
}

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
  g_task1.abort("stop");
  g_task2.abort("stop");
  g_task3.abort("stop");
  g_maneuver.stop();
  currentMode = ControlMode::STOP;
  gaitCtrl.stop();
}

void processCommand(const RobotCommand &cmd) {
  switch (cmd.type) {
  case CmdType::ACTION:
    g_task1.abort("manual command"); // Any drive command takes over from the tasks
    g_task2.abort("manual command");
    g_task3.abort("manual command");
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
        g_task1.abort("mode change");
        g_task2.abort("mode change");
        g_task3.abort("mode change");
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

  case CmdType::TASK1: // Task 1 is autonomous: it keeps running without a client
    // start_north / start_west, or *_full = Task 1 then Task 2 (start to end)
    if (strncmp(cmd.text, "start_north", 11) == 0 || strncmp(cmd.text, "start_west", 10) == 0) {
      stopAll();
      g_task1.start(cmd.text[6] == 'w' ? HEAD_W : HEAD_N, strstr(cmd.text, "_full") != nullptr);
    } else if (strcmp(cmd.text, "ball") == 0) {
      g_task1.simulateBall();
    } else {
      if (strcmp(cmd.text, "stop") != 0)
        Serial.printf("[CMD] Unknown task1 action '%s' -> stopping\n", cmd.text);
      stopAll();
    }
    break;

  case CmdType::TASK2:
  case CmdType::TASK3:
    if (strncmp(cmd.text, "start", 5) == 0) {
      // Task 3: start_red / start_blue / start_green pick BOX, plain start uses the Tasks tab
      const int8_t box = strcmp(cmd.text, "start_red") == 0     ? 0
                         : strcmp(cmd.text, "start_blue") == 0  ? 1
                         : strcmp(cmd.text, "start_green") == 0 ? 2
                                                                : -1;
      stopAll();
      if (cmd.type == CmdType::TASK2)
        g_task2.start();
      else
        g_task3.start(box);
    } else {
      if (strcmp(cmd.text, "stop") != 0)
        Serial.printf("[CMD] Unknown task action '%s' -> stopping\n", cmd.text);
      stopAll();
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
    case ControlMode::TASK1:            return "TASK 1";
    case ControlMode::TASK2:            return "TASK 2";
    case ControlMode::TASK3:            return "TASK 3";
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

  // Line 2 (large): the running mode, or while idle the mode Button 0 starts
  const bool idle = !robotBusy();
  const bool stopMode = (currentMode == ControlMode::STOP);
  const char *l2 = idle ? BUTTON_MODES[g_buttonMode].name
                   : (stopMode && g_maneuver.isActive()) ? "TURN"
                   : (stopMode && gaitCtrl.grabBusy())
                       ? (gaitCtrl.grabState == RELEASE_WAIT || gaitCtrl.grabState == RELEASE_TILT ? "RELEASE" : "GRAB")
                       : getModeDisplayStr(currentMode);

  // Line 3: button hint while idle, else yaw & body height
  char yawLine[32];
  snprintf(yawLine, sizeof(yawLine), "Yaw:%+6.1f B:%dmm", wrapDeg180(sensors.getYaw()),
           (int)gaitCtrl.bodyHeightTarget);
  if (idle)
    snprintf(l3, sizeof(l3), "B0:go B1:next %d/%d", g_buttonMode + 1, BUTTON_MODE_COUNT); // Fits 21 chars at 11/11
  else
    snprintf(l3, sizeof(l3), "%s", yawLine);

  // Line 4: Wall source/error, line error, Task 1 status, or yaw / stop hint
  if (isWallMode(currentMode)) {
    static const char *const WALL_SRC[5] = {"D", "L", "R", "D", "IMU"};
    snprintf(l4, sizeof(l4), "W:%s E:%+.1f", WALL_SRC[g_wallSource % 5], (float)g_wallErr / 10.0f);
  } else if (currentMode == ControlMode::LINE_FOLLOW || currentMode == ControlMode::LINE_FOLLOW_90) {
    snprintf(l4, sizeof(l4), "Line Err: %+dmm", (int)sensors.line.error_mm);
  } else if (currentMode == ControlMode::TASK1 || g_task1.state == Task1State::DONE ||
             g_task1.state == Task1State::FAILED) {
    // Task 1 state, last node > next node, heading (kept after DONE / FAILED)
    snprintf(l4, sizeof(l4), "%.11s %d>%d %s", g_task1.stateName(), g_task1.node,
             g_task1.targetNode(), HEADING_NAME[g_task1.heading]);
  } else if (currentMode == ControlMode::TASK2 || g_task2.state == Task2State::DONE ||
             g_task2.state == Task2State::FAILED) {
    // Task 2 state and spec step (kept after DONE / FAILED)
    snprintf(l4, sizeof(l4), "%.11s step %d", g_task2.stateName(), g_task2.step());
  } else if (currentMode == ControlMode::TASK3 || g_task3.state == Task3State::DONE ||
             g_task3.state == Task3State::FAILED) {
    snprintf(l4, sizeof(l4), "%s %u/%u B%u", g_task3.stateName(), g_task3.pc + 1, g_task3.progLen,
             g_task3.box);
  } else if (idle && BUTTON_MODES[g_buttonMode].type == CmdType::READ_COLOR) {
    // COLOR mode: last reading of both colour sensors
    static const char *const CNAME[3] = {"RED", "GREEN", "BLUE"};
    if (sensors.colorReadMs)
      snprintf(l4, sizeof(l4), "S1:%s S2:%s", CNAME[sensors.color[0].color_id % 3],
               CNAME[sensors.color[1].color_id % 3]);
    else
      snprintf(l4, sizeof(l4), "S1:-- S2:-- (B0)");
  } else if (idle) {
    snprintf(l4, sizeof(l4), "%s", yawLine);
  } else {
    snprintf(l4, sizeof(l4), "B0:stop");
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

// Button 1: select the next mode in BUTTON_MODES (shown on the OLED; only
// while idle). Button 0: start the selected mode, or stop if anything runs.
void updateButtons() {
  static bool last0 = HIGH, last1 = HIGH;
  static uint32_t press0 = 0, press1 = 0;
  const uint32_t now = millis();

  if (buttonPressed(PIN_BUTTON1, last1, press1, now)) {
    if (robotBusy()) {
      Serial.println(F("[BUTTON 1] Ignored while running (Button 0 stops)"));
    } else {
      g_buttonMode = (g_buttonMode + 1) % BUTTON_MODE_COUNT;
      Serial.printf("[BUTTON 1] Selected %s (%d/%d)\n", BUTTON_MODES[g_buttonMode].name,
                    g_buttonMode + 1, BUTTON_MODE_COUNT);
    }
  }

  if (buttonPressed(PIN_BUTTON0, last0, press0, now)) {
    if (robotBusy()) {
      Serial.println(F("[BUTTON 0] Stop"));
      queueCmd(CmdType::STOP);
    } else {
      const ButtonMode &m = BUTTON_MODES[g_buttonMode];
      Serial.printf("[BUTTON 0] Start %s\n", m.name);
      queueCmd(m.type, m.text);
    }
  }
}

// 30 Hz: line tracker (I2C1), ToF array (I2C0), on-demand color read
void updateSensors() {
  sensors.updateLine();
  sensors.updateToF();
  if (flag_readColor) {
    flag_readColor = false;
    sensors.readColor();
    showBallColorLed(gaitCtrl.ballHeld);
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

  // B. Closed-Loop Autonomous Maneuvers & Steering. Task 1 drives the
  // maneuver controller for its turns (they return to ControlMode::TASK1).
  if (g_task1.active() && currentMode != ControlMode::TASK1 && !g_maneuver.isActive())
    g_task1.abort("mode changed"); // Safety net; commands abort it explicitly
  if (g_task2.active() && currentMode != ControlMode::TASK2 && !g_maneuver.isActive())
    g_task2.abort("mode changed");
  if (g_task3.active() && currentMode != ControlMode::TASK3 && !g_maneuver.isActive())
    g_task3.abort("mode changed");
  if (g_maneuver.isActive()) {
    g_maneuver.update(sensors.line.raw_mask, sensors.getYaw());
  } else if (currentMode == ControlMode::TASK1) {
    g_task1.update();
  } else if (currentMode == ControlMode::TASK2) {
    g_task2.update();
  } else if (currentMode == ControlMode::TASK3) {
    g_task3.update();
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

  // C1. Grab, first step: small steps forward / back until the front ToF reads
  // grab_tof_mm +/- grab_tof_tol_mm (no reading = too far), then stand still
  if (gaitCtrl.grabState == GRAB_APPROACH) {
    const int d = frontToFMm();
    const float lim = g_settings.gripper.grab_tof_mm, tol = g_settings.gripper.grab_tof_tol_mm;
    const bool timedOut = millis() - gaitCtrl.grabTimerMs > GRAB_APPROACH_TIMEOUT_MS;
    float stride = 0.0f;
    if (!timedOut) {
      if (d < 0 || d > lim + tol)
        stride = 1.0f; // Too far (or nothing seen): step closer
      else if (d < lim - tol)
        stride = -1.0f; // Too close: step back
    }
    gaitCtrl.steerTarget = 0.0f;
    gaitCtrl.turnTarget = 0.0f;
    gaitCtrl.strideTarget = stride;
    gaitCtrl.liftTarget = stride != 0.0f ? 1.0f : 0.0f;
    if (stride == 0.0f && gaitCtrl.robotAtRest()) {
      Serial.printf("[GRAB] Approach %s: front ToF %d mm (target %.0f +/- %.0f)\n",
                    timedOut ? "timed out" : "done", d, lim, tol);
      gaitCtrl.approachDone();
    }
  }

  // C2. Grab: read the ball colour while standing still, then lower
  if (gaitCtrl.grabState == GRAB_COLOR) {
    rememberBallColor("Grab");
    gaitCtrl.colorRead();
  }
  if (gaitCtrl.ballReleased) { // Ball gone: colour detector LED off
    gaitCtrl.ballReleased = false;
    sensors.setColorLed(1, CRGB::Black);
    sensors.setIndicator(CRGB::Black); // Ball gone: indicator off
  }

  // D. Deferred IMU calibration: only once fully at rest in the stand pose
  // (blocks ~2.2 s; servos hold the stand pose meanwhile)
  if (g_imuCalPending && gaitCtrl.robotAtRest() && !gaitCtrl.grabBusy() &&
      gaitCtrl.poseSent) {
    g_imuCalPending = false;
    sensors.calibrateIMU(500);
  }

  // E. Task 1 state/debug to the web UI (on change, else 4 Hz running / 1 Hz idle)
  g_task1.publish();
  g_task2.publish();
  g_task3.publish();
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
    g_task1.statusDirty = g_task2.statusDirty = g_task3.statusDirty = true; // Main loop sends the task status too
    return;
  }
  if (strncmp(cmd, "task", 4) == 0 && cmd[4] >= '1' && cmd[4] <= '3' && cmd[5] == '\0') {
    static const CmdType T[] = {CmdType::TASK1, CmdType::TASK2, CmdType::TASK3};
    queueCmd(T[cmd[4] - '1'], doc["action"] | "", true);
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
    g_task1.statusDirty = g_task2.statusDirty = g_task3.statusDirty = true; // Main loop sends the task status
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