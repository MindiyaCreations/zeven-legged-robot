#pragma once
// =============================================================================
//  settings.h – Persistent Robot Settings & NVS Flash Storage Manager
//  Robot: EN2533 Zeven Quadruped (ESP32-S3)
//
//  Runtime-tunable settings in seven groups, each one NVS namespace and one
//  JSON object. A single field table (RobotSettings::forEach) lists every
//  setting's NVS key, JSON key, default and valid range; it drives loading,
//  saving, factory reset, bounds checking and JSON input/output.
// =============================================================================

#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <cmath>
#include "config.h"

// -----------------------------------------------------------------------------
//  Settings Data Structures
// -----------------------------------------------------------------------------
struct GaitSettings {
    float ground_height; // Standing body height (Cy, mm)
    float lift_height;   // Swing foot apex lift (mm)
    float stride;        // Step length (mm)
};

struct LineSettings {
    float kp, ki, kd;
    float max_steer;
    float speed;
    float junction_forward_mm; // Constant forward travel before 60° turn (mm)
};

struct WallSettings {
    float kp, ki, kd;
    float max_steer;
    float speed;
    float wall_size_mm;   // Wall size (corridor width as left + right ToF distance, mm).
                          // Following one wall, the target is wall_size_mm / 2 (centre).
    float min_dist_mm;    // WALL_FOLLOW_MIN (mm)
    float max_dist_mm;    // WALL_FOLLOW_MAX (mm)
};

struct ToFSettings {
    int16_t front_offset_mm; // Front ToF mounting offset (mm)
    int16_t left_offset_mm;  // Left ToF mounting offset (mm)
    int16_t right_offset_mm; // Right ToF mounting offset (mm)
    float   lpf_alpha;       // Low-pass filter weight (0.01..1.0)
};

struct GripperSettings {
    float home_angle;    // Neutral resting angle (deg)
    float grab_angle;    // Ball capture angle (deg)
    float release_angle; // Ball release angle (deg)
    float grab_height;   // Grab: total robot (body) height while grabbing (mm)
    float grab_walk;     // Grab: forward movement while low (mm)
    float release_front; // Release: front leg height (mm)
    float release_back;  // Release: back leg height (mm)
    float grab_time;     // Grab: how long the gripper takes to close (s; sets its speed)
    float grab_tof_mm;   // Grab: step until the front ToF reads this ...
    float grab_tof_tol_mm; // ... within +/- this (mm)
    float release_time;  // Release: how long the gripper takes to open (s; sets its speed)
};

// Task-specific constants (web UI "Tasks" tab), prefixed by task number
struct TaskSettings {
    float t1_reverse_cm;   // Task 1: back off this far after the ball (TASK1_REVERSE_BALL_GRAB, cm)
    float t2_min_gap_cm;   // Task 2: no left wall for at least this = the opening (TASK2_MIN_GAP, cm)
    float t2_back_trim_cm; // Task 2: added to the back-up to the opening's middle; corrects for
                           // where the left ToF sits vs the turning point (TASK2_BACK_DIS, cm, +/-)
    float t3_place_back_cm; // Task 3: back after the ball drop (TASK3_BALL_PLACE_BACK_DIS, cm)
    float t3_color_fwd_cm;  // Task 3: forward past the T before the colour read (TASK3_DETECT_COLOR_FRONT_DIS, cm)
    float t3_box;           // Task 3: station that gets the ball (BOX: 0 red, 1 blue, 2 green)
    float t3_read_height;   // Task 3: body height while reading the colour (mm)
    float t3_pre_turn_cm;   // Task 3: forward after the colour read, before the left turn (cm)
    float t3_release_fwd_cm; // Task 3: forward from where both walls appear to the release (cm)
    float t3_end_fwd_cm;    // Task 3: forward after the last T, before the final stop (cm)
};

enum class SettingsGroup : uint8_t { GAIT, LINE, WALL, TOF, GRIPPER, TRIMS, TASK };
constexpr SettingsGroup ALL_SETTINGS_GROUPS[] = {SettingsGroup::GAIT, SettingsGroup::LINE,
                                                 SettingsGroup::WALL, SettingsGroup::TOF,
                                                 SettingsGroup::GRIPPER, SettingsGroup::TRIMS,
                                                 SettingsGroup::TASK};

// NVS namespace and JSON object name of each group (indexed by SettingsGroup)
constexpr const char *SETTINGS_NVS_NS[]    = {"gait_cfg", "line_cfg", "wall_cfg", "tof_cfg", "grip_cfg", "trims", "task_cfg"};
constexpr const char *SETTINGS_JSON_NAME[] = {"gait", "line", "wall", "tof", "gripper", "trims", "task"};
static_assert(sizeof(SETTINGS_NVS_NS) / sizeof(SETTINGS_NVS_NS[0]) == sizeof(ALL_SETTINGS_GROUPS) / sizeof(ALL_SETTINGS_GROUPS[0]) &&
              sizeof(SETTINGS_JSON_NAME) / sizeof(SETTINGS_JSON_NAME[0]) == sizeof(ALL_SETTINGS_GROUPS) / sizeof(ALL_SETTINGS_GROUPS[0]),
              "one NVS namespace and JSON name per settings group");

// One setting: where it lives (float or int16), its keys, default and range
struct SettingField {
    SettingsGroup group;
    const char *nvsKey;
    const char *jsonKey; // nullptr: not a key of the group's JSON object (trims are an array)
    float      *f;       // exactly one of f / s is set
    int16_t    *s;
    float def, lo, hi;
};

// -----------------------------------------------------------------------------
//  Master Robot Settings Class
// -----------------------------------------------------------------------------
class RobotSettings {
public:
    GaitSettings    gait;
    LineSettings    line;
    WallSettings    wall;
    ToFSettings     tof;
    GripperSettings gripper;
    float           servo_trim[8];
    TaskSettings    task;

    // Load one group from NVS (missing keys -> defaults), then bounds-check it
    void load(SettingsGroup g) {
        Preferences prefs;
        prefs.begin(ns(g), true);
        forEach(g, [&](const SettingField &f) {
            if (f.s) *f.s = prefs.getShort(f.nvsKey, (int16_t)f.def);
            else     *f.f = prefs.getFloat(f.nvsKey, f.def);
        });
        prefs.end();
        sanitize(g);
        Serial.printf("[SETTINGS] %s:", SETTINGS_JSON_NAME[(int)g]);
        forEach(g, [](const SettingField &f) {
            Serial.printf(" %s=%.4g", f.nvsKey, f.s ? (double)*f.s : (double)*f.f);
        });
        Serial.println();
    }

    void save(SettingsGroup g) {
        Preferences prefs;
        prefs.begin(ns(g), false);
        forEach(g, [&](const SettingField &f) {
            if (f.s) prefs.putShort(f.nvsKey, *f.s);
            else     prefs.putFloat(f.nvsKey, *f.f);
        });
        prefs.end();
        Serial.printf("[SETTINGS] %s saved to NVS.\n", SETTINGS_JSON_NAME[(int)g]);
    }

    // Clamp a group to its valid ranges (NaN/inf -> default). Runs after every
    // load and runtime edit, so a value behaves the same before and after reboot.
    void sanitize(SettingsGroup g) {
        forEach(g, [](const SettingField &f) {
            if (f.s) {
                *f.s = (int16_t)constrain(*f.s, (int16_t)f.lo, (int16_t)f.hi);
            } else if (isnan(*f.f) || isinf(*f.f)) {
                *f.f = f.def;
            } else {
                *f.f = constrain(*f.f, f.lo, f.hi);
            }
        });
        // The valid wall window must be non-empty, else no wall is ever seen
        if (g == SettingsGroup::WALL && wall.max_dist_mm < wall.min_dist_mm + 10.0f) {
            wall.max_dist_mm = wall.min_dist_mm + 10.0f;
        }
    }

    // Write a group's values into a JSON object (not used for trims)
    void toJson(SettingsGroup g, JsonObject obj) {
        forEach(g, [&](const SettingField &f) {
            if (!f.jsonKey) return;
            if (f.s) obj[f.jsonKey] = *f.s;
            else     obj[f.jsonKey] = *f.f;
        });
    }

    // Copy the fields present in a JSON object into a group (JSON key, or the
    // NVS key as a legacy alias), then bounds-check the group
    void fromJson(SettingsGroup g, JsonVariantConst obj) {
        forEach(g, [&](const SettingField &f) {
            const char *key = (f.jsonKey && !obj[f.jsonKey].isNull()) ? f.jsonKey
                              : !obj[f.nvsKey].isNull()                ? f.nvsKey
                                                                       : nullptr;
            if (!key) return;
            if (f.s) *f.s = (int16_t)constrain(obj[key].as<int>(), -32768, 32767);
            else     *f.f = obj[key].as<float>();
        });
        sanitize(g);
    }

    void loadAll() { for (SettingsGroup g : ALL_SETTINGS_GROUPS) load(g); }
    void saveAll() { for (SettingsGroup g : ALL_SETTINGS_GROUPS) save(g); }

    void resetToFactory() {
        for (SettingsGroup g : ALL_SETTINGS_GROUPS) {
            forEach(g, [](const SettingField &f) {
                if (f.s) *f.s = (int16_t)f.def;
                else     *f.f = f.def;
            });
        }
        saveAll();
        Serial.println("[SETTINGS] Reset to Factory Defaults and saved to NVS.");
    }

private:
    static const char *ns(SettingsGroup g) { return SETTINGS_NVS_NS[(int)g]; }

    // The field table: every setting's group, NVS key, JSON key, storage,
    // default and valid range
    template <typename Fn> void forEach(SettingsGroup g, Fn fn) {
        using G = SettingsGroup;
        const SettingField fields[] = {
            {G::GAIT, "ground",   "ground",              &gait.ground_height,       nullptr, DEFAULT_GROUND_HEIGHT,       GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX},
            {G::GAIT, "lift",     "lift",                &gait.lift_height,         nullptr, DEFAULT_LIFT_HEIGHT,         LIFT_HEIGHT_MIN,     LIFT_HEIGHT_MAX},
            {G::GAIT, "stride",   "stride",              &gait.stride,              nullptr, DEFAULT_STRIDE,              STRIDE_MIN,          STRIDE_MAX},

            {G::LINE, "kp",       "kp",                  &line.kp,                  nullptr, DEFAULT_LINE_KP,             0.0f,   1.0f},
            {G::LINE, "ki",       "ki",                  &line.ki,                  nullptr, DEFAULT_LINE_KI,             0.0f,   1.0f},
            {G::LINE, "kd",       "kd",                  &line.kd,                  nullptr, DEFAULT_LINE_KD,             0.0f,   1.0f},
            {G::LINE, "steer",    "max_steer",           &line.max_steer,           nullptr, DEFAULT_LINE_STEER,          0.1f,   1.0f},
            {G::LINE, "speed",    "speed",               &line.speed,               nullptr, DEFAULT_LINE_SPEED,          0.05f,  1.0f},
            {G::LINE, "junc_fwd", "junction_forward_mm", &line.junction_forward_mm, nullptr, DEFAULT_JUNCTION_FORWARD_MM, 0.0f,   300.0f},

            {G::WALL, "kp",       "kp",                  &wall.kp,                  nullptr, DEFAULT_WALL_KP,             0.0f,   1.0f},
            {G::WALL, "ki",       "ki",                  &wall.ki,                  nullptr, DEFAULT_WALL_KI,             0.0f,   1.0f},
            {G::WALL, "kd",       "kd",                  &wall.kd,                  nullptr, DEFAULT_WALL_KD,             0.0f,   1.0f},
            {G::WALL, "steer",    "max_steer",           &wall.max_steer,           nullptr, DEFAULT_WALL_STEER,          0.1f,   1.0f},
            {G::WALL, "speed",    "speed",               &wall.speed,               nullptr, DEFAULT_WALL_SPEED,          0.05f,  1.0f},
            {G::WALL, "wall_size", "wall_size",          &wall.wall_size_mm,        nullptr, DEFAULT_WALL_SIZE_MM,        60.0f,  600.0f},
            {G::WALL, "min_dist", "min_dist",            &wall.min_dist_mm,         nullptr, DEFAULT_WALL_FOLLOW_MIN,     10.0f,  300.0f},
            {G::WALL, "max_dist", "max_dist",            &wall.max_dist_mm,         nullptr, DEFAULT_WALL_FOLLOW_MAX,     30.0f,  600.0f},

            {G::TOF,  "f_off",    "front_offset",        nullptr, &tof.front_offset_mm,      0.0f,                        -500.0f, 100.0f},
            {G::TOF,  "l_off",    "left_offset",         nullptr, &tof.left_offset_mm,       0.0f,                        -300.0f, 300.0f},
            {G::TOF,  "r_off",    "right_offset",        nullptr, &tof.right_offset_mm,      0.0f,                        -300.0f, 300.0f},
            {G::TOF,  "alpha",    "lpf_alpha",           &tof.lpf_alpha,            nullptr, DEFAULT_TOF_LPF_ALPHA,       0.01f,  1.0f},

            {G::GRIPPER, "home",    "home",              &gripper.home_angle,       nullptr, DEFAULT_GRAB_HOME_ANGLE,     0.0f,   180.0f},
            {G::GRIPPER, "grab",    "grab",              &gripper.grab_angle,       nullptr, DEFAULT_GRAB_ANGLE,          0.0f,   180.0f},
            {G::GRIPPER, "release", "release",           &gripper.release_angle,    nullptr, DEFAULT_RELEASE_ANGLE,       0.0f,   180.0f},
            {G::GRIPPER, "grab_h",  "grab_height",       &gripper.grab_height,      nullptr, DEFAULT_GRAB_HEIGHT,         GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX},
            {G::GRIPPER, "grab_fwd", "grab_walk",        &gripper.grab_walk,        nullptr, DEFAULT_GRAB_WALK,           0.0f,   100.0f},
            {G::GRIPPER, "rel_front", "release_front",   &gripper.release_front,    nullptr, DEFAULT_RELEASE_FRONT_H,     GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX},
            {G::GRIPPER, "rel_back", "release_back",     &gripper.release_back,     nullptr, DEFAULT_RELEASE_BACK_H,      GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX},
            {G::GRIPPER, "grab_t",   "grab_time",        &gripper.grab_time,        nullptr, DEFAULT_GRAB_TIME,           0.0f,   10.0f},
            {G::GRIPPER, "grab_tof", "grab_tof_mm",      &gripper.grab_tof_mm,      nullptr, DEFAULT_GRAB_TOF_MM,         10.0f,  300.0f},
            {G::GRIPPER, "grab_tol", "grab_tof_tol_mm",  &gripper.grab_tof_tol_mm,  nullptr, DEFAULT_GRAB_TOF_TOL_MM,     1.0f,   50.0f},
            {G::GRIPPER, "rel_t",    "release_time",     &gripper.release_time,     nullptr, DEFAULT_RELEASE_TIME,        0.0f,   10.0f},

            {G::TRIMS, "t0", nullptr, &servo_trim[0], nullptr, 0.0f, -15.0f, 15.0f},
            {G::TRIMS, "t1", nullptr, &servo_trim[1], nullptr, 0.0f, -15.0f, 15.0f},
            {G::TRIMS, "t2", nullptr, &servo_trim[2], nullptr, 0.0f, -15.0f, 15.0f},
            {G::TRIMS, "t3", nullptr, &servo_trim[3], nullptr, 0.0f, -15.0f, 15.0f},
            {G::TRIMS, "t4", nullptr, &servo_trim[4], nullptr, 0.0f, -15.0f, 15.0f},
            {G::TRIMS, "t5", nullptr, &servo_trim[5], nullptr, 0.0f, -15.0f, 15.0f},
            {G::TRIMS, "t6", nullptr, &servo_trim[6], nullptr, 0.0f, -15.0f, 15.0f},
            {G::TRIMS, "t7", nullptr, &servo_trim[7], nullptr, 0.0f, -15.0f, 15.0f},

            {G::TASK, "t1_rev_cm", "t1_reverse_cm",       &task.t1_reverse_cm,       nullptr, DEFAULT_TASK1_REVERSE_BALL_GRAB_CM, 0.0f, 100.0f},
            {G::TASK, "t2_gap_cm",  "t2_min_gap_cm",      &task.t2_min_gap_cm,       nullptr, DEFAULT_TASK2_MIN_GAP_CM,           1.0f, 100.0f},
            {G::TASK, "t2_trim_cm", "t2_back_trim_cm",    &task.t2_back_trim_cm,     nullptr, DEFAULT_TASK2_BACK_TRIM_CM,         -20.0f, 20.0f},
            {G::TASK, "t3_back_cm", "t3_place_back_cm",   &task.t3_place_back_cm,    nullptr, DEFAULT_TASK3_PLACE_BACK_CM,        0.0f, 100.0f},
            {G::TASK, "t3_fwd_cm",  "t3_color_fwd_cm",    &task.t3_color_fwd_cm,     nullptr, DEFAULT_TASK3_COLOR_FWD_CM,         0.0f, 100.0f},
            {G::TASK, "t3_box",     "t3_box",             &task.t3_box,              nullptr, DEFAULT_TASK3_BOX,                  0.0f, 2.0f},
            {G::TASK, "t3_read_h",  "t3_read_height",     &task.t3_read_height,      nullptr, DEFAULT_TASK3_READ_HEIGHT,          GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX},
            {G::TASK, "t3_pre_cm",  "t3_pre_turn_cm",     &task.t3_pre_turn_cm,      nullptr, DEFAULT_TASK3_PRE_TURN_CM,          0.0f, 100.0f},
            {G::TASK, "t3_rel_cm",  "t3_release_fwd_cm",  &task.t3_release_fwd_cm,   nullptr, DEFAULT_TASK3_RELEASE_FWD_CM,       0.0f, 100.0f},
            {G::TASK, "t3_end_cm",  "t3_end_fwd_cm",      &task.t3_end_fwd_cm,       nullptr, DEFAULT_TASK3_END_FWD_CM,           0.0f, 100.0f},
        };
        for (const SettingField &f : fields) {
            if (f.group == g) fn(f);
        }
    }
};

// Global instance accessible throughout the firmware
inline RobotSettings g_settings;
