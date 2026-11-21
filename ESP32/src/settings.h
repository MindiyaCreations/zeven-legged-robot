#pragma once
// =============================================================================
//  settings.h – Persistent Robot Settings & NVS Flash Storage Manager
//  Robot: EN2533 Zeven Quadruped (ESP32-S3)
//
//  Manages runtime-tunable configurations and persists them in NVS Flash:
//    1. Gait Configuration     (Namespace: "gait_cfg")
//    2. Line Following PID     (Namespace: "line_cfg")
//    3. Wall Following PID     (Namespace: "wall_cfg")
//    4. Servo Angular Trims    (Namespace: "trims")
// =============================================================================

#include <Arduino.h>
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
    float kp;
    float ki;
    float kd;
    float max_steer;
    float speed;
    float junction_forward_mm; // Constant forward travel before 60° turn (mm)
};

struct WallSettings {
    float kp;
    float ki;
    float kd;
    float max_steer;
    float speed;
    float target_dist_mm; // Desired distance from wall (mm)
    float min_dist_mm;    // WALL_FOLLOW_MIN (mm)
    float max_dist_mm;    // WALL_FOLLOW_MAX (mm)
};

// ── ToF Calibration Offsets & LPF Alpha ──────────────────────────────────────
struct ToFSettings {
    int16_t front_offset_mm = 0; // Front ToF mounting offset in mm (-300..+300)
    int16_t left_offset_mm  = 0; // Left ToF mounting offset in mm  (-300..+300)
    int16_t right_offset_mm = 0; // Right ToF mounting offset in mm (-300..+300)
    float   lpf_alpha       = DEFAULT_TOF_LPF_ALPHA; // Low-pass filter weight (0.01..1.0)
};

// ── Gripper Calibration Settings (NVS namespace: "grip_cfg") ────────────────
struct GripperSettings {
    float home_angle    = DEFAULT_GRAB_HOME_ANGLE;   // Neutral resting angle (0..180 deg)
    float grab_angle    = DEFAULT_GRAB_ANGLE;        // Ball capture angle (0..180 deg)
    float release_angle = DEFAULT_RELEASE_ANGLE;     // Ball release angle (0..180 deg)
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

    /**
     * Load all settings from NVS Flash.
     * Falls back to FactoryDefaults if keys do not exist or are invalid (NaN).
     */
    void loadAll() {
        loadGait();
        loadLine();
        loadWall();
        loadToF();
        loadGripper();
        loadTrims();
    }

    // -------------------------------------------------------------------------
    //  1. Gait Settings
    // -------------------------------------------------------------------------
    // Bounds for every setting live in the sanitize*() functions below. They
    // run after loading from NVS and after every runtime edit (web/REST), so
    // a value behaves the same before and after a reboot.
    void sanitizeGait() {
        gait.ground_height = validateFloat(gait.ground_height, GROUND_DISTANCE_MIN, GROUND_DISTANCE_MAX, DEFAULT_GROUND_HEIGHT);
        gait.lift_height   = validateFloat(gait.lift_height,   LIFT_HEIGHT_MIN,     LIFT_HEIGHT_MAX,     DEFAULT_LIFT_HEIGHT);
        gait.stride        = validateFloat(gait.stride,        STRIDE_MIN,          STRIDE_MAX,          DEFAULT_STRIDE);
    }

    void sanitizeLine() {
        line.kp                  = validateFloat(line.kp,                  0.0f,  1.0f,   DEFAULT_LINE_KP);
        line.ki                  = validateFloat(line.ki,                  0.0f,  1.0f,   DEFAULT_LINE_KI);
        line.kd                  = validateFloat(line.kd,                  0.0f,  1.0f,   DEFAULT_LINE_KD);
        line.max_steer           = validateFloat(line.max_steer,           0.1f,  1.0f,   DEFAULT_LINE_STEER);
        line.speed               = validateFloat(line.speed,               0.05f, 1.0f,   DEFAULT_LINE_SPEED);
        line.junction_forward_mm = validateFloat(line.junction_forward_mm, 0.0f,  300.0f, DEFAULT_JUNCTION_FORWARD_MM);
    }

    void sanitizeWall() {
        wall.kp             = validateFloat(wall.kp,             0.0f,  1.0f,   DEFAULT_WALL_KP);
        wall.ki             = validateFloat(wall.ki,             0.0f,  1.0f,   DEFAULT_WALL_KI);
        wall.kd             = validateFloat(wall.kd,             0.0f,  1.0f,   DEFAULT_WALL_KD);
        wall.max_steer      = validateFloat(wall.max_steer,      0.1f,  1.0f,   DEFAULT_WALL_STEER);
        wall.speed          = validateFloat(wall.speed,          0.05f, 1.0f,   DEFAULT_WALL_SPEED);
        wall.target_dist_mm = validateFloat(wall.target_dist_mm, 30.0f, 300.0f, DEFAULT_WALL_TARGET_MM);
        wall.min_dist_mm    = validateFloat(wall.min_dist_mm,    10.0f, 300.0f, DEFAULT_WALL_FOLLOW_MIN);
        wall.max_dist_mm    = validateFloat(wall.max_dist_mm,    30.0f, 600.0f, DEFAULT_WALL_FOLLOW_MAX);
        // The valid wall window must be non-empty, else no wall is ever seen
        if (wall.max_dist_mm < wall.min_dist_mm + 10.0f) {
            wall.max_dist_mm = wall.min_dist_mm + 10.0f;
        }
    }

    void sanitizeToF() {
        tof.front_offset_mm = constrain(tof.front_offset_mm, (int16_t)-500, (int16_t)100);
        tof.left_offset_mm  = constrain(tof.left_offset_mm,  (int16_t)-300, (int16_t)300);
        tof.right_offset_mm = constrain(tof.right_offset_mm, (int16_t)-300, (int16_t)300);
        tof.lpf_alpha       = validateFloat(tof.lpf_alpha, 0.01f, 1.0f, DEFAULT_TOF_LPF_ALPHA);
    }

    void sanitizeGripper() {
        gripper.home_angle    = validateFloat(gripper.home_angle,    0.0f, 180.0f, DEFAULT_GRAB_HOME_ANGLE);
        gripper.grab_angle    = validateFloat(gripper.grab_angle,    0.0f, 180.0f, DEFAULT_GRAB_ANGLE);
        gripper.release_angle = validateFloat(gripper.release_angle, 0.0f, 180.0f, DEFAULT_RELEASE_ANGLE);
    }

    void sanitizeTrims() {
        for (int i = 0; i < 8; i++) {
            servo_trim[i] = validateFloat(servo_trim[i], -15.0f, 15.0f, 0.0f);
        }
    }

    void sanitizeAll() {
        sanitizeGait();
        sanitizeLine();
        sanitizeWall();
        sanitizeToF();
        sanitizeGripper();
        sanitizeTrims();
    }

    void loadGait() {
        Preferences prefs;
        prefs.begin("gait_cfg", true);
        gait.ground_height = prefs.getFloat("ground", DEFAULT_GROUND_HEIGHT);
        gait.lift_height   = prefs.getFloat("lift",   DEFAULT_LIFT_HEIGHT);
        gait.stride        = prefs.getFloat("stride", DEFAULT_STRIDE);
        prefs.end();
        sanitizeGait();
        Serial.printf("[SETTINGS] Gait: Height=%.1fmm, Lift=%.1fmm, Stride=%.1fmm\n",
                      gait.ground_height, gait.lift_height, gait.stride);
    }

    void saveGait() {
        Preferences prefs;
        prefs.begin("gait_cfg", false);
        prefs.putFloat("ground", gait.ground_height);
        prefs.putFloat("lift",   gait.lift_height);
        prefs.putFloat("stride", gait.stride);
        prefs.end();
        Serial.println("[SETTINGS] Gait saved to NVS.");
    }

    // -------------------------------------------------------------------------
    //  2. Line Following Settings
    // -------------------------------------------------------------------------
    void loadLine() {
        Preferences prefs;
        prefs.begin("line_cfg", true);
        line.kp                  = prefs.getFloat("kp",       DEFAULT_LINE_KP);
        line.ki                  = prefs.getFloat("ki",       DEFAULT_LINE_KI);
        line.kd                  = prefs.getFloat("kd",       DEFAULT_LINE_KD);
        line.max_steer           = prefs.getFloat("steer",    DEFAULT_LINE_STEER);
        line.speed               = prefs.getFloat("speed",    DEFAULT_LINE_SPEED);
        line.junction_forward_mm = prefs.getFloat("junc_fwd", DEFAULT_JUNCTION_FORWARD_MM);
        prefs.end();
        sanitizeLine();
        Serial.printf("[SETTINGS] Line PID: Kp=%.4f, Ki=%.4f, Kd=%.4f, Steer=%.2f, Speed=%.2f, JuncFwd=%.1fmm\n",
                      line.kp, line.ki, line.kd, line.max_steer, line.speed, line.junction_forward_mm);
    }

    void saveLine() {
        Preferences prefs;
        prefs.begin("line_cfg", false);
        prefs.putFloat("kp",       line.kp);
        prefs.putFloat("ki",       line.ki);
        prefs.putFloat("kd",       line.kd);
        prefs.putFloat("steer",    line.max_steer);
        prefs.putFloat("speed",    line.speed);
        prefs.putFloat("junc_fwd", line.junction_forward_mm);
        prefs.end();
        Serial.println("[SETTINGS] Line PID saved to NVS.");
    }

    // -------------------------------------------------------------------------
    //  3. Wall Following Settings
    // -------------------------------------------------------------------------
    void loadWall() {
        Preferences prefs;
        prefs.begin("wall_cfg", true);
        wall.kp             = prefs.getFloat("kp",       DEFAULT_WALL_KP);
        wall.ki             = prefs.getFloat("ki",       DEFAULT_WALL_KI);
        wall.kd             = prefs.getFloat("kd",       DEFAULT_WALL_KD);
        wall.max_steer      = prefs.getFloat("steer",    DEFAULT_WALL_STEER);
        wall.speed          = prefs.getFloat("speed",    DEFAULT_WALL_SPEED);
        wall.target_dist_mm = prefs.getFloat("target",   DEFAULT_WALL_TARGET_MM);
        wall.min_dist_mm    = prefs.getFloat("min_dist", DEFAULT_WALL_FOLLOW_MIN);
        wall.max_dist_mm    = prefs.getFloat("max_dist", DEFAULT_WALL_FOLLOW_MAX);
        prefs.end();
        sanitizeWall();
        Serial.printf("[SETTINGS] Wall PID: Kp=%.4f, Ki=%.4f, Kd=%.4f, Steer=%.2f, Speed=%.2f, Target=%.1f mm, Bounds=[%.1f, %.1f] mm\n",
                      wall.kp, wall.ki, wall.kd, wall.max_steer, wall.speed,
                      wall.target_dist_mm, wall.min_dist_mm, wall.max_dist_mm);
    }

    void saveWall() {
        Preferences prefs;
        prefs.begin("wall_cfg", false);
        prefs.putFloat("kp",       wall.kp);
        prefs.putFloat("ki",       wall.ki);
        prefs.putFloat("kd",       wall.kd);
        prefs.putFloat("steer",    wall.max_steer);
        prefs.putFloat("speed",    wall.speed);
        prefs.putFloat("target",   wall.target_dist_mm);
        prefs.putFloat("min_dist", wall.min_dist_mm);
        prefs.putFloat("max_dist", wall.max_dist_mm);
        prefs.end();
        Serial.println("[SETTINGS] Wall PID & Distance Bounds saved to NVS.");
    }

    // -------------------------------------------------------------------------
    //  4. ToF Distance Sensor Calibration Offsets (Front: -500 to +100mm, Sides: -300 to +300mm)
    // -------------------------------------------------------------------------
    void loadToF() {
        Preferences prefs;
        prefs.begin("tof_cfg", true);
        tof.front_offset_mm = prefs.getShort("f_off", 0);
        tof.left_offset_mm  = prefs.getShort("l_off", 0);
        tof.right_offset_mm = prefs.getShort("r_off", 0);
        tof.lpf_alpha       = prefs.getFloat("alpha", DEFAULT_TOF_LPF_ALPHA);
        prefs.end();
        sanitizeToF();
        Serial.printf("[SETTINGS] ToF: Offsets=[%+d, %+d, %+d]mm, Alpha=%.2f\n",
                      tof.front_offset_mm, tof.left_offset_mm, tof.right_offset_mm, tof.lpf_alpha);
    }

    void saveToF() {
        Preferences prefs;
        prefs.begin("tof_cfg", false);
        prefs.putShort("f_off", tof.front_offset_mm);
        prefs.putShort("l_off", tof.left_offset_mm);
        prefs.putShort("r_off", tof.right_offset_mm);
        prefs.putFloat("alpha", tof.lpf_alpha);
        prefs.end();
        Serial.println("[SETTINGS] ToF Offsets & LPF saved to NVS.");
    }

    // -------------------------------------------------------------------------
    //  5. Gripper Angles Settings
    // -------------------------------------------------------------------------
    void loadGripper() {
        Preferences prefs;
        prefs.begin("grip_cfg", true);
        gripper.home_angle    = prefs.getFloat("home",    DEFAULT_GRAB_HOME_ANGLE);
        gripper.grab_angle    = prefs.getFloat("grab",    DEFAULT_GRAB_ANGLE);
        gripper.release_angle = prefs.getFloat("release", DEFAULT_RELEASE_ANGLE);
        prefs.end();
        sanitizeGripper();
        Serial.printf("[SETTINGS] Gripper: Home=%.1f deg, Grab=%.1f deg, Release=%.1f deg\n",
                      gripper.home_angle, gripper.grab_angle, gripper.release_angle);
    }

    void saveGripper() {
        Preferences prefs;
        prefs.begin("grip_cfg", false);
        prefs.putFloat("home",    gripper.home_angle);
        prefs.putFloat("grab",    gripper.grab_angle);
        prefs.putFloat("release", gripper.release_angle);
        prefs.end();
        Serial.println("[SETTINGS] Gripper angles saved to NVS.");
    }

    // -------------------------------------------------------------------------
    //  6. Servo Trims Settings
    // -------------------------------------------------------------------------
    void loadTrims() {
        Preferences prefs;
        prefs.begin("trims", true);
        for (int i = 0; i < 8; i++) {
            char k[8];
            snprintf(k, sizeof(k), "t%d", i);
            servo_trim[i] = prefs.getFloat(k, 0.0f);
        }
        prefs.end();
        sanitizeTrims();
        Serial.printf("[SETTINGS] Trims: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f]\n",
                      servo_trim[0], servo_trim[1], servo_trim[2], servo_trim[3],
                      servo_trim[4], servo_trim[5], servo_trim[6], servo_trim[7]);
    }

    void saveTrims() {
        Preferences prefs;
        prefs.begin("trims", false);
        for (int i = 0; i < 8; i++) {
            char k[8];
            snprintf(k, sizeof(k), "t%d", i);
            prefs.putFloat(k, servo_trim[i]);
        }
        prefs.end();
        Serial.println("[SETTINGS] Trims saved to NVS.");
    }

    // -------------------------------------------------------------------------
    //  7. Reset Everything to Factory Defaults
    // -------------------------------------------------------------------------
    void resetToFactory() {
        gait.ground_height = DEFAULT_GROUND_HEIGHT;
        gait.lift_height   = DEFAULT_LIFT_HEIGHT;
        gait.stride        = DEFAULT_STRIDE;

        line.kp                  = DEFAULT_LINE_KP;
        line.ki                  = DEFAULT_LINE_KI;
        line.kd                  = DEFAULT_LINE_KD;
        line.max_steer           = DEFAULT_LINE_STEER;
        line.speed               = DEFAULT_LINE_SPEED;
        line.junction_forward_mm = DEFAULT_JUNCTION_FORWARD_MM;

        wall.kp             = DEFAULT_WALL_KP;
        wall.ki             = DEFAULT_WALL_KI;
        wall.kd             = DEFAULT_WALL_KD;
        wall.max_steer      = DEFAULT_WALL_STEER;
        wall.speed          = DEFAULT_WALL_SPEED;
        wall.target_dist_mm = DEFAULT_WALL_TARGET_MM;
        wall.min_dist_mm    = DEFAULT_WALL_FOLLOW_MIN;
        wall.max_dist_mm    = DEFAULT_WALL_FOLLOW_MAX;

        tof.front_offset_mm = 0;
        tof.left_offset_mm  = 0;
        tof.right_offset_mm = 0;
        tof.lpf_alpha       = DEFAULT_TOF_LPF_ALPHA;

        gripper.home_angle    = DEFAULT_GRAB_HOME_ANGLE;
        gripper.grab_angle    = DEFAULT_GRAB_ANGLE;
        gripper.release_angle = DEFAULT_RELEASE_ANGLE;

        for (int i = 0; i < 8; i++) {
            servo_trim[i] = 0.0f;
        }

        saveGait();
        saveLine();
        saveWall();
        saveToF();
        saveGripper();
        saveTrims();
        Serial.println("[SETTINGS] Reset to Factory Defaults and saved to NVS.");
    }

    void saveAll() {
        saveGait();
        saveLine();
        saveWall();
        saveToF();
        saveGripper();
        saveTrims();
        Serial.println("[SETTINGS] All settings saved to NVS.");
    }

private:
    static float validateFloat(float val, float minVal, float maxVal, float fallback) {
        if (isnan(val) || isinf(val)) return fallback;
        if (val < minVal) return minVal;
        if (val > maxVal) return maxVal;
        return val;
    }
};

// Global instance accessible throughout the firmware
inline RobotSettings g_settings;
