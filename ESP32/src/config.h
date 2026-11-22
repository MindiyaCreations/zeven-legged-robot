#pragma once
// =============================================================================
//  config.h – System Configuration, Pinout & Defaults for EN2533 Zeven
//  Target: ESP32-S3 (Dual-Core Xtensa LX7)
// =============================================================================

#include <Arduino.h>

// =============================================================================
//  1. Wi-Fi & Web Server Settings
// =============================================================================
#define WIFI_SSID "YOUR_WIFI_SSID"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#define WEB_PORT      80
constexpr uint16_t TELEMETRY_UDP_PORT = 8888; // Port for high-speed UDP telemetry streaming

// =============================================================================
//  2. System Timing (Single-Loop Cooperative Executive)
// =============================================================================
constexpr uint32_t IMU_LOOP_HZ          = 500;                      // 500 Hz IMU acquisition & Kalman filter
constexpr uint32_t IMU_LOOP_US          = 1000000 / IMU_LOOP_HZ;    // 2,000 µs (2 ms)

constexpr uint32_t CONTROL_LOOP_HZ      = 50;                       // 50 Hz Servo motors & gait kinematics
constexpr uint32_t CONTROL_LOOP_US      = 1000000 / CONTROL_LOOP_HZ; // 20,000 µs (20 ms)
constexpr uint32_t CONTROL_LOOP_MS      = 1000 / CONTROL_LOOP_HZ;   // 20 ms

constexpr uint32_t SENSOR_LOOP_HZ       = 30;                       // 30 Hz Line tracker & ToF sensors
constexpr uint32_t SENSOR_LOOP_US       = 1000000 / SENSOR_LOOP_HZ; // 33,333 µs (33.3 ms)

constexpr uint32_t TELEMETRY_HZ         = 10;                       // 10 Hz telemetry push
constexpr uint32_t TELEMETRY_US         = 1000000 / TELEMETRY_HZ;   // 100,000 µs (100 ms)
constexpr uint32_t CMD_TIMEOUT_MS       = 500;                      // Failsafe stop timeout

// =============================================================================
//  3. Servo Motors (Direct ESP32-S3 LEDC PWM Timing)
// =============================================================================
// 8 Leg Joint Pins:
// Index: 0=FL1, 1=FL2, 2=RL1, 3=RL2, 4=FR1, 5=FR2, 6=RR1, 7=RR2
constexpr uint8_t SERVO_PIN[8] = {
    6,  // CH 0: Front-Left Motor 1  (Front link)
    5,  // CH 1: Front-Left Motor 2  (Rear link)
    7,  // CH 2: Rear-Left Motor 1   (Front link)
    17, // CH 3: Rear-Left Motor 2   (Rear link)
    2,  // CH 4: Front-Right Motor 1 (Front link)
    1,  // CH 5: Front-Right Motor 2 (Rear link)
    48, // CH 6: Rear-Right Motor 1  (Front link)
    47  // CH 7: Rear-Right Motor 2  (Rear link)
};

constexpr uint8_t GRAB_SERVO_PIN  = 4;   // Channel 8: Ball Gripper Mechanism
constexpr uint8_t EXTRA_SERVO_PIN = 41;  // Channel 9: Auxiliary Servo

// PWM Timing Specification (50 Hz RC Servos)
constexpr uint32_t SERVO_PWM_FREQ = 50;   // 50 Hz
constexpr uint32_t SERVO_MIN_US   = 500;  // 0 deg full CCW (1500 us = 90 deg neutral)
constexpr uint32_t SERVO_MAX_US   = 2500; // 180 deg full CW

// =============================================================================
//  4. 5-Bar Linkage Robot Geometry (mm)
// =============================================================================
constexpr float ARM_UPPER        = 70.0f;  // Proximal link length (motor -> elbow)
constexpr float ARM_LOWER        = 112.0f; // Distal link length (elbow -> foot)
constexpr float HALF_MOTOR_DIST  = 12.0f;  // Half motor separation (base = 24mm)

// Motion Slew Rate Limits
constexpr float    MAX_SERVO_DEG_PER_MS = 0.40f; // 400 deg/s slew rate limit

// Kinematic Bounds & Constraints (for runtime validation)
constexpr float GROUND_DISTANCE_MIN     = 50.0f;
constexpr float GROUND_DISTANCE_MAX     = 150.0f;
constexpr float LIFT_HEIGHT_MIN         = 10.0f;
constexpr float LIFT_HEIGHT_MAX         = 60.0f;
constexpr float STRIDE_MIN              = 50.0f;
constexpr float STRIDE_MAX              = 150.0f;

// =============================================================================
//  5. Dual I2C Bus & Sensor Pinout
// =============================================================================
// ----------------- I2C Bus 0 (IMU & 3x Distance ToF & OLED) -----------------
constexpr uint8_t I2C0_SDA = 8;
constexpr uint8_t I2C0_SCL = 18;

// I2C OLED Display (SSD1306 128x64 / 128x32 on I2C0)
constexpr uint8_t OLED_I2C_ADDR = 0x3C;
constexpr uint8_t OLED_WIDTH    = 128;
constexpr uint8_t OLED_HEIGHT   = 64;

// Physical Buttons (Active LOW with internal pull-up)
constexpr uint8_t PIN_BUTTON0 = 40; // Button 0: start the selected mode / stop when running
constexpr uint8_t PIN_BUTTON1 = 39; // Button 1: select the next mode (BUTTON_MODES in main.cpp)

// Bosch BMI160 6-Axis IMU
constexpr uint8_t BMI160_ADDR = 0x68;
constexpr uint32_t I2C_POWERUP_DELAY_MS = 200; // Wait after starting the I2C buses before the first device access
constexpr uint8_t  IMU_INIT_TRIES       = 10;  // BMI160 probe attempts ...
constexpr uint32_t IMU_INIT_RETRY_MS    = 100; // ... this far apart (~1 s in total)

// 3x VL53L0X Laser ToF Sensors
constexpr uint8_t TOF_FRONT_ADDR = 0x32; // Front ToF (readdressed from default 0x29)
constexpr uint8_t PIN_TOFL_XSHUT = 13;   // Left ToF XSHUT pin
constexpr uint8_t TOFL_ADDR      = 0x31; // Left ToF remapped address
constexpr uint8_t PIN_TOFR_XSHUT = 14;   // Right ToF XSHUT pin
constexpr uint8_t TOFR_ADDR      = 0x30; // Right ToF remapped address
constexpr float   DEFAULT_TOF_LPF_ALPHA = 0.40f; // Low-pass filter factor (0.05=max smooth, 1.0=raw)
constexpr uint32_t TOF_BOOT_DELAY_MS = 2000; // Wait before initialising each ToF (after XSHUT HIGH; front: after the reset hold)
constexpr uint32_t TOF_INIT_GAP_MS   = 2000; // Pause between one ToF's set-up and switching on the next
constexpr uint8_t  TOF_INIT_TRIES    = 3;    // Init attempts per ToF ...
constexpr uint32_t TOF_RETRY_MS      = 200;  // ... this far apart

// ----------------- I2C Bus 1 (Line Tracker) -------------------------
constexpr uint8_t I2C1_SDA = 16;
constexpr uint8_t I2C1_SCL = 15;
constexpr uint8_t YAHBOOM_I2C_ADDR = 0x12;
constexpr uint8_t YAHBOOM_REG_ADDR = 0x30;
constexpr uint8_t LINE_MAX_SENSORS = 3;         // A plain line covers up to this many adjacent sensors
constexpr uint8_t JUNCTION_CONFIRM_SAMPLES = 3; // Consecutive line samples (~33 ms each) before a junction triggers a turn

// =============================================================================
//  6. Optical Color Sensors, Indicator LED & Buzzer
// =============================================================================
// Dual Reflective Color Units (LDR + WS2812B)
constexpr uint8_t PIN_COL1_LDR    = 9;   // Sensor 1 LDR (ADC1_CH8)
constexpr uint8_t PIN_COL1_WS2812 = 11;  // Sensor 1 WS2812B Data In
constexpr uint8_t PIN_COL2_LDR    = 10;  // Sensor 2 LDR (ADC1_CH9)
constexpr uint8_t PIN_COL2_WS2812 = 3;   // Sensor 2 WS2812B Data In

// System Status Indicator WS2812B (RGB LED on GPIO 42)
constexpr uint8_t PIN_INDICATOR_WS2812 = 42;

// Active Buzzer
constexpr uint8_t BUZZER_PIN      = 38;

// =============================================================================
//  7. Default Parameters (Fallback when NVS / Flash is uninitialized)
// =============================================================================
// ── Gait Profile (mm) ────────────────────────────────────────────────────────
constexpr float DEFAULT_GROUND_HEIGHT = 100.0f; // Standing body height (Cy)
constexpr float DEFAULT_LIFT_HEIGHT   = 30.0f;  // Swing foot peak clearance
constexpr float DEFAULT_STRIDE        = 75.0f;  // Forward step length

// ── Line Following PID & Speed ───────────────────────────────────────────────
constexpr float DEFAULT_LINE_KP       = 0.0256f;
constexpr float DEFAULT_LINE_KI       = 0.0072f;
constexpr float DEFAULT_LINE_KD       = 0.0017f;
constexpr float DEFAULT_LINE_STEER    = 0.6226f;
constexpr float DEFAULT_LINE_SPEED    = 0.25f;
constexpr float DEFAULT_JUNCTION_FORWARD_MM = 35.0f; // Constant forward distance before 60° turn (mm)

// ── Autonomous IMU-Measured Turning Angles (deg) ─────────────────────────────
constexpr float IMU_TURN_LEFT_90_DEG        = 90.0f; // Turn Left angle from IMU (deg)
constexpr float IMU_TURN_RIGHT_90_DEG       = 90.0f; // Turn Right angle from IMU (deg)
constexpr float IMU_TURN_LINE_PRE_DEG       = 60.0f; // Pre-turn angle before line acquisition (deg)
constexpr float IMU_UTURN_DEG               = 180.0f;// Standalone U-Turn angle from IMU (deg)
constexpr float IMU_UTURN_LINE_PRE_DEG      = 120.0f;// U-Turn line pre-turn angle before line acquisition (deg)
constexpr uint32_t IMU_TURN_TIMEOUT_MS_PER_90 = 8000; // Give up on an IMU turn after this per 90° (never under 8 s)

// ── Task 1: Grid Navigation (3x3 nodes, 25 cm apart; routes in task1_routes.h) ─
constexpr bool     TASK1_GRAB_BALL            = false;  // false: blink the indicator red instead of the grab sequence
constexpr uint32_t TASK1_BALL_SIGNAL_MS       = 3000;   // Red blink time when TASK1_GRAB_BALL is false
constexpr float    DEFAULT_TASK1_REVERSE_BALL_GRAB_CM = 10.0f; // Back-off after the ball (Tasks tab, 0-100 cm)
constexpr uint16_t TASK1_BALL_DETECT_MM       = 80;     // Front ToF at/below this on a leg = ball holder ahead (TUNE)
constexpr uint8_t  TASK1_BALL_CONFIRM_SAMPLES = 3;      // Consecutive front ToF samples needed (~100 ms)
constexpr float    TASK1_NODE_BLANK_MM        = 100.0f; // Ignore junctions this far after leaving a node
constexpr float    TASK1_SQUARE_LEG1_MM       = 125.0f; // Node 8 -> along the line (half of the 25 cm square)
constexpr float    TASK1_SQUARE_LEG2_MM       = 125.0f; // After the 90° turn -> into the square centre
constexpr uint32_t TASK1_SEEK_LINE_TIMEOUT_MS = 10000;  // Start: fail if no line is found
constexpr uint32_t TASK1_LEG_TIMEOUT_MS       = 15000;  // Fail if the next node is not reached
constexpr uint32_t TASK1_STEP_TIMEOUT_MS      = 20000;  // Fail if a grab / reverse / square step stalls
constexpr bool     TASK1_CHAIN_TASK2          = false;  // true: start Task 2 as soon as Task 1 is done

// ── Task 2: wall follow -> push the box past the left opening -> back to its
//    middle -> turn left -> line ──────────────────────────────────────────────
constexpr uint16_t FRONT_OBJECT_DETECT_MM     = 150;    // Step 1: box ahead at/below this (front ToF, TUNE)
constexpr float    DEFAULT_TASK2_MIN_GAP_CM   = 15.0f;  // Step 2: no left wall for at least this = the opening (TASK2_MIN_GAP, Tasks tab)
constexpr float    TASK2_LEFT_WALL_MM         = 10.0f;  // Step 2: wall present again for this = its far edge (1 cm)
constexpr float    DEFAULT_TASK2_BACK_TRIM_CM = 0.0f;   // Step 3: added to the back-up to the middle (TASK2_BACK_DIS, Tasks tab)
constexpr uint32_t TASK2_STEP_TIMEOUT_MS      = 30000;  // Fail if a wall-follow / back-up step does not finish

// ── Task 3: colour stations (red, blue, green) and ball placing ─────────────
constexpr float    DEFAULT_TASK3_PLACE_BACK_CM = 10.0f; // Back after the ball drop (TASK3_BALL_PLACE_BACK_DIS, Tasks tab 0-100 cm)
constexpr float    DEFAULT_TASK3_COLOR_FWD_CM  = 10.0f; // Forward past the T before reading (TASK3_DETECT_COLOR_FRONT_DIS, 0-100 cm)
constexpr float    DEFAULT_TASK3_BOX           = 0.0f;  // Station that gets the ball (BOX: 0 red, 1 blue, 2 green; Tasks tab)
constexpr uint32_t TASK3_BALL_DROP_MS          = 3000;  // Ball drop placeholder: green blink time
constexpr uint32_t TASK3_COLOR_SHOW_MS         = 3000;  // Indicator shows the colour read for this long
constexpr float    DEFAULT_TASK3_READ_HEIGHT   = 80.0f; // Body height while reading the colour (mm, Tasks tab)
constexpr float    DEFAULT_TASK3_PRE_TURN_CM   = 10.0f; // Forward after the colour read, before the left turn (cm, Tasks tab)
constexpr float    DEFAULT_TASK3_RELEASE_FWD_CM = 5.0f; // Forward from where both walls appear to the release (cm, Tasks tab)
constexpr float    DEFAULT_TASK3_END_FWD_CM    = 10.0f; // Forward after the last T, before the final stop (cm, Tasks tab)
constexpr float    TASK3_JUNCTION_BLANK_MM     = 100.0f; // Ignore junctions this far after a turn
constexpr uint32_t TASK3_STEP_TIMEOUT_MS       = 30000; // Fail if a step does not finish

// ── Wall Following PID & Speed ───────────────────────────────────────────────
constexpr float DEFAULT_WALL_FOLLOW_MIN = 40.0f;  // Minimum valid wall distance (WALL_FOLLOW_MIN, mm)
constexpr float DEFAULT_WALL_FOLLOW_MAX = 220.0f; // Maximum valid wall distance (WALL_FOLLOW_MAX, mm)
constexpr float DEFAULT_WALL_SIZE_MM    = 240.0f; // Wall size: left + right ToF distance when centred (mm); one-wall target = half
constexpr float DEFAULT_WALL_KP         = 0.0150f;
constexpr float DEFAULT_WALL_KI         = 0.0000f;
constexpr float DEFAULT_WALL_KD         = 0.0020f;
constexpr float DEFAULT_WALL_STEER      = 0.5000f;
constexpr float DEFAULT_WALL_SPEED      = 0.20f;
constexpr float WALL_IMU_KP             = 0.035f; // Heading hold proportional gain when both walls absent

// ── Gripper & Ball Mechanism Defaults (deg & mm) ─────────────────────────────
constexpr float DEFAULT_GRAB_HOME_ANGLE    = 75.0f; // Neutral resting angle (deg)
constexpr float DEFAULT_GRAB_ANGLE         = 20.0f; // Ball capture angle (deg)
constexpr float DEFAULT_RELEASE_ANGLE      = 140.0f;// Ball release angle (deg)
constexpr float DEFAULT_GRAB_HEIGHT        = 65.0f; // Body (robot) height while grabbing (mm, Gripper tab)
constexpr float DEFAULT_GRAB_WALK          = 5.0f;  // Forward walk while low to grab (mm, Gripper tab)
constexpr float DEFAULT_RELEASE_FRONT_H    = 75.0f; // Front leg height during release (mm, Gripper tab)
constexpr float DEFAULT_RELEASE_BACK_H     = 125.0f;// Back leg height during release (mm, Gripper tab)
constexpr float DEFAULT_GRAB_TIME          = 2.0f;  // How long the gripper takes to close (s, Gripper tab)
constexpr float DEFAULT_GRAB_TOF_MM        = 40.0f; // Grab approach: front ToF distance to stop at (mm, Gripper tab)
constexpr float DEFAULT_GRAB_TOF_TOL_MM    = 5.0f;  // Grab approach: +/- tolerance on that distance (mm, Gripper tab)
constexpr uint32_t GRAB_APPROACH_TIMEOUT_MS = 10000; // Grab approach gives up (and grabs anyway) after this
constexpr float DEFAULT_RELEASE_TIME       = 2.0f;  // How long the gripper takes to open (s, Gripper tab)

