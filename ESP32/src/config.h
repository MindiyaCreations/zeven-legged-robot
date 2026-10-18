#pragma once
// =============================================================================
//  config.h  –  Robot-wide constants for EN2533 Zeven Quadruped (ESP32-S3)
// =============================================================================

// -----------------------------------------------------------------------------
//  Wi-Fi credentials  (change before flashing)
// -----------------------------------------------------------------------------
#define WIFI_SSID "YOUR_WIFI_SSID"
#define WIFI_PASSWORD "Alpha3rav0"
#define WEB_PORT 80

// -----------------------------------------------------------------------------
//  Servo motor PWM  (PCA9685 I2C 16-channel 12-bit PWM Driver, 50 Hz)
//  Joint  →  PCA9685 Channel (Channels 0–7)
// -----------------------------------------------------------------------------
//   left_front_1  → PCA9685 Ch 0   (FL Motor 1 / link1)
//   left_front_2  → PCA9685 Ch 1   (FL Motor 2 / link2)
//   left_back_1   → PCA9685 Ch 2   (RL Motor 1 / link3)
//   left_back_2   → PCA9685 Ch 3   (RL Motor 2 / link4)
//   right_front_1 → PCA9685 Ch 4   (FR Motor 1 / link5)
//   right_front_2 → PCA9685 Ch 5   (FR Motor 2 / link6)
//   right_back_1  → PCA9685 Ch 6   (RR Motor 1 / link7)
//   right_back_2  → PCA9685 Ch 7   (RR Motor 2 / link8)
constexpr uint8_t PCA9685_ADDR = 0x40; // Default I2C address
constexpr uint8_t SERVO_CHANNEL[8] = {0, 1, 2, 3, 4, 5, 6, 7};
constexpr uint8_t SERVO_PIN[8] = {0, 1, 2, 3,
                                  4, 5, 6, 7}; // Alias for compatibility
constexpr uint8_t GRAB_SERVO_CHANNEL = 8;     // PCA9685 Channel 8 for Ball Grab Mechanism

constexpr uint32_t SERVO_FREQ =
    50; // Hz (50 Hz PWM standard for PCA9685 / RC servos)
constexpr uint32_t TICK_MS =
    10; // ms (100 Hz loop rate for silky smooth micro-stepping)
constexpr uint32_t SERVO_MIN_US = 500;   // µs  ← full CCW
constexpr uint32_t SERVO_MID_US = 1500;  // µs  ← centre / neutral (90 deg)
constexpr uint32_t SERVO_MAX_US = 2500;  // µs  ← full CW
constexpr float SERVO_MAX_RAD = 1.5708f; // ±π/2 rad clamp

// Servo rotation direction inversion (invert all motors)
constexpr bool INVERT_LEFT_MOTORS = false; // Invert Left motors (FL, RL)
constexpr bool INVERT_RIGHT_MOTORS =
    true; // Right motors (FR, RR) mirrored relative to left

// Joint name index (matches SERVO_CHANNEL order above)
// 0=left_front_1  1=left_front_2  2=left_back_1  3=left_back_2
// 4=right_front_1 5=right_front_2 6=right_back_1 7=right_back_2

// -----------------------------------------------------------------------------
//  I2C Sensors & Bus Configuration
// -----------------------------------------------------------------------------
// I2C bus (shared: 8-ch IR Tracker + 3× VL53L0X ToF + MPU-6050 IMU + TCS34725
// colour) FIX: GPIO19/20 are USB D-/D+ on ESP32-S3. GPIO22 does not exist on
// S3.
constexpr uint8_t I2C_SDA = 8;
constexpr uint8_t I2C_SCL = 18; // FIX: was 19 (USB D- on S3). Use GPIO8.

// 8-channel IR line sensor (I2C)
constexpr uint8_t IR_I2C_ADDR = 0x12; // I2C slave address
constexpr uint8_t IR_REG_ADDR = 0x30; // Register address returning bitmask byte

// VL53L0X XSHUT pins (to assign unique addresses)
// FIX: was {20, 21, 22}. GPIO20=USB D+ on S3; GPIO22 doesn't exist on S3.
constexpr uint8_t TOF_XSHUT[3] = {5, 6, 9};         // safe GPIO1-range pins
constexpr uint8_t TOF_ADDR[3] = {0x29, 0x30, 0x31}; // after remapping

// MPU-6050
constexpr uint8_t IMU_ADDR = 0x68;

// WS2812B + LDR Color Sensor
constexpr uint8_t COLOR_SENSOR1_LED_PIN = 15; // GPIO pin for WS2812B Data In
constexpr uint8_t WS2812_STATUS_PIN =
    48; // GPIO pin 48 for WS2812B status / indicator LED
// FIX: LDR_PIN was 11 (ADC2, conflicts with Wi-Fi). Use ADC1 pin instead.
constexpr uint8_t LDR_PIN = 16;            // GPIO4 = ADC1_CH3, Wi-Fi safe
constexpr uint32_t COLOR_HEX_R = 0xFF0000; // Red lighting hex
constexpr uint32_t COLOR_HEX_G = 0x00FF00; // Green lighting hex
constexpr uint32_t COLOR_HEX_B = 0x0000FF; // Blue lighting hex

// -----------------------------------------------------------------------------
//  Robot geometry (mm)  – must match five-bar-leg-simulator.html
// -----------------------------------------------------------------------------
// Distance from ground / standing body height (mm)
constexpr float GROUND_DISTANCE_DEFAULT =
    100.0f; // Default distance from ground (standing height)
constexpr float GROUND_DISTANCE_MIN = 50.0f;  // Minimum distance from ground
constexpr float GROUND_DISTANCE_MAX = 150.0f; // Maximum distance from ground

// Leg lifting height (swing lift) (mm)
constexpr float LIFT_HEIGHT_DEFAULT = 30.0f; // Default leg lift height (mm)
constexpr float LIFT_HEIGHT_MIN = 10.0f;     // Minimum leg lift height (mm)
constexpr float LIFT_HEIGHT_MAX = 60.0f;     // Maximum leg lift height (mm)

constexpr float GEOM_GND =
    GROUND_DISTANCE_DEFAULT; // Foot depth below motor line (Cy)
constexpr float GEOM_LIFT = LIFT_HEIGHT_DEFAULT; // Swing lift default

constexpr float STRIDE_DEFAULT = 75.0f;
constexpr float STRIDE_MIN = 50.0f;
constexpr float STRIDE_MAX = 150.0f;

// Turning stride range (inner/outer leg differential)
constexpr float TURN_STRIDE_MIN = 50.0f;
constexpr float TURN_STRIDE_MAX = 150.0f;

// -----------------------------------------------------------------------------
//  Default PID parameters (from best_pid_params.json)
// -----------------------------------------------------------------------------
constexpr float PID_KP_DEFAULT = 0.0256f;
constexpr float PID_KI_DEFAULT = 0.0072f;
constexpr float PID_KD_DEFAULT = 0.0017f;
constexpr float PID_MAX_STEERING_DEF = 0.6226f;
constexpr float PID_SPEED_DEFAULT =
    0.25f; // Reduced speed for finer delta phase micro-steps (was 0.4926f)
constexpr float MAX_DELTA_PHASE =
    0.0025f; // Max delta phase per 100Hz micro-step (~0.9 deg of gait cycle)

// -----------------------------------------------------------------------------
//  Control loop timing
// -----------------------------------------------------------------------------
constexpr uint32_t GAIT_LOOP_US = 10000; // 100 Hz gait & servo loop (10 ms)
constexpr uint32_t WS_SEND_MS =
    100; // WebSocket push rate (10 Hz - prevents TCP queue saturation)

// -----------------------------------------------------------------------------
//  Failsafe
// -----------------------------------------------------------------------------
constexpr uint32_t CMD_TIMEOUT_MS =
    500; // Stop robot if no command received within 500 ms
