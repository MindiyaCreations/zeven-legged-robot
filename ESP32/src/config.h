#pragma once
// =============================================================================
//  config.h  –  Robot-wide constants for EN2533 Zeven Quadruped (ESP32-S3)
// =============================================================================

// -----------------------------------------------------------------------------
//  Wi-Fi credentials  (change before flashing)
// -----------------------------------------------------------------------------
#define WIFI_SSID     "YOUR_SSID"
#define WIFI_PASSWORD "YOUR_PASSWORD"
#define WEB_PORT       80

// -----------------------------------------------------------------------------
//  Servo motor PWM  (ESP32 LEDC, 50 Hz)
//  Joint  →  GPIO pin   (Pins 1-8 as requested)
// -----------------------------------------------------------------------------
//   left_front_1  → pin 1   (FL Motor 1 / link1)
//   left_front_2  → pin 2   (FL Motor 2 / link2)
//   left_back_1   → pin 3   (RL Motor 1 / link3)
//   left_back_2   → pin 4   (RL Motor 2 / link4)
//   right_front_1 → pin 5   (FR Motor 1 / link5)
//   right_front_2 → pin 6   (FR Motor 2 / link6)
//   right_back_1  → pin 7   (RR Motor 1 / link7)
//   right_back_2  → pin 8   (RR Motor 2 / link8)
//   pin 9 → reserved
constexpr uint8_t SERVO_PIN[8] = {1, 2, 3, 4, 5, 6, 7, 8};

constexpr uint32_t SERVO_FREQ    = 50;      // Hz
constexpr uint32_t SERVO_RES     = 16;      // LEDC resolution bits (0-65535)
constexpr uint32_t SERVO_MIN_US  = 500;     // µs  ← full CCW
constexpr uint32_t SERVO_MID_US  = 1500;    // µs  ← centre / stand
constexpr uint32_t SERVO_MAX_US  = 2500;    // µs  ← full CW
constexpr float    SERVO_MAX_RAD = 1.5708f; // ±π/2 rad clamp

// Joint name index (must match SERVO_PIN order above)
// 0=left_front_1  1=left_front_2  2=left_back_1  3=left_back_2
// 4=right_front_1 5=right_front_2 6=right_back_1 7=right_back_2

// -----------------------------------------------------------------------------
//  I2C Sensors & Bus Configuration
// -----------------------------------------------------------------------------
// I2C bus (shared: 8-ch IR Tracker + 3× VL53L0X ToF + MPU-6050 IMU + TCS34725 colour)
constexpr uint8_t I2C_SDA = 18;
constexpr uint8_t I2C_SCL = 19;

// 8-channel IR line sensor (I2C)
constexpr uint8_t IR_I2C_ADDR = 0x12;  // I2C slave address
constexpr uint8_t IR_REG_ADDR = 0x30;  // Register address returning bitmask byte

// VL53L0X XSHUT pins (to assign unique addresses)
constexpr uint8_t TOF_XSHUT[3] = {20, 21, 22};
constexpr uint8_t TOF_ADDR[3]  = {0x29, 0x30, 0x31};  // after remapping

// MPU-6050
constexpr uint8_t IMU_ADDR   = 0x68;

// WS2812B + LDR Color Sensor
constexpr uint8_t WS2812_PIN    = 10;       // GPIO pin for WS2812B Data In
constexpr uint8_t LDR_PIN       = 11;       // Analog GPIO pin (ADC) for LDR
constexpr uint32_t COLOR_HEX_R  = 0xFF0000; // Red lighting hex
constexpr uint32_t COLOR_HEX_G  = 0x00FF00; // Green lighting hex
constexpr uint32_t COLOR_HEX_B  = 0x0000FF; // Blue lighting hex

// -----------------------------------------------------------------------------
//  Robot geometry (mm)  – must match five-bar-leg-simulator.html
// -----------------------------------------------------------------------------
constexpr float GEOM_BX     = 12.2f;   // Motor base separation (Bx)
constexpr float GEOM_L1     = 44.62f;  // Proximal link
constexpr float GEOM_L2     = 64.0f;   // Distal link
constexpr float GEOM_GND    = 54.4f;   // Foot depth below motor line (Cy)
constexpr float GEOM_LIFT   = 20.0f;   // Swing lift default

constexpr float STRIDE_DEFAULT = 60.0f;
constexpr float STRIDE_MIN     = 20.0f;
constexpr float STRIDE_MAX     = 100.0f;

// Turning stride range (inner/outer leg differential)
constexpr float TURN_STRIDE_MIN = 10.0f;
constexpr float TURN_STRIDE_MAX = 100.0f;

// -----------------------------------------------------------------------------
//  Default PID parameters (from best_pid_params.json)
// -----------------------------------------------------------------------------
constexpr float PID_KP_DEFAULT        = 0.0256f;
constexpr float PID_KI_DEFAULT        = 0.0072f;
constexpr float PID_KD_DEFAULT        = 0.0017f;
constexpr float PID_MAX_STEERING_DEF  = 0.6226f;
constexpr float PID_SPEED_DEFAULT     = 0.4926f;

// -----------------------------------------------------------------------------
//  Control loop timing
// -----------------------------------------------------------------------------
constexpr uint32_t GAIT_LOOP_US = 20000;   // 50 Hz gait loop (20 ms)
constexpr uint32_t WS_SEND_MS   = 50;      // WebSocket push rate (20 Hz)
