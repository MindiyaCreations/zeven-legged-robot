#pragma once
// =============================================================================
//  config.h  –  Robot-wide constants for EN2533 Zeven Quadruped (ESP32-S3)
// =============================================================================

// -----------------------------------------------------------------------------
//  Wi-Fi credentials  (change before flashing)
// -----------------------------------------------------------------------------
#define WIFI_SSID "YOUR_WIFI_SSID"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#define WEB_PORT 80

// -----------------------------------------------------------------------------
//  Servo motor PWM (ESP32-S3 Direct GPIO / PCA9685, 50 Hz)
//  Channel Index matches Kinematics Channel enum:
//    0=CH_FL1, 1=CH_FL2, 2=CH_RL1, 3=CH_RL2,
//    4=CH_FR1, 5=CH_FR2, 6=CH_RR1, 7=CH_RR2, 8=CH_GRAB
// -----------------------------------------------------------------------------
//   Channel 0: left_front_1  (FL Motor 1 / Front) -> GPIO 6
//   Channel 1: left_front_2  (FL Motor 2 / Rear)  -> GPIO 5
//   Channel 2: left_back_1   (RL Motor 1 / Front) -> GPIO 7
//   Channel 3: left_back_2   (RL Motor 2 / Rear)  -> GPIO 17
//   Channel 4: right_front_1 (FR Motor 1 / Front) -> GPIO 2
//   Channel 5: right_front_2 (FR Motor 2 / Rear)  -> GPIO 1
//   Channel 6: right_back_1  (RR Motor 1 / Front) -> GPIO 48
//   Channel 7: right_back_2  (RR Motor 2 / Rear)  -> GPIO 47
//   Channel 8: Ball Grab / Gripper Mechanism       -> GPIO 4
//   Channel 9: Extra Auxiliary Servo               -> GPIO 41
constexpr uint8_t PCA9685_ADDR = 0x40; // Default I2C address (legacy)
constexpr uint8_t SERVO_CHANNEL[8] = {0, 1, 2, 3, 4, 5, 6, 7};
constexpr uint8_t SERVO_PIN[8] = {6, 5, 7, 17, 2, 1, 48, 47}; // ESP32-S3 GPIO mapping (Verified physically)
constexpr uint8_t GRAB_SERVO_PIN = 4;                          // Gripper GPIO
constexpr uint8_t EXTRA_SERVO_PIN = 41;                        // Extra Aux GPIO
constexpr uint8_t GRAB_SERVO_CHANNEL = 8;     // Channel 8 for Ball Grab Mechanism

constexpr uint32_t SERVO_FREQ =
    50; // Hz (50 Hz PWM standard for PCA9685 / RC servos)
constexpr uint32_t TICK_MS =
    20; // ms (50 Hz rate matching 50 Hz servo PWM period and sensor refresh)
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
//  Buzzer Pin
// -----------------------------------------------------------------------------
constexpr uint8_t BUZZER_PIN = 38;

// -----------------------------------------------------------------------------
//  I2C Buses & Peripherals Configuration
// -----------------------------------------------------------------------------
// I2C0 Bus: Bosch BMI160 IMU + 3x VL53L0X ToF Distance Sensors
constexpr uint8_t I2C0_SDA = 8;
constexpr uint8_t I2C0_SCL = 18;
constexpr uint8_t I2C_SDA  = I2C0_SDA; // Legacy alias
constexpr uint8_t I2C_SCL  = I2C0_SCL; // Legacy alias

// Bosch BMI160 6-Axis IMU
constexpr uint8_t BMI160_ADDR = 0x68;
constexpr uint8_t IMU_ADDR    = BMI160_ADDR; // Legacy alias

// 3× VL53L0X ToF Distance Sensors (on I2C0)
//   • Front ToF: No XSHUT (always on at default 0x29) -> Remapped to 0x32
//   • Left ToF:  XSHUT = GPIO 13                      -> Remapped to 0x31
//   • Right ToF: XSHUT = GPIO 14                      -> Remapped to 0x30
constexpr uint8_t TOF_FRONT_ADDR = 0x32;
constexpr uint8_t PIN_TOFL_XSHUT = 13;
constexpr uint8_t TOFL_ADDR      = 0x31;
constexpr uint8_t PIN_TOFR_XSHUT = 14;
constexpr uint8_t TOFR_ADDR      = 0x30;

// Legacy 3-element ToF arrays (index 0=Front, 1=Left, 2=Right)
constexpr uint8_t TOF_XSHUT[3]   = {255, PIN_TOFL_XSHUT, PIN_TOFR_XSHUT}; // 255 = No XSHUT
constexpr uint8_t TOF_ADDR[3]    = {TOF_FRONT_ADDR, TOFL_ADDR, TOFR_ADDR};

// I2C1 Bus: Yahboom 8-Channel Line Tracking Sensor
constexpr uint8_t I2C1_SDA = 16;
constexpr uint8_t I2C1_SCL = 15;
constexpr uint8_t YAHBOOM_I2C_ADDR = 0x12;
constexpr uint8_t YAHBOOM_REG_ADDR = 0x30;
constexpr uint8_t IR_I2C_ADDR      = YAHBOOM_I2C_ADDR; // Legacy alias
constexpr uint8_t IR_REG_ADDR      = YAHBOOM_REG_ADDR; // Legacy alias

// Dual Reflective Color Sensors (WS2812B + LDR)
constexpr uint8_t PIN_COL1_LDR    = 9;  // Col1 LDR Analog (ADC1_CH8)
constexpr uint8_t PIN_COL1_WS2812 = 11; // Col1 WS2812B Data In
constexpr uint8_t PIN_COL2_LDR    = 10; // Col2 LDR Analog (ADC1_CH9)
constexpr uint8_t PIN_COL2_WS2812 = 3;  // Col2 WS2812B Data In (Moved from GPIO 12)

// Legacy Color Sensor aliases
constexpr uint8_t COLOR_SENSOR1_LED_PIN = PIN_COL1_WS2812;
constexpr uint8_t WS2812_STATUS_PIN     = PIN_COL2_WS2812;
constexpr uint8_t LDR_PIN               = PIN_COL1_LDR;
constexpr uint32_t COLOR_HEX_R          = 0xFF0000; // Red lighting hex
constexpr uint32_t COLOR_HEX_G          = 0x00FF00; // Green lighting hex
constexpr uint32_t COLOR_HEX_B          = 0x0000FF; // Blue lighting hex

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
constexpr uint32_t GAIT_LOOP_US = 20000; // 50 Hz gait & servo loop (20 ms)
constexpr uint32_t WS_SEND_MS =
    100; // WebSocket push rate (10 Hz - prevents TCP queue saturation)

// -----------------------------------------------------------------------------
//  Failsafe
// -----------------------------------------------------------------------------
constexpr uint32_t CMD_TIMEOUT_MS =
    500; // Stop robot if no command received within 500 ms
