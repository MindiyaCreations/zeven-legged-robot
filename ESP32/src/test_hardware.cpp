// =============================================================================
//  test_hardware.cpp  -  ESP32-S3 Hardware Diagnostic & Validation Suite
//  Robot: EN2533 Zeven Quadruped
//
//  Servo mapping matched to main program (kinematics.h / config.h Channel enum):
//    Channel 0: Front Left 1  (FL1 - Front Motor) -> GPIO 6  [LEDC Ch 0]
//    Channel 1: Front Left 2  (FL2 - Rear Motor)  -> GPIO 5  [LEDC Ch 1]
//    Channel 2: Back Left 1   (RL1 - Front Motor) -> GPIO 7  [LEDC Ch 2]
//    Channel 3: Back Left 2   (RL2 - Rear Motor)  -> GPIO 17 [LEDC Ch 3]
//    Channel 4: Front Right 1 (FR1 - Front Motor) -> GPIO 2  [LEDC Ch 4]
//    Channel 5: Front Right 2 (FR2 - Rear Motor)  -> GPIO 1  [LEDC Ch 5]
//    Channel 6: Back Right 1  (RR1 - Front Motor) -> GPIO 48 [LEDC Ch 6]
//    Channel 7: Back Right 2  (RR2 - Rear Motor)  -> GPIO 47 [LEDC Ch 7]
//    Channel 8: Gripper       (CH_GRAB Mechanism) -> GPIO 4  [MCPWM Unit 0]
//    Channel 9: Extra Aux     (Auxiliary Joint)   -> GPIO 41 [MCPWM Unit 0]
//
//  Other peripherals:
//    SSD1306 128x64 OLED  -> I2C0 (SDA 8, SCL 18), addr 0x3C
//    Button 0 / Button 1  -> GPIO 40 / GPIO 39 (active LOW, internal pull-up)
//    Indicator WS2812B    -> GPIO 42 (driven with FastLED, as in the main program)
//
//  Serial Monitor: 115200 baud
// =============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <cmath>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <FastLED.h>

#ifndef ESP_ARDUINO_VERSION_VAL
#define ESP_ARDUINO_VERSION_VAL(major, minor, patch) ((major << 16) | (minor << 8) | (patch))
#endif

// Check for ESP-IDF MCPWM driver (for servos > 8 on ESP32-S3)
#if __has_include("driver/mcpwm.h")
#include "driver/mcpwm.h"
#include "soc/mcpwm_periph.h"
#define HAVE_MCPWM 1
#else
#define HAVE_MCPWM 0
#include <esp_timer.h>
#endif

// -----------------------------------------------------------------------------
//  PIN ASSIGNMENTS (Matched to Main Robot Program)
// -----------------------------------------------------------------------------
constexpr uint8_t BUZZER_PIN          = 38;

// I2C0: Shared between BMI160 & 3x VL53L0X Distance Sensors
constexpr uint8_t I2C0_SDA_PIN        = 8;
constexpr uint8_t I2C0_SCL_PIN        = 18;

// 3x VL53L0X ToF Distance Sensors (on I2C0)
constexpr uint8_t PIN_TOFR_XSHUT      = 14;  // ToF Right XSHUT
constexpr uint8_t PIN_TOFL_XSHUT      = 13;  // ToF Left XSHUT
constexpr uint8_t TOFR_I2C_ADDR       = 0x30; // Remapped address for TOF Right
constexpr uint8_t TOFL_I2C_ADDR       = 0x31; // Remapped address for TOF Left
constexpr uint8_t TOF_FRONT_ADDR      = 0x32; // Remapped address for TOF Front (No XSHUT)
constexpr uint32_t TOF_BOOT_DELAY_MS  = 2000; // Wait before initialising each ToF (after XSHUT HIGH)
constexpr uint32_t TOF_INIT_GAP_MS    = 2000; // Pause between one ToF's set-up and the next

// SSD1306 OLED (on I2C0)
constexpr uint8_t OLED_I2C_ADDR       = 0x3C;
constexpr uint8_t OLED_WIDTH          = 128;
constexpr uint8_t OLED_HEIGHT         = 64;

// Physical buttons (active LOW, internal pull-up)
constexpr uint8_t PIN_BUTTON0         = 40;   // Button 0: start selected mode / stop
constexpr uint8_t PIN_BUTTON1         = 39;   // Button 1: select next mode

// System status indicator WS2812B
constexpr uint8_t PIN_INDICATOR_WS2812 = 42;

// I2C1: Yahboom 8-ch Line Tracking Sensor
constexpr uint8_t I2C1_SDA_PIN        = 16;
constexpr uint8_t I2C1_SCL_PIN        = 15;
constexpr uint8_t YAHBOOM_I2C_ADDR    = 0x12;
constexpr uint8_t YAHBOOM_REG_STATUS  = 0x30;

// Color Sensor 1
constexpr uint8_t PIN_COL1_LDR        = 9;    // ADC1_CH8
constexpr uint8_t PIN_COL1_WS2812     = 11;   // WS2812B Data

// Color Sensor 2
constexpr uint8_t PIN_COL2_LDR        = 10;   // ADC1_CH9
constexpr uint8_t PIN_COL2_WS2812     = 3;    // WS2812B Data (Moved from GPIO 12)

// -----------------------------------------------------------------------------
//  SERVO MOTOR HARDWARE ASSIGNMENT (Matches kinematics.h Channel order)
// -----------------------------------------------------------------------------
// Channel 0 = CH_FL1 (Front Left Motor 1 / Link 1)
// Channel 1 = CH_FL2 (Front Left Motor 2 / Link 2)
// Channel 2 = CH_RL1 (Back Left Motor 1  / Link 1)
// Channel 3 = CH_RL2 (Back Left Motor 2  / Link 2)
// Channel 4 = CH_FR1 (Front Right Motor 1 / Link 1)
// Channel 5 = CH_FR2 (Front Right Motor 2 / Link 2)
// Channel 6 = CH_RR1 (Back Right Motor 1  / Link 1)
// Channel 7 = CH_RR2 (Back Right Motor 2  / Link 2)
// Channel 8 = CH_GRAB (Ball Grab / Gripper)
// Channel 9 = Extra Aux Servo
constexpr uint8_t PIN_FRONT_LEFT_1    = 6;   // FL Front Motor
constexpr uint8_t PIN_FRONT_LEFT_2    = 5;   // FL Rear Motor
constexpr uint8_t PIN_BACK_LEFT_1     = 7;   // RL Front Motor
constexpr uint8_t PIN_BACK_LEFT_2     = 17;  // RL Rear Motor
constexpr uint8_t PIN_FRONT_RIGHT_1   = 2;   // FR Front Motor
constexpr uint8_t PIN_FRONT_RIGHT_2   = 1;   // FR Rear Motor
constexpr uint8_t PIN_BACK_RIGHT_1    = 48;  // RR Front Motor
constexpr uint8_t PIN_BACK_RIGHT_2    = 47;  // RR Rear Motor
constexpr uint8_t PIN_GRIPPER         = 4;   // Gripper Jaw
constexpr uint8_t PIN_EXTRA           = 41;  // Extra Aux Joint

// -----------------------------------------------------------------------------
//  SERVO PWM CONFIGURATION (50 Hz PWM)
// -----------------------------------------------------------------------------
constexpr uint32_t SERVO_FREQ_HZ     = 50;     // 50 Hz (20 ms period)
constexpr uint8_t  SERVO_RES_BITS    = 14;     // 14-bit resolution (0..16383)
constexpr uint32_t SERVO_PERIOD_US   = 20000;  // 20,000 µs
constexpr uint32_t SERVO_MIN_US      = 500;    // 0 deg
constexpr uint32_t SERVO_MID_US      = 1500;   // 90 deg (neutral center)
constexpr uint32_t SERVO_MAX_US      = 2500;   // 180 deg

struct ServoEntry {
    const char* label;
    const char* legCode;
    const char* mainChanName;
    uint8_t     pin;
    uint8_t     channel;
    float       angle;
};

constexpr uint8_t NUM_TOTAL_SERVOS = 10;

// EXACT match to kinematics.h Channel enum order!
ServoEntry servoList[NUM_TOTAL_SERVOS] = {
    {"Front Left 1 (Front Motor)", "FL1",   "CH_FL1  (Ch 0)", PIN_FRONT_LEFT_1,  0, 90.0f},
    {"Front Left 2 (Rear Motor)",  "FL2",   "CH_FL2  (Ch 1)", PIN_FRONT_LEFT_2,  1, 90.0f},
    {"Back Left 1  (Front Motor)", "RL1",   "CH_RL1  (Ch 2)", PIN_BACK_LEFT_1,   2, 90.0f},
    {"Back Left 2  (Rear Motor)",  "RL2",   "CH_RL2  (Ch 3)", PIN_BACK_LEFT_2,   3, 90.0f},
    {"Front Right 1(Front Motor)", "FR1",   "CH_FR1  (Ch 4)", PIN_FRONT_RIGHT_1, 4, 90.0f},
    {"Front Right 2(Rear Motor)",  "FR2",   "CH_FR2  (Ch 5)", PIN_FRONT_RIGHT_2, 5, 90.0f},
    {"Back Right 1 (Front Motor)", "RR1",   "CH_RR1  (Ch 6)", PIN_BACK_RIGHT_1,  6, 90.0f},
    {"Back Right 2 (Rear Motor)",  "RR2",   "CH_RR2  (Ch 7)", PIN_BACK_RIGHT_2,  7, 90.0f},
    {"Gripper Servo",              "GRIP",  "CH_GRAB (Ch 8)", PIN_GRIPPER,       8, 90.0f},
    {"Extra Aux Servo",            "EXT41", "AUX_EXT (Ch 9)", PIN_EXTRA,         9, 90.0f}
};

uint8_t selectedServo = 0; // Currently selected servo index (0..9)

// -----------------------------------------------------------------------------
//  STREAMING & SYSTEM FLAGS
// -----------------------------------------------------------------------------
bool streamIMU     = false;
bool streamLine    = false;
bool streamColor   = false;
bool streamToF     = false;
unsigned long lastStreamMs = 0;

inline uint32_t angleToUs(float deg) {
    deg = constrain(deg, 0.0f, 180.0f);
    return SERVO_MIN_US + (uint32_t)((deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
}

inline uint32_t usToDuty(uint32_t us) {
    return (uint32_t)(((uint64_t)us * ((1UL << SERVO_RES_BITS) - 1)) / SERVO_PERIOD_US);
}

// -----------------------------------------------------------------------------
//  FALLBACK SOFTWARE / TIMER PWM (Only used if MCPWM not present)
// -----------------------------------------------------------------------------
#if !HAVE_MCPWM
static volatile uint32_t _soft_us_gripper = 1500;
static volatile uint32_t _soft_us_extra   = 1500;
static esp_timer_handle_t _soft_timer     = NULL;

static void IRAM_ATTR soft_pwm_callback(void* arg) {
    digitalWrite(PIN_GRIPPER, HIGH);
    digitalWrite(PIN_EXTRA, HIGH);
    uint32_t us_g = _soft_us_gripper;
    uint32_t us_e = _soft_us_extra;
    uint32_t min_us = (us_g < us_e) ? us_g : us_e;
    uint32_t max_us = (us_g > us_e) ? us_g : us_e;
    delayMicroseconds(min_us);
    if (us_g <= us_e) digitalWrite(PIN_GRIPPER, LOW);
    else digitalWrite(PIN_EXTRA, LOW);
    delayMicroseconds(max_us - min_us);
    digitalWrite(PIN_GRIPPER, LOW);
    digitalWrite(PIN_EXTRA, LOW);
}

void initSoftPwm() {
    pinMode(PIN_GRIPPER, OUTPUT);
    pinMode(PIN_EXTRA, OUTPUT);
    esp_timer_create_args_t timer_args;
    memset(&timer_args, 0, sizeof(timer_args));
    timer_args.callback = &soft_pwm_callback;
    timer_args.name = "soft_servo_pwm";
    esp_timer_create(&timer_args, &_soft_timer);
    esp_timer_start_periodic(_soft_timer, 20000); // 20ms = 50Hz
}
#endif

// -----------------------------------------------------------------------------
//  SERVO LOW-LEVEL DRIVER
// -----------------------------------------------------------------------------
void writeServoUs(uint8_t idx, uint32_t us) {
    if (idx >= NUM_TOTAL_SERVOS) return;

    if (idx < 8) {
        uint32_t duty = usToDuty(us);
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
        ledcWrite(servoList[idx].pin, duty);
#else
        ledcWrite(servoList[idx].channel, duty);
#endif
    }
    else if (idx == 8) {
#if HAVE_MCPWM
        mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, us);
#else
        _soft_us_gripper = us;
#endif
    }
    else if (idx == 9) {
#if HAVE_MCPWM
        mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, us);
#else
        _soft_us_extra = us;
#endif
    }
}

void setServoAngle(uint8_t idx, float deg) {
    if (idx >= NUM_TOTAL_SERVOS) return;
    servoList[idx].angle = constrain(deg, 0.0f, 180.0f);
    writeServoUs(idx, angleToUs(servoList[idx].angle));
}

void initServos() {
    Serial.println("[SERVOS] Initializing 8 LEDC PWM channels (50 Hz, 14-bit) for legs...");
    for (int i = 0; i < 8; i++) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
        ledcAttach(servoList[i].pin, SERVO_FREQ_HZ, SERVO_RES_BITS);
#else
        ledcSetup(servoList[i].channel, SERVO_FREQ_HZ, SERVO_RES_BITS);
        ledcAttachPin(servoList[i].pin, servoList[i].channel);
#endif
        setServoAngle(i, 90.0f);
        Serial.printf("  [%d] %-26s (%-4s) -> CONNECT TO PIN GPIO %-2d  [90 deg]\n",
                      i, servoList[i].label, servoList[i].legCode, servoList[i].pin);
    }

    Serial.println("[SERVOS] Initializing Gripper (GPIO 4) & Extra Servo (GPIO 41)...");
#if HAVE_MCPWM
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, PIN_GRIPPER);
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, PIN_EXTRA);
    mcpwm_config_t mcpwm_cfg;
    memset(&mcpwm_cfg, 0, sizeof(mcpwm_cfg));
    mcpwm_cfg.frequency = 50;
    mcpwm_cfg.cmpr_a = 0;
    mcpwm_cfg.cmpr_b = 0;
    mcpwm_cfg.counter_mode = MCPWM_UP_COUNTER;
    mcpwm_cfg.duty_mode = MCPWM_DUTY_MODE_0;
    mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &mcpwm_cfg);
#else
    initSoftPwm();
#endif

    setServoAngle(8, 90.0f);
    setServoAngle(9, 90.0f);
    Serial.printf("  [8] %-26s (%-4s) -> CONNECT TO PIN GPIO %-2d  [90 deg]\n",
                  servoList[8].label, servoList[8].legCode, servoList[8].pin);
    Serial.printf("  [9] %-26s (%-4s) -> CONNECT TO PIN GPIO %-2d  [90 deg]\n",
                  servoList[9].label, servoList[9].legCode, servoList[9].pin);

    Serial.println("[SERVOS] All 10 servos initialized to 90 deg neutral position.");
}

void centerAllServos() {
    Serial.println("\n[ACTION] Centering ALL 10 servos to 90 deg (1500 us)...");
    for (int i = 0; i < NUM_TOTAL_SERVOS; i++) {
        setServoAngle(i, 90.0f);
    }
    Serial.println("[OK] All 10 servos centered at 90 deg.");
}

// -----------------------------------------------------------------------------
//  SAFE +/-20 DEGREE VERIFICATION FOR INDIVIDUAL SERVOS
// -----------------------------------------------------------------------------
void verifyServo20Deg(uint8_t idx) {
    if (idx >= NUM_TOTAL_SERVOS) return;

    Serial.println("\n============================================================");
    Serial.printf(">>> VERIFYING MOTOR [%d]: %s <<<\n", idx, servoList[idx].label);
    Serial.println("------------------------------------------------------------");
    Serial.printf("  • HARDWARE WIRE CONNECTION:  ESP32-S3 GPIO %d\n", servoList[idx].pin);
    Serial.printf("  • MAIN PROGRAM ENUM:         %s\n", servoList[idx].mainChanName);
    Serial.printf("  • LEG & JOINT CODE:          %s (%s)\n", servoList[idx].label, servoList[idx].legCode);
    Serial.println("  • TEST MOVEMENT:             Gentle +/-20 deg only (90 -> 70 -> 110 -> 90 deg)");
    Serial.println("============================================================");

    // 1. Move from 90 deg to 70 deg (-20 deg)
    Serial.print("  [Step 1] Moving to 70 deg (-20 deg)... ");
    for (float a = 90.0f; a >= 70.0f; a -= 1.0f) {
        setServoAngle(idx, a);
        delay(20);
    }
    Serial.println("HOLDING 70 deg (750 ms)");
    delay(750);

    // 2. Move from 70 deg to 110 deg (+20 deg)
    Serial.print("  [Step 2] Moving to 110 deg (+20 deg)... ");
    for (float a = 70.0f; a <= 110.0f; a += 1.0f) {
        setServoAngle(idx, a);
        delay(20);
    }
    Serial.println("HOLDING 110 deg (750 ms)");
    delay(750);

    // 3. Return to 90 deg (Neutral Center)
    Serial.print("  [Step 3] Returning to 90 deg (Neutral Center)... ");
    for (float a = 110.0f; a >= 90.0f; a -= 1.0f) {
        setServoAngle(idx, a);
        delay(20);
    }
    setServoAngle(idx, 90.0f);
    Serial.println("CENTERED at 90 deg");
    Serial.printf("[DONE] Motor [%d] on GPIO %d verified successfully.\n\n", idx, servoList[idx].pin);
}

void verifyAllServosSequentially() {
    Serial.println("\n************************************************************");
    Serial.println("   SEQUENTIAL +/-20 DEGREE VERIFICATION FOR ALL 10 SERVOS   ");
    Serial.println("   Watch each joint move gently and verify pin wiring!      ");
    Serial.println("************************************************************");
    for (int i = 0; i < NUM_TOTAL_SERVOS; i++) {
        verifyServo20Deg(i);
        delay(500); // Pause between motors so user can observe
    }
    Serial.println("[OK] All 10 servos verified! All motors at 90 deg neutral.");
}

void testGripper() {
    Serial.println("\n=======================================================");
    Serial.println("  GRIPPER MOTION TEST (GPIO 4 - Main Prog: CH_GRAB)");
    Serial.println("=======================================================");
    Serial.println("1. Setting Gripper to 90 deg (Neutral / Open)...");
    setServoAngle(8, 90.0f);
    delay(500);

    Serial.println("2. Closing Gripper to 70 deg (Gentle Grip)...");
    for (float a = 90.0f; a >= 70.0f; a -= 1.0f) {
        setServoAngle(8, a);
        delay(25);
    }
    delay(700);

    Serial.println("3. Opening Gripper to 110 deg (+20 deg Open)...");
    for (float a = 70.0f; a <= 110.0f; a += 1.0f) {
        setServoAngle(8, a);
        delay(25);
    }
    delay(700);

    Serial.println("4. Returning Gripper to 90 deg (Neutral Home)...");
    for (float a = 110.0f; a >= 90.0f; a -= 1.0f) {
        setServoAngle(8, a);
        delay(25);
    }
    setServoAngle(8, 90.0f);
    Serial.println("[OK] Gripper motion sequence completed successfully.");
}

// -----------------------------------------------------------------------------
//  BUZZER (GPIO 38)
// -----------------------------------------------------------------------------
void buzzerInit() {
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
}

void buzzerTone(uint32_t freqHz, uint32_t durationMs) {
    if (freqHz == 0) {
        delay(durationMs);
        return;
    }
    uint32_t halfPeriodUs = 1000000UL / (2 * freqHz);
    uint32_t cycles = (freqHz * durationMs) / 1000UL;
    for (uint32_t i = 0; i < cycles; i++) {
        digitalWrite(BUZZER_PIN, HIGH);
        delayMicroseconds(halfPeriodUs);
        digitalWrite(BUZZER_PIN, LOW);
        delayMicroseconds(halfPeriodUs);
    }
}

void buzzerBeep(uint32_t durationMs) {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(durationMs);
    digitalWrite(BUZZER_PIN, LOW);
}

void testBuzzer() {
    Serial.println("\n--- [BUZZER TEST ON GPIO 38] ---");
    Serial.println("1. Testing Active Buzzer Pulses (3 beeps)...");
    for (int i = 0; i < 3; i++) {
        buzzerBeep(80);
        delay(60);
    }
    delay(200);

    Serial.println("2. Testing Passive Buzzer Tone Melody (C6 -> E6 -> G6 -> C7)...");
    uint32_t melody[] = {1047, 1319, 1568, 2093};
    for (uint32_t freq : melody) {
        buzzerTone(freq, 120);
        delay(30);
    }
    Serial.println("[OK] Buzzer test finished.");
}

// -----------------------------------------------------------------------------
//  WS2812B LEDs: Col1 (GPIO 11), Col2 (GPIO 3), Indicator (GPIO 42)
//  Driven with FastLED like the main program. neopixelWrite() is not usable
//  here: in Arduino-ESP32 2.0.x it binds its RMT channel to the first pin it
//  is called with and ignores the pin argument afterwards.
// -----------------------------------------------------------------------------
CRGB ledCol1[1], ledCol2[1], ledIndicator[1];

void initLeds() {
    FastLED.addLeds<WS2812B, PIN_COL1_WS2812, GRB>(ledCol1, 1);
    FastLED.addLeds<WS2812B, PIN_COL2_WS2812, GRB>(ledCol2, 1);
    FastLED.addLeds<WS2812B, PIN_INDICATOR_WS2812, GRB>(ledIndicator, 1);
    FastLED.clear(true);
    Serial.printf("[LEDS] WS2812B on GPIO %d (Col1), %d (Col2), %d (Indicator) initialized.\n",
                  PIN_COL1_WS2812, PIN_COL2_WS2812, PIN_INDICATOR_WS2812);
}

void setColorLeds(uint8_t r, uint8_t g, uint8_t b) {
    ledCol1[0] = ledCol2[0] = CRGB(r, g, b);
    FastLED.show();
}

void setIndicator(uint8_t r, uint8_t g, uint8_t b) {
    ledIndicator[0] = CRGB(r, g, b);
    FastLED.show();
}

void testIndicatorLed() {
    Serial.printf("\n--- [WS2812B INDICATOR LED TEST ON GPIO %d] ---\n", PIN_INDICATOR_WS2812);
    Serial.println("Check the LED shows each colour named below. If RED and GREEN are");
    Serial.println("swapped, the LED is RGB-ordered (the main program assumes GRB).");
    static const struct { const char *name; uint8_t r, g, b; } steps[] = {
        {"RED", 255, 0, 0}, {"GREEN", 0, 255, 0}, {"BLUE", 0, 0, 255},
        {"WHITE", 128, 128, 128}, {"OFF", 0, 0, 0}};
    for (const auto &s : steps) {
        Serial.printf("  -> %s\n", s.name);
        setIndicator(s.r, s.g, s.b);
        delay(700);
    }

    Serial.println("  -> Rainbow sweep");
    for (int hue = 0; hue < 256; hue += 2) {
        ledIndicator[0] = CHSV((uint8_t)hue, 255, 128);
        FastLED.show();
        delay(8);
    }

    Serial.println("  -> Blue blink x3 (IMU calibration pattern in the main program)");
    for (int i = 0; i < 3; i++) {
        setIndicator(0, 0, 255);
        delay(150);
        setIndicator(0, 0, 0);
        delay(150);
    }
    Serial.println("[OK] Indicator LED sequence finished (verify the colours by eye).");
}

// -----------------------------------------------------------------------------
//  I2C0: SSD1306 128x64 OLED (addr 0x3C)
// -----------------------------------------------------------------------------
// clkAfter = 400 kHz so the shared IMU/ToF bus stays at 400 kHz after each frame
// (the library default would drop it to 100 kHz), matching the main program.
Adafruit_SSD1306 oled(OLED_WIDTH, OLED_HEIGHT, &Wire, -1, 400000UL, 400000UL);
bool oled_ok = false;

// Same 4-line layout as the main program's status screen.
void oledShowLines(const char *title, const char *big, const char *l3, const char *l4) {
    if (!oled_ok) return;
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setCursor(0, 0);
    oled.print(title);
    oled.setTextSize(2);
    oled.setCursor(0, 16);
    oled.print(big);
    oled.setTextSize(1);
    oled.setCursor(0, 38);
    oled.print(l3);
    oled.setCursor(0, 50);
    oled.print(l4);
    oled.display();
}

void oledShowIdle() {
    oledShowLines("EN2533 Zeven", "HW TEST", "Serial 115200 baud", "Send 'h' for menu");
}

bool initOLED() {
    Serial.printf("\n--- [SSD1306 OLED INIT (I2C0: SDA %d, SCL %d, addr 0x%02X)] ---\n",
                  I2C0_SDA_PIN, I2C0_SCL_PIN, OLED_I2C_ADDR);
    oled_ok = oled.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
    if (!oled_ok) {
        Serial.printf("[FAIL] OLED not detected at 0x%02X! Check VCC/GND and SDA %d / SCL %d.\n",
                      OLED_I2C_ADDR, I2C0_SDA_PIN, I2C0_SCL_PIN);
        return false;
    }
    oledShowIdle();
    Serial.println("[OK] SSD1306 128x64 OLED initialized.");
    return true;
}

void testOLED() {
    Serial.println("\n--- [SSD1306 OLED TEST (I2C0)] ---");
    if (!oled_ok && !initOLED()) return;

    Serial.println("1. All pixels ON (look for dead pixels)...");
    oled.fillScreen(SSD1306_WHITE);
    oled.display();
    delay(1000);

    Serial.println("2. 8 px checkerboard...");
    oled.clearDisplay();
    for (int y = 0; y < OLED_HEIGHT; y += 8) {
        for (int x = ((y / 8) % 2) * 8; x < OLED_WIDTH; x += 16) {
            oled.fillRect(x, y, 8, 8, SSD1306_WHITE);
        }
    }
    oled.display();
    delay(1000);

    Serial.println("3. Border + text sizes 1 / 2 / 3...");
    oled.clearDisplay();
    oled.drawRect(0, 0, OLED_WIDTH, OLED_HEIGHT, SSD1306_WHITE);
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setCursor(4, 4);
    oled.print("Size 1: EN2533");
    oled.setTextSize(2);
    oled.setCursor(4, 16);
    oled.print("Size 2");
    oled.setTextSize(3);
    oled.setCursor(4, 36);
    oled.print("Sz 3");
    oled.display();
    delay(1500);

    Serial.println("4. Inverted display...");
    oled.invertDisplay(true);
    delay(700);
    oled.invertDisplay(false);

    // A full frame is 1 KB; ~25 ms means 400 kHz, ~95 ms means the bus is at 100 kHz.
    const uint32_t t0 = micros();
    oled.display();
    const uint32_t frameUs = micros() - t0;
    Serial.printf("5. Full frame push: %lu us (expect ~25 ms at 400 kHz)\n", (unsigned long)frameUs);

    oledShowIdle();
    Serial.println("[OK] OLED test finished (verify the patterns by eye).");
}

// -----------------------------------------------------------------------------
//  PHYSICAL BUTTONS (B0 = GPIO 40, B1 = GPIO 39, active LOW with internal pull-up)
// -----------------------------------------------------------------------------
constexpr uint32_t BUTTON_DEBOUNCE_MS = 30;

struct ButtonEntry {
    const char *label;
    uint8_t     pin;
    bool        stable;   // Debounced level
    bool        lastRaw;  // Last raw level read
    uint32_t    changeMs; // Time of the last raw change
    uint32_t    pressMs;  // Time of the last debounced press
    uint32_t    presses;  // Debounced presses counted since boot
};

ButtonEntry buttons[2] = {
    {"Button 0 (Start/Stop)", PIN_BUTTON0, HIGH, HIGH, 0, 0, 0},
    {"Button 1 (Mode)",       PIN_BUTTON1, HIGH, HIGH, 0, 0, 0},
};
bool monitorButtons = false;

void initButtons() {
    for (auto &b : buttons) {
        pinMode(b.pin, INPUT_PULLUP);
    }
    delay(5);
    for (auto &b : buttons) {
        b.stable = b.lastRaw = digitalRead(b.pin);
        if (b.stable == LOW) {
            Serial.printf("[WARN] %s (GPIO %d) reads LOW at boot: held down, or shorted to GND?\n",
                          b.label, b.pin);
        }
    }
    Serial.printf("[BUTTONS] GPIO %d & %d configured as INPUT_PULLUP (active LOW).\n",
                  PIN_BUTTON0, PIN_BUTTON1);
}

// Debounced edge detector: +1 on press, -1 on release, 0 otherwise.
int pollButton(ButtonEntry &b, uint32_t now) {
    const bool raw = digitalRead(b.pin);
    if (raw != b.lastRaw) {
        b.lastRaw = raw;
        b.changeMs = now;
        return 0;
    }
    if (raw == b.stable || now - b.changeMs < BUTTON_DEBOUNCE_MS) return 0;
    b.stable = raw;
    if (raw == LOW) {
        b.presses++;
        b.pressMs = now;
        return +1;
    }
    return -1;
}

// Mirror the button states on the indicator LED (B0 green, B1 red, both yellow) and OLED.
void showButtonStates() {
    const bool b0 = (buttons[0].stable == LOW);
    const bool b1 = (buttons[1].stable == LOW);
    setIndicator(b1 ? 255 : 0, b0 ? 255 : 0, 0);
    char big[12], l3[22];
    snprintf(big, sizeof(big), "0:%s 1:%s", b0 ? "DN" : "UP", b1 ? "DN" : "UP");
    snprintf(l3, sizeof(l3), "Presses %lu / %lu",
             (unsigned long)buttons[0].presses, (unsigned long)buttons[1].presses);
    oledShowLines("BUTTON MONITOR", big, l3, "LED: B0 grn  B1 red");
}

// Called every loop: keeps the debouncers running and reports events in monitor mode.
void updateButtons(uint32_t now) {
    bool changed = false;
    for (auto &b : buttons) {
        const int ev = pollButton(b, now);
        if (ev == 0 || !monitorButtons) continue;
        changed = true;
        if (ev > 0) {
            Serial.printf("[BUTTON] %s (GPIO %d) PRESSED  (#%lu)\n",
                          b.label, b.pin, (unsigned long)b.presses);
        } else {
            Serial.printf("[BUTTON] %s (GPIO %d) released after %lu ms\n",
                          b.label, b.pin, (unsigned long)(now - b.pressMs));
        }
    }
    if (changed) showButtonStates();
}

void setButtonMonitor(bool on) {
    monitorButtons = on;
    Serial.printf("[BUTTONS] Live button monitor: %s\n", on ? "STARTED" : "STOPPED");
    if (on) {
        Serial.println("  Press / release the buttons: events print here, the indicator LED");
        Serial.println("  lights (B0 = green, B1 = red, both = yellow) and the OLED shows the state.");
        showButtonStates();
    } else {
        setIndicator(0, 0, 0);
        oledShowIdle();
    }
}

// Interactive check: each button must give a clean press within 5 s.
// A button stuck LOW (shorted) never produces a press edge, so it fails.
void testButtons() {
    Serial.printf("\n--- [PHYSICAL BUTTON TEST (GPIO %d / %d, active LOW)] ---\n",
                  PIN_BUTTON0, PIN_BUTTON1);
    for (int i = 0; i < 2; i++) {
        ButtonEntry &b = buttons[i];
        b.stable = b.lastRaw = digitalRead(b.pin);
        b.changeMs = millis();
        Serial.printf("  %s (GPIO %d) idle level: %s%s\n", b.label, b.pin,
                      b.stable ? "HIGH (released)" : "LOW",
                      b.stable ? "" : "  <-- stuck LOW or shorted to GND?");
        Serial.printf("  >>> Press %s within 5 s...\n", b.label);
        oledShowLines("BUTTON TEST", i == 0 ? "PRESS B0" : "PRESS B1", "within 5 seconds", "");
        setIndicator(0, 0, 64); // Dim blue while waiting

        bool ok = false;
        for (uint32_t start = millis(); !ok && millis() - start < 5000;) {
            ok = (pollButton(b, millis()) > 0);
            delay(2);
        }
        if (ok) {
            Serial.printf("  [OK] %s press detected.\n", b.label);
        } else {
            Serial.printf("  [FAIL] No press on %s within 5 s (check wiring GPIO %d -> button -> GND).\n",
                          b.label, b.pin);
        }
        setIndicator(ok ? 0 : 255, ok ? 255 : 0, 0); // Green = pass, red = fail
        delay(400);
    }
    setIndicator(0, 0, 0);
    oledShowIdle();
}

// -----------------------------------------------------------------------------
//  I2C0: BMI160 DRIVER (SDA 8, SCL 18)
// -----------------------------------------------------------------------------
constexpr uint8_t BMI160_ADDR_L         = 0x68;
constexpr uint8_t BMI160_ADDR_H         = 0x69;
constexpr uint8_t BMI160_REG_CHIPID     = 0x00;
constexpr uint8_t BMI160_REG_DATA       = 0x0C;
constexpr uint8_t BMI160_REG_ACC_RANGE  = 0x41;
constexpr uint8_t BMI160_REG_GYR_RANGE  = 0x43;
constexpr uint8_t BMI160_REG_CMD        = 0x7E;

constexpr uint8_t BMI160_CHIP_ID_VAL    = 0xD1;
constexpr uint8_t BMI160_CMD_SOFT_RESET = 0xB6;
constexpr uint8_t BMI160_CMD_ACC_NORMAL = 0x11;
constexpr uint8_t BMI160_CMD_GYR_NORMAL = 0x15;

uint8_t bmi160_addr  = BMI160_ADDR_L;
bool    bmi160_ready = false;

void i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

uint8_t i2cReadReg(uint8_t addr, uint8_t reg) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0xFF;
    Wire.requestFrom((uint8_t)addr, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0xFF;
}

bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t* buffer, size_t len) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    size_t count = Wire.requestFrom((uint8_t)addr, (uint8_t)len);
    if (count != len) return false;
    for (size_t i = 0; i < len; i++) {
        buffer[i] = Wire.read();
    }
    return true;
}

bool initBMI160() {
    Serial.println("\n--- [BMI160 IMU PROBE & INIT (I2C0: SDA 8, SCL 18)] ---");

    uint8_t id = i2cReadReg(BMI160_ADDR_L, BMI160_REG_CHIPID);
    if (id == BMI160_CHIP_ID_VAL || id == 0xD0) {
        bmi160_addr = BMI160_ADDR_L;
        bmi160_ready = true;
    } else {
        id = i2cReadReg(BMI160_ADDR_H, BMI160_REG_CHIPID);
        if (id == BMI160_CHIP_ID_VAL || id == 0xD0) {
            bmi160_addr = BMI160_ADDR_H;
            bmi160_ready = true;
        }
    }

    if (!bmi160_ready) {
        Serial.printf("[FAIL] BMI160 not found at 0x68 or 0x69! (Last read ID: 0x%02X, Expected: 0xD1)\n", id);
        return false;
    }

    Serial.printf("[OK] BMI160 found at I2C address 0x%02X (Chip ID: 0x%02X)\n", bmi160_addr, id);
    i2cWriteReg(bmi160_addr, BMI160_REG_CMD, BMI160_CMD_SOFT_RESET);
    delay(60);
    i2cWriteReg(bmi160_addr, BMI160_REG_CMD, BMI160_CMD_ACC_NORMAL);
    delay(20);
    i2cWriteReg(bmi160_addr, BMI160_REG_CMD, BMI160_CMD_GYR_NORMAL);
    delay(80);
    i2cWriteReg(bmi160_addr, BMI160_REG_ACC_RANGE, 0x05); // +/- 4g
    delay(10);
    i2cWriteReg(bmi160_addr, BMI160_REG_GYR_RANGE, 0x00); // +/- 2000 dps
    delay(10);
    Serial.println("[OK] BMI160 configured: Accel +/-4g, Gyro +/-2000 dps.");
    return true;
}

struct BMI160Reading {
    float ax, ay, az;
    float gx, gy, gz;
    float pitch, roll;
};

bool readBMI160Data(BMI160Reading &out) {
    if (!bmi160_ready) return false;
    uint8_t b[12];
    if (!i2cReadBytes(bmi160_addr, BMI160_REG_DATA, b, 12)) return false;

    int16_t raw_gx = (int16_t)(((uint16_t)b[1] << 8) | b[0]);
    int16_t raw_gy = (int16_t)(((uint16_t)b[3] << 8) | b[2]);
    int16_t raw_gz = (int16_t)(((uint16_t)b[5] << 8) | b[4]);

    int16_t raw_ax = (int16_t)(((uint16_t)b[7] << 8) | b[6]);
    int16_t raw_ay = (int16_t)(((uint16_t)b[9] << 8) | b[8]);
    int16_t raw_az = (int16_t)(((uint16_t)b[11] << 8) | b[10]);

    out.ax = (float)raw_ax / 8192.0f;
    out.ay = (float)raw_ay / 8192.0f;
    out.az = (float)raw_az / 8192.0f;

    out.gx = (float)raw_gx / 16.4f;
    out.gy = (float)raw_gy / 16.4f;
    out.gz = (float)raw_gz / 16.4f;

    out.pitch = atan2f(-out.ax, sqrtf(out.ay * out.ay + out.az * out.az)) * 180.0f / 3.14159265f;
    out.roll  = atan2f(out.ay, out.az) * 180.0f / 3.14159265f;
    return true;
}

// -----------------------------------------------------------------------------
//  I2C0: 3× VL53L0X ToF DISTANCE SENSORS (Front: No XSHUT | tofr: 14 | tofl: 13)
// -----------------------------------------------------------------------------
Adafruit_VL53L0X tofFront;
Adafruit_VL53L0X tofR;
Adafruit_VL53L0X tofL;

bool tofFront_ok = false;
bool tofR_ok     = false;
bool tofL_ok     = false;

void initToFSensors() {
    Serial.println("\n--- [3× VL53L0X ToF DISTANCE SENSORS INIT (I2C0)] ---");
    Serial.printf("  ToF Front: No XSHUT (always on) -> Remapping default 0x29 -> 0x%02X\n", TOF_FRONT_ADDR);
    Serial.printf("  ToF Right (tofr): XSHUT = GPIO %d  -> Remapping to 0x%02X\n", PIN_TOFR_XSHUT, TOFR_I2C_ADDR);
    Serial.printf("  ToF Left  (tofl): XSHUT = GPIO %d  -> Remapping to 0x%02X\n", PIN_TOFL_XSHUT, TOFL_I2C_ADDR);

    pinMode(PIN_TOFR_XSHUT, OUTPUT);
    pinMode(PIN_TOFL_XSHUT, OUTPUT);

    // 1. Put Right and Left sensors in hardware shutdown (LOW)
    digitalWrite(PIN_TOFR_XSHUT, LOW);
    digitalWrite(PIN_TOFL_XSHUT, LOW);
    delay(TOF_BOOT_DELAY_MS); // Left/right fully off; front (always powered) finishes booting

    // 2. Only Front ToF is active on I2C0 at default 0x29. Initialize & remap to 0x32
    tofFront_ok = tofFront.begin(TOF_FRONT_ADDR, false, &Wire);
    if (tofFront_ok) {
        Serial.printf("  [OK] ToF Front initialized & remapped to 0x%02X.\n", TOF_FRONT_ADDR);
        tofFront.startRangeContinuous(33);
    } else {
        Serial.println("  [WARN] ToF Front (No XSHUT) not responding at default 0x29!");
    }
    delay(TOF_INIT_GAP_MS);

    // 3. Bring up ToF Right (tofr, XSHUT HIGH), initialize & remap to 0x30
    digitalWrite(PIN_TOFR_XSHUT, HIGH);
    delay(TOF_BOOT_DELAY_MS);
    tofR_ok = tofR.begin(TOFR_I2C_ADDR, false, &Wire);
    if (tofR_ok) {
        Serial.printf("  [OK] ToF Right (tofr, GPIO %d) initialized & remapped to 0x%02X.\n", PIN_TOFR_XSHUT, TOFR_I2C_ADDR);
        tofR.startRangeContinuous(33);
    } else {
        Serial.printf("  [WARN] ToF Right (tofr, GPIO %d) not detected!\n", PIN_TOFR_XSHUT);
    }
    delay(TOF_INIT_GAP_MS);

    // 4. Bring up ToF Left (tofl, XSHUT HIGH), initialize & remap to 0x31
    digitalWrite(PIN_TOFL_XSHUT, HIGH);
    delay(TOF_BOOT_DELAY_MS);
    tofL_ok = tofL.begin(TOFL_I2C_ADDR, false, &Wire);
    if (tofL_ok) {
        Serial.printf("  [OK] ToF Left (tofl, GPIO %d) initialized & remapped to 0x%02X.\n", PIN_TOFL_XSHUT, TOFL_I2C_ADDR);
        tofL.startRangeContinuous(33);
    } else {
        Serial.printf("  [WARN] ToF Left (tofl, GPIO %d) not detected!\n", PIN_TOFL_XSHUT);
    }
}

uint16_t getToFRangeMm(Adafruit_VL53L0X &sensor, bool isOk) {
    if (!isOk) return 0xFFFF;
    if (sensor.isRangeComplete()) {
        uint16_t d = sensor.readRangeResult();
        return (d >= 10 && d < 8190) ? d : 0xFFFF;
    }
    uint16_t d = sensor.readRange();
    return (d >= 10 && d < 8190) ? d : 0xFFFF;
}

void printToFReading() {
    uint16_t distL = getToFRangeMm(tofL, tofL_ok);
    uint16_t distF = getToFRangeMm(tofFront, tofFront_ok);
    uint16_t distR = getToFRangeMm(tofR, tofR_ok);

    if (streamToF) {
        Serial.printf("[ToF STREAM] Left:%4u mm | Front:%4u mm | Right:%4u mm\n",
                      (distL == 0xFFFF) ? 0 : distL,
                      (distF == 0xFFFF) ? 0 : distF,
                      (distR == 0xFFFF) ? 0 : distR);
    } else {
        Serial.println("\n--- [3× VL53L0X ToF DISTANCE SENSORS] ---");
        char barL[16], barF[16], barR[16];
        int bL = (distL < 1000) ? (distL / 100) : 10;
        int bF = (distF < 1000) ? (distF / 100) : 10;
        int bR = (distR < 1000) ? (distR / 100) : 10;
        for (int i = 0; i < 10; i++) barL[i] = (i < bL) ? '=' : ' '; barL[10] = '\0';
        for (int i = 0; i < 10; i++) barF[i] = (i < bF) ? '=' : ' '; barF[10] = '\0';
        for (int i = 0; i < 10; i++) barR[i] = (i < bR) ? '=' : ' '; barR[10] = '\0';

        if (distL == 0xFFFF) Serial.println("  Left  (13 -> 0x31):       Out of range / No target");
        else Serial.printf("  Left  (13 -> 0x31):       %4u mm [%-10s]\n", distL, barL);

        if (distF == 0xFFFF) Serial.println("  Front (No XSHUT -> 0x32): Out of range / No target");
        else Serial.printf("  Front (No XSHUT -> 0x32): %4u mm [%-10s]\n", distF, barF);

        if (distR == 0xFFFF) Serial.println("  Right (14 -> 0x30):       Out of range / No target");
        else Serial.printf("  Right (14 -> 0x30):       %4u mm [%-10s]\n", distR, barR);
        Serial.println("------------------------------------------");
    }
}

// -----------------------------------------------------------------------------
//  I2C1: YAHBOOM 8-CHANNEL LINE TRACKING SENSOR (SDA 16, SCL 15)
// -----------------------------------------------------------------------------
bool yahboom_found = false;

void initYahboom() {
    Serial.println("\n--- [YAHBOOM LINE SENSOR INIT (I2C1: SDA 16, SCL 15)] ---");
    Wire1.begin(I2C1_SDA_PIN, I2C1_SCL_PIN, 100000);

    Wire1.beginTransmission(YAHBOOM_I2C_ADDR);
    uint8_t err = Wire1.endTransmission();
    if (err == 0) {
        yahboom_found = true;
        Serial.printf("[OK] Yahboom Line Sensor responding at 0x%02X on I2C1.\n", YAHBOOM_I2C_ADDR);
    } else {
        yahboom_found = false;
        Serial.printf("[WARN] Yahboom Line Sensor not detected at 0x%02X (err=%d). Check SDA=16, SCL=15.\n", YAHBOOM_I2C_ADDR, err);
    }
}

bool readYahboomLineSensor(uint8_t &rawByte, uint8_t bits[8]) {
    Wire1.beginTransmission(YAHBOOM_I2C_ADDR);
    Wire1.write(YAHBOOM_REG_STATUS); // 0x30
    if (Wire1.endTransmission(false) != 0) {
        return false;
    }
    uint8_t count = Wire1.requestFrom((uint8_t)YAHBOOM_I2C_ADDR, (uint8_t)1);
    if (count != 1 || !Wire1.available()) {
        return false;
    }
    rawByte = Wire1.read();
    for (int i = 0; i < 8; i++) {
        bits[i] = (rawByte >> (7 - i)) & 0x01;
    }
    return true;
}

void printYahboomReading() {
    uint8_t raw = 0;
    uint8_t bits[8] = {0};
    if (readYahboomLineSensor(raw, bits)) {
        char vis[40];
        int pos = snprintf(vis, sizeof(vis), "[ ");
        for (int i = 0; i < 8; i++) {
            pos += snprintf(vis + pos, sizeof(vis) - pos, "%s ", bits[i] ? "■" : "·");
        }
        snprintf(vis + pos, sizeof(vis) - pos, "]");

        Serial.printf("[YAHBOOM I2C1] Raw: 0x%02X  Bin: [ %d %d %d %d %d %d %d %d ]  Visual: %s\n",
                      raw, bits[0], bits[1], bits[2], bits[3], bits[4], bits[5], bits[6], bits[7], vis);
    } else {
        Serial.println("[YAHBOOM I2C1] Communication error at 0x12! Check wiring on SDA 16 / SCL 15.");
    }
}

// -----------------------------------------------------------------------------
//  COLOR SENSORS (Col1: LDR 9, LED 11 | Col2: LDR 10, LED 3)
// -----------------------------------------------------------------------------
void initColorSensors() {
    pinMode(PIN_COL1_LDR, INPUT);
    pinMode(PIN_COL2_LDR, INPUT);
    analogReadResolution(12); // 12-bit ADC (0..4095)

    setColorLeds(0, 0, 0);
    Serial.println("[COLOR] Initialized Col1 (LDR 9, LED 11) & Col2 (LDR 10, LED 3).");
}

uint16_t sampleLdrAverage(uint8_t ldrPin, uint8_t samples = 8) {
    uint32_t sum = 0;
    analogRead(ldrPin);
    analogRead(ldrPin);
    for (uint8_t i = 0; i < samples; i++) {
        sum += analogRead(ldrPin);
        delay(2);
    }
    return (uint16_t)(sum / samples);
}

void testColorSensors() {
    Serial.println("\n=======================================================");
    Serial.println("  COLOR SENSORS CALIBRATION & TEST (Col1 & Col2)");
    Serial.println("=======================================================");
    Serial.println("Col1: LDR = GPIO 9,  WS2812B = GPIO 11");
    Serial.println("Col2: LDR = GPIO 10, WS2812B = GPIO 3");
    Serial.println("Running RGBW Reflection Test (Dark -> Red -> Green -> Blue -> White)...");

    // 1. Dark (Ambient)
    setColorLeds(0, 0, 0);
    delay(70);
    uint16_t c1_dark = sampleLdrAverage(PIN_COL1_LDR);
    uint16_t c2_dark = sampleLdrAverage(PIN_COL2_LDR);

    // 2. Red
    setColorLeds(255, 0, 0);
    delay(70);
    uint16_t c1_red = sampleLdrAverage(PIN_COL1_LDR);
    uint16_t c2_red = sampleLdrAverage(PIN_COL2_LDR);

    // 3. Green
    setColorLeds(0, 255, 0);
    delay(70);
    uint16_t c1_green = sampleLdrAverage(PIN_COL1_LDR);
    uint16_t c2_green = sampleLdrAverage(PIN_COL2_LDR);

    // 4. Blue
    setColorLeds(0, 0, 255);
    delay(70);
    uint16_t c1_blue = sampleLdrAverage(PIN_COL1_LDR);
    uint16_t c2_blue = sampleLdrAverage(PIN_COL2_LDR);

    // 5. White
    setColorLeds(200, 200, 200);
    delay(70);
    uint16_t c1_white = sampleLdrAverage(PIN_COL1_LDR);
    uint16_t c2_white = sampleLdrAverage(PIN_COL2_LDR);

    setColorLeds(0, 0, 0);

    Serial.println("\n--- [COLOR SENSOR 1 (LDR: GPIO 9, LED: GPIO 11)] ---");
    Serial.printf("  Ambient (Dark): %4u\n", c1_dark);
    Serial.printf("  Red Reflected:  %4u  (Delta: %+d)\n", c1_red, (int)c1_red - (int)c1_dark);
    Serial.printf("  Green Reflected:%4u  (Delta: %+d)\n", c1_green, (int)c1_green - (int)c1_dark);
    Serial.printf("  Blue Reflected: %4u  (Delta: %+d)\n", c1_blue, (int)c1_blue - (int)c1_dark);
    Serial.printf("  White Reflected:%4u  (Delta: %+d)\n", c1_white, (int)c1_white - (int)c1_dark);

    Serial.println("\n--- [COLOR SENSOR 2 (LDR: GPIO 10, LED: GPIO 3)] ---");
    Serial.printf("  Ambient (Dark): %4u\n", c2_dark);
    Serial.printf("  Red Reflected:  %4u  (Delta: %+d)\n", c2_red, (int)c2_red - (int)c2_dark);
    Serial.printf("  Green Reflected:%4u  (Delta: %+d)\n", c2_green, (int)c2_green - (int)c2_dark);
    Serial.printf("  Blue Reflected: %4u  (Delta: %+d)\n", c2_blue, (int)c2_blue - (int)c2_dark);
    Serial.printf("  White Reflected:%4u  (Delta: %+d)\n", c2_white, (int)c2_white - (int)c2_dark);

    int d1_r = abs((int)c1_red - (int)c1_dark);
    int d1_g = abs((int)c1_green - (int)c1_dark);
    int d1_b = abs((int)c1_blue - (int)c1_dark);
    const char* col1_name = (d1_r > d1_g && d1_r > d1_b) ? "RED" :
                            (d1_g > d1_r && d1_g > d1_b) ? "GREEN" :
                            (d1_b > d1_r && d1_b > d1_g) ? "BLUE" : "UNDETERMINED";

    int d2_r = abs((int)c2_red - (int)c2_dark);
    int d2_g = abs((int)c2_green - (int)c2_dark);
    int d2_b = abs((int)c2_blue - (int)c2_dark);
    const char* col2_name = (d2_r > d2_g && d2_r > d2_b) ? "RED" :
                            (d2_g > d2_r && d2_g > d2_b) ? "GREEN" :
                            (d2_b > d2_r && d2_b > d2_g) ? "BLUE" : "UNDETERMINED";

    Serial.println("-------------------------------------------------------");
    Serial.printf("Col1 Detected Dominant Reflection: %s\n", col1_name);
    Serial.printf("Col2 Detected Dominant Reflection: %s\n", col2_name);
    Serial.println("=======================================================\n");
}

// -----------------------------------------------------------------------------
//  I2C SCANNER (Both I2C0 and I2C1)
// -----------------------------------------------------------------------------
void scanBothI2CBuses() {
    Serial.println("\n=======================================================");
    Serial.println("  I2C BUS SCANNER (I2C0 & I2C1)");
    Serial.println("=======================================================");

    // Bus 0
    Serial.printf("[I2C0] Scanning Wire (SDA=GPIO %d, SCL=GPIO %d)...\n", I2C0_SDA_PIN, I2C0_SCL_PIN);
    uint8_t count0 = 0;
    for (uint8_t addr = 1; addr < 127; addr++) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf("  [+] Found device on I2C0 at 0x%02X", addr);
            if (addr == 0x68 || addr == 0x69) Serial.print(" <-- BMI160 / IMU");
            else if (addr == TOFR_I2C_ADDR) Serial.print(" <-- VL53L0X ToF Right (tofr, XSHUT 14)");
            else if (addr == TOFL_I2C_ADDR) Serial.print(" <-- VL53L0X ToF Left (tofl, XSHUT 13)");
            else if (addr == TOF_FRONT_ADDR) Serial.print(" <-- VL53L0X ToF Front (No XSHUT)");
            else if (addr == 0x29) Serial.print(" <-- VL53L0X Default Boot Address");
            else if (addr == OLED_I2C_ADDR || addr == 0x3D) Serial.print(" <-- SSD1306 OLED");
            else if (addr == 0x40) Serial.print(" <-- PCA9685");
            Serial.println();
            count0++;
        }
    }
    if (count0 == 0) Serial.println("  [!] No devices on I2C0.");

    // Bus 1
    Serial.printf("\n[I2C1] Scanning Wire1 (SDA=GPIO %d, SCL=GPIO %d)...\n", I2C1_SDA_PIN, I2C1_SCL_PIN);
    uint8_t count1 = 0;
    for (uint8_t addr = 1; addr < 127; addr++) {
        Wire1.beginTransmission(addr);
        if (Wire1.endTransmission() == 0) {
            Serial.printf("  [+] Found device on I2C1 at 0x%02X", addr);
            if (addr == YAHBOOM_I2C_ADDR) Serial.print(" <-- Yahboom Line Sensor!");
            Serial.println();
            count1++;
        }
    }
    if (count1 == 0) Serial.println("  [!] No devices on I2C1.");
    Serial.println("=======================================================\n");
}

// -----------------------------------------------------------------------------
//  INTERACTIVE SERIAL MENU & AUTOMATED TEST
// -----------------------------------------------------------------------------
void printMenu() {
    Serial.println("\n============================================================");
    Serial.println("       EN2533 Zeven ESP32-S3 Hardware Diagnostic Menu       ");
    Serial.println("============================================================");
    Serial.println("PINS CONFIGURED (MATCHED TO MAIN ROBOT PROGRAM):");
    Serial.printf("  Buzzer:             GPIO %d\n", BUZZER_PIN);
    Serial.printf("  I2C0 (BMI160/ToF):  SDA = GPIO %d, SCL = GPIO %d\n", I2C0_SDA_PIN, I2C0_SCL_PIN);
    Serial.printf("    • BMI160 IMU:     Addr: 0x%02X\n", bmi160_addr);
    Serial.printf("    • ToF Front:      No XSHUT (Always On) -> Addr: 0x%02X\n", TOF_FRONT_ADDR);
    Serial.printf("    • ToF Right:      XSHUT = GPIO %d      -> Addr: 0x%02X\n", PIN_TOFR_XSHUT, TOFR_I2C_ADDR);
    Serial.printf("    • ToF Left:       XSHUT = GPIO %d      -> Addr: 0x%02X\n", PIN_TOFL_XSHUT, TOFL_I2C_ADDR);
    Serial.printf("  I2C1 (Yahboom):     SDA = GPIO %d, SCL = GPIO %d (Addr: 0x%02X)\n",
                  I2C1_SDA_PIN, I2C1_SCL_PIN, YAHBOOM_I2C_ADDR);
    Serial.printf("  Color Sensor 1:     LDR = GPIO %d, WS2812B = GPIO %d\n", PIN_COL1_LDR, PIN_COL1_WS2812);
    Serial.printf("  Color Sensor 2:     LDR = GPIO %d, WS2812B = GPIO %d\n", PIN_COL2_LDR, PIN_COL2_WS2812);
    Serial.printf("  OLED (SSD1306):     I2C0 Addr: 0x%02X  [%s]\n", OLED_I2C_ADDR, oled_ok ? "OK" : "NOT FOUND");
    Serial.printf("  Buttons:            B0 = GPIO %d, B1 = GPIO %d (active LOW)\n", PIN_BUTTON0, PIN_BUTTON1);
    Serial.printf("  Indicator LED:      WS2812B = GPIO %d\n", PIN_INDICATOR_WS2812);
    Serial.println("------------------------------------------------------------");
    Serial.println("SERVO MOTOR PINS (Check & Connect here according to main program):");
    for (int i = 0; i < NUM_TOTAL_SERVOS; i++) {
        Serial.printf("  [%d] %-26s (%-4s) -> CONNECT PIN: GPIO %-2d  [%s]\n",
                      i, servoList[i].label, servoList[i].legCode, servoList[i].pin, servoList[i].mainChanName);
    }

    Serial.printf("\nCurrently Selected Servo: [%d] %s -> CONNECT TO GPIO %d\n",
                  selectedServo, servoList[selectedServo].label, servoList[selectedServo].pin);
    Serial.println("------------------------------------------------------------");
    Serial.println("COMMANDS:");
    Serial.println("  [Servo Safe Movement]");
    Serial.println("  'v'       : MOVE SELECTED SERVO ONLY +/-20 deg (90 -> 70 -> 110 -> 90)");
    Serial.println("  'n'       : NEXT SERVO: Advance to next motor & move +/-20 deg");
    Serial.println("  'w'       : Sequential test of ALL 10 servos (+/-20 deg each)");
    Serial.println("  '0'..'9'  : Select motor [0] to [9] to check pin connection");
    Serial.println("  'c'       : Center ALL 10 servos to 90 deg (Safe Alignment)");
    Serial.println("  'g'       : Test Gripper sequence (GPIO 4: Open -> Grip -> Open)");
    Serial.println("  'm' / 'x' : Move all servos to 0 deg / 180 deg");
    Serial.println("  '+' / '-' : Manual fine trim selected servo angle by 5 deg");
    Serial.println("  'a <deg>' : Set selected servo angle directly (e.g. 'a 85', 'a 95')");
    Serial.println("  [Sensors & Peripherals]");
    Serial.println("  'd'       : Read 3x ToF Sensors once (Left, Front, Right in mm)");
    Serial.println("  'D'       : Toggle continuous live ToF distance streaming");
    Serial.println("  'y'       : Read Yahboom Line Sensor once (I2C1: SDA 16, SCL 15)");
    Serial.println("  'Y'       : Toggle continuous live Yahboom tracking stream");
    Serial.println("  'k'       : Run Color Sensors RGB reflection calibration cycle");
    Serial.println("  'K'       : Toggle continuous live LDR analog streaming");
    Serial.println("  'i'       : Read BMI160 IMU once");
    Serial.println("  'I'       : Toggle continuous live BMI160 pitch/roll stream");
    Serial.println("  's'       : Scan BOTH I2C buses (I2C0 & I2C1)");
    Serial.println("  'b'       : Test Buzzer (active pulses + passive tone melody)");
    Serial.println("  'o'       : Test OLED (pixels, checkerboard, text, invert, frame time)");
    Serial.println("  'u'       : Test Buttons (press B0 then B1 within 5 s each)");
    Serial.println("  'U'       : Toggle live button monitor (serial + indicator LED + OLED)");
    Serial.println("  'l'       : Test Indicator LED (R, G, B, white, rainbow, blink)");
    Serial.println("  'l r g b' : Set Indicator LED colour (e.g. 'l 255 0 0', 'l 0 0 0' = off)");
    Serial.println("  [System]");
    Serial.println("  't'       : Run FULL Automated Self-Test (All components)");
    Serial.println("  'h' / '?' : Display this menu");
    Serial.println("============================================================\n");
}

// Print the self-test step header and mirror the progress on the OLED.
void selfTestStep(int n, const char *what) {
    constexpr int TOTAL = 9;
    Serial.printf("\n[%d/%d] Testing %s...\n", n, TOTAL, what);
    char big[8];
    snprintf(big, sizeof(big), "%d/%d", n, TOTAL);
    oledShowLines("SELF-TEST", big, what, "");
}

void runAutomatedSelfTest() {
    Serial.println("\n************************************************************");
    Serial.println("            STARTING AUTOMATED HARDWARE SELF-TEST           ");
    Serial.println("************************************************************");

    // 1. Buzzer
    selfTestStep(1, "Buzzer (GPIO 38)");
    testBuzzer();
    delay(400);

    // 2. I2C Scanner
    selfTestStep(2, "I2C0 & I2C1 scan");
    scanBothI2CBuses();
    delay(400);

    // 3. OLED (patterns, then it shows the remaining steps)
    selfTestStep(3, "SSD1306 OLED");
    testOLED();
    delay(400);

    // 4. Indicator LED
    selfTestStep(4, "Indicator LED");
    testIndicatorLed();
    delay(400);

    // 5. BMI160 IMU
    selfTestStep(5, "BMI160 IMU");
    if (initBMI160()) {
        BMI160Reading d;
        if (readBMI160Data(d)) {
            Serial.printf("  BMI160: Pitch=%+5.1f deg, Roll=%+5.1f deg\n", d.pitch, d.roll);
        }
    }
    delay(400);

    // 6. VL53L0X Distance Sensors (3 sensors)
    selfTestStep(6, "3x VL53L0X ToF");
    printToFReading();
    delay(400);

    // 7. Yahboom & Color Sensors
    selfTestStep(7, "Line & Color sensors");
    printYahboomReading();
    testColorSensors();
    delay(400);

    // 8. Physical buttons (interactive: press each within 5 s)
    selfTestStep(8, "Buttons B0 / B1");
    testButtons();
    delay(400);

    // 9. Servos (Gentle +/-20 deg only)
    selfTestStep(9, "10 servos +/-20 deg");
    centerAllServos();
    delay(400);
    verifyAllServosSequentially();
    testGripper();

    oledShowLines("SELF-TEST", "DONE", "See serial for", "PASS / FAIL details");
    Serial.println("\n************************************************************");
    Serial.println("              AUTOMATED SELF-TEST COMPLETED                 ");
    Serial.println("************************************************************\n");
}

// -----------------------------------------------------------------------------
//  SETUP & LOOP
// -----------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n\n============================================================");
    Serial.println("      EN2533 Zeven ESP32-S3 Hardware Diagnostic Boot        ");
    Serial.println("============================================================");

    // 1. Buzzer Init & Quick Startup Beeps
    buzzerInit();
    buzzerBeep(70);
    delay(30);
    buzzerBeep(70);

    // 1b. WS2812B LEDs (Col1, Col2, Indicator) & Buttons (B0 = GPIO 40, B1 = GPIO 39)
    initLeds();
    setIndicator(0, 0, 64); // Dim blue while booting
    initButtons();

    // 2. I2C0 Bus Init (SDA 8, SCL 18)
    Wire.begin(I2C0_SDA_PIN, I2C0_SCL_PIN);
    Wire.setClock(400000);

    // 2b. SSD1306 OLED on I2C0 (first, so it shows the boot screen)
    if (initOLED()) {
        oledShowLines("EN2533 Zeven", "BOOTING", "Init sensors...", "");
    }

    // 3. BMI160 Init on I2C0
    initBMI160();

    // 4. 3× VL53L0X Distance Sensors Init on I2C0 (Front: No XSHUT, tofr: 14, tofl: 13)
    initToFSensors();

    // 5. I2C1 Bus Init (Yahboom: SDA 16, SCL 15)
    initYahboom();

    // 6. Color Sensors Init (Col1: 9/11, Col2: 10/3)
    initColorSensors();

    // 7. Servos Init (sets all 10 servos to 90 deg neutral)
    initServos();

    // 8. Boot done: green flash on the indicator, idle screen on the OLED
    setIndicator(0, 255, 0);
    delay(200);
    setIndicator(0, 0, 0);
    oledShowIdle();

    // 9. Display Interactive Menu
    printMenu();
}

void loop() {
    unsigned long now = millis();

    // Button debouncers (events are reported only in monitor mode)
    updateButtons(now);

    // Live continuous streaming
    if (now - lastStreamMs >= 100) {
        lastStreamMs = now;

        if (streamToF) {
            printToFReading();
        }

        if (streamIMU) {
            BMI160Reading d;
            if (readBMI160Data(d)) {
                Serial.printf("[BMI160] A:[%+5.2f, %+5.2f, %+5.2f]g | Pitch:%+5.1f Roll:%+5.1f\n",
                              d.ax, d.ay, d.az, d.pitch, d.roll);
            }
        }

        if (streamLine) {
            printYahboomReading();
        }

        if (streamColor) {
            uint16_t ldr1 = sampleLdrAverage(PIN_COL1_LDR, 4);
            uint16_t ldr2 = sampleLdrAverage(PIN_COL2_LDR, 4);
            Serial.printf("[COLOR STREAM] Col1 LDR(9): %4u | Col2 LDR(10): %4u\n", ldr1, ldr2);
        }
    }

    // Process incoming serial commands
    if (Serial.available()) {
        String line = Serial.readStringUntil('\n');
        line.trim();
        if (line.length() == 0) return;

        char cmd = line.charAt(0);

        if (cmd >= '0' && cmd <= '9') {
            selectedServo = cmd - '0';
            Serial.println("\n------------------------------------------------------------");
            Serial.printf("SELECTED MOTOR [%d]: %s\n", selectedServo, servoList[selectedServo].label);
            Serial.printf("  • CONNECT TO PIN: GPIO %d\n", servoList[selectedServo].pin);
            Serial.printf("  • Main Program:   %s\n", servoList[selectedServo].mainChanName);
            Serial.printf("  • Joint Code:     %s\n", servoList[selectedServo].legCode);
            Serial.printf("  • Current Angle:  %.1f deg\n", servoList[selectedServo].angle);
            Serial.println("  • Send 'v' to move this servo +/-20 deg, or 'n' for next motor!");
            Serial.println("------------------------------------------------------------");
        }
        else if (cmd == 'v' || cmd == 'V') {
            verifyServo20Deg(selectedServo);
        }
        else if (cmd == 'n' || cmd == 'N') {
            selectedServo = (selectedServo + 1) % NUM_TOTAL_SERVOS;
            verifyServo20Deg(selectedServo);
        }
        else if (cmd == 'w' || cmd == 'W') {
            verifyAllServosSequentially();
        }
        else if (cmd == '+') {
            float newAngle = constrain(servoList[selectedServo].angle + 5.0f, 0.0f, 180.0f);
            setServoAngle(selectedServo, newAngle);
            Serial.printf("Motor [%d] (%s, GPIO %d) -> %.1f deg\n",
                          selectedServo, servoList[selectedServo].label, servoList[selectedServo].pin, newAngle);
        }
        else if (cmd == '-') {
            float newAngle = constrain(servoList[selectedServo].angle - 5.0f, 0.0f, 180.0f);
            setServoAngle(selectedServo, newAngle);
            Serial.printf("Motor [%d] (%s, GPIO %d) -> %.1f deg\n",
                          selectedServo, servoList[selectedServo].label, servoList[selectedServo].pin, newAngle);
        }
        else if (cmd == 'a' || cmd == 'A') {
            String arg = line.substring(1);
            arg.trim();
            if (arg.length() > 0) {
                float targetAngle = arg.toFloat();
                setServoAngle(selectedServo, targetAngle);
                Serial.printf("Motor [%d] (%s, GPIO %d) -> %.1f deg\n",
                              selectedServo, servoList[selectedServo].label, servoList[selectedServo].pin, targetAngle);
            } else {
                Serial.println("Usage: a <angle> (e.g. 'a 85', 'a 90', 'a 95')");
            }
        }
        else if (cmd == 'c' || cmd == 'C') {
            centerAllServos();
        }
        else if (cmd == 'm' || cmd == 'M') {
            Serial.println("\n[ACTION] Moving ALL servos to 0 deg (min pulse: 500 us)...");
            for (int i = 0; i < NUM_TOTAL_SERVOS; i++) setServoAngle(i, 0.0f);
        }
        else if (cmd == 'x' || cmd == 'X') {
            Serial.println("\n[ACTION] Moving ALL servos to 180 deg (max pulse: 2500 us)...");
            for (int i = 0; i < NUM_TOTAL_SERVOS; i++) setServoAngle(i, 180.0f);
        }
        else if (cmd == 'g' || cmd == 'G') {
            testGripper();
        }
        else if (cmd == 'b' || cmd == 'B') {
            testBuzzer();
        }
        else if (cmd == 's' || cmd == 'S') {
            scanBothI2CBuses();
        }
        else if (cmd == 'd') {
            printToFReading();
        }
        else if (cmd == 'D') {
            streamToF = !streamToF;
            Serial.printf("[ToF] Continuous distance streaming: %s\n", streamToF ? "STARTED" : "STOPPED");
        }
        else if (cmd == 'y') {
            printYahboomReading();
        }
        else if (cmd == 'Y') {
            streamLine = !streamLine;
            Serial.printf("[LINE] Continuous Yahboom streaming: %s\n", streamLine ? "STARTED" : "STOPPED");
        }
        else if (cmd == 'k') {
            testColorSensors();
        }
        else if (cmd == 'K') {
            streamColor = !streamColor;
            Serial.printf("[COLOR] Continuous LDR streaming: %s\n", streamColor ? "STARTED" : "STOPPED");
        }
        else if (cmd == 'i') {
            BMI160Reading d;
            if (readBMI160Data(d)) {
                Serial.printf("[BMI160] Accel:[%+5.2f, %+5.2f, %+5.2f]g | Gyro:[%+5.1f, %+5.1f, %+5.1f]dps | Pitch:%+5.1f Roll:%+5.1f\n",
                              d.ax, d.ay, d.az, d.gx, d.gy, d.gz, d.pitch, d.roll);
            }
        }
        else if (cmd == 'I') {
            streamIMU = !streamIMU;
            Serial.printf("[IMU] Continuous BMI160 streaming: %s\n", streamIMU ? "STARTED" : "STOPPED");
        }
        else if (cmd == 'o' || cmd == 'O') {
            testOLED();
        }
        else if (cmd == 'u') {
            testButtons();
        }
        else if (cmd == 'U') {
            setButtonMonitor(!monitorButtons);
        }
        else if (cmd == 'l' || cmd == 'L') {
            int r, g, b;
            if (sscanf(line.c_str() + 1, "%d %d %d", &r, &g, &b) == 3) {
                setIndicator(constrain(r, 0, 255), constrain(g, 0, 255), constrain(b, 0, 255));
                Serial.printf("[LED] Indicator (GPIO %d) set to R=%d G=%d B=%d\n", PIN_INDICATOR_WS2812,
                              constrain(r, 0, 255), constrain(g, 0, 255), constrain(b, 0, 255));
            } else {
                testIndicatorLed();
            }
        }
        else if (cmd == 't' || cmd == 'T') {
            runAutomatedSelfTest();
        }
        else if (cmd == 'h' || cmd == 'H' || cmd == '?') {
            printMenu();
        }
        else {
            Serial.printf("Unknown command '%c'. Send 'h' for help.\n", cmd);
        }
    }
}
