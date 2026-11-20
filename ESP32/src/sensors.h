#pragma once
// =============================================================================
//  sensors.h  –  All Sensor Reads for EN2533 Zeven Quadruped (ESP32-S3)
//
//  Hardware Allocation:
//    • I2C0 (Wire  - SDA 8, SCL 18):  Bosch BMI160 IMU (0x68) +
//                                     3× VL53L0X ToF Sensors:
//                                       - Front: No XSHUT -> Remapped to 0x32
//                                       - Left:  XSHUT 14 -> Remapped to 0x31
//                                       - Right: XSHUT 13 -> Remapped to 0x30
//    • I2C1 (Wire1 - SDA 16, SCL 15): Yahboom 8-ch IR Line Sensor (0x12, reg 0x30)
//    • Dual Color Sensors:            Col1 (LDR 9, WS2812B 11)
//                                     Col2 (LDR 10, WS2812B 12)
// =============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <FastLED.h>
#include <cmath>
#include "config.h"

// ---------------------------------------------------------------------------
//  BMI160 Register Definitions (Lightweight Direct I2C Driver)
// ---------------------------------------------------------------------------
constexpr uint8_t BMI160_REG_CHIPID          = 0x00;
constexpr uint8_t BMI160_REG_DATA_0          = 0x0C;
constexpr uint8_t BMI160_REG_ACC_RANGE       = 0x41;
constexpr uint8_t BMI160_REG_GYR_RANGE       = 0x43;
constexpr uint8_t BMI160_REG_CMD             = 0x7E;
constexpr uint8_t BMI160_CMD_ACC_MODE_NORMAL = 0x11;
constexpr uint8_t BMI160_CMD_GYR_MODE_NORMAL = 0x15;

// ---------------------------------------------------------------------------
//  Internal Sensor State
// ---------------------------------------------------------------------------
namespace _sns {
    // Yahboom IR line tracker (I2C1: 0x12, reg 0x30)
    inline uint8_t irRawByte       = 0;
    inline float   irVals[8]       = {};   // 0.0 = no line, 1.0 = line

    // 3× VL53L0X ToF (0 = Front, 1 = Left, 2 = Right)
    inline Adafruit_VL53L0X tofSensor[3];
    inline uint16_t         tofMm[3]   = {0xFFFF, 0xFFFF, 0xFFFF};
    inline bool             tofOk[3]   = {false, false, false};

    // Bosch BMI160 IMU (I2C0: 0x68 / 0x69)
    inline uint8_t bmi160_addr = BMI160_ADDR;
    inline bool    imuOk       = false;
    inline int16_t ax=0, ay=0, az=0; // milli-g (1000 = 1g)
    inline int16_t gx=0, gy=0, gz=0; // milli-deg/s (1000 = 1 deg/s)

    // FastLED Dual Color Sensors
    inline CRGB     ledsCol1[1];
    inline CRGB     ledsCol2[1];
    inline uint8_t  detectedColor = 0;  // 0=Red, 1=Green, 2=Blue
    inline uint16_t avgR = 0, avgG = 0, avgB = 0;
    inline bool     colorMeasured = false;
}

// ---------------------------------------------------------------------------
//  BMI160 Helper Functions
// ---------------------------------------------------------------------------
inline bool _initBMI160() {
    using namespace _sns;
    // Check address 0x68, then 0x69
    bmi160_addr = 0x68;
    Wire.beginTransmission(bmi160_addr);
    Wire.write(BMI160_REG_CHIPID);
    if (Wire.endTransmission() != 0 || Wire.requestFrom(bmi160_addr, (uint8_t)1) != 1) {
        bmi160_addr = 0x69;
        Wire.beginTransmission(bmi160_addr);
        Wire.write(BMI160_REG_CHIPID);
        if (Wire.endTransmission() != 0 || Wire.requestFrom(bmi160_addr, (uint8_t)1) != 1) {
            Serial.println("[WARN] BMI160 IMU not responding at 0x68 or 0x69 on I2C0!");
            imuOk = false;
            return false;
        }
    }
    uint8_t chipId = Wire.read();
    if (chipId != 0xD1 && chipId != 0xD8) {
        Serial.printf("[WARN] BMI160 unknown Chip ID: 0x%02X\n", chipId);
    }

    // Power on Accel & Gyro in normal mode
    Wire.beginTransmission(bmi160_addr);
    Wire.write(BMI160_REG_CMD);
    Wire.write(BMI160_CMD_ACC_MODE_NORMAL);
    Wire.endTransmission();
    delay(10);

    Wire.beginTransmission(bmi160_addr);
    Wire.write(BMI160_REG_CMD);
    Wire.write(BMI160_CMD_GYR_MODE_NORMAL);
    Wire.endTransmission();
    delay(50);

    // Range: Accel = +/-4g (0x05), Gyro = +/-500 deg/s (0x02)
    Wire.beginTransmission(bmi160_addr);
    Wire.write(BMI160_REG_ACC_RANGE);
    Wire.write(0x05);
    Wire.endTransmission();

    Wire.beginTransmission(bmi160_addr);
    Wire.write(BMI160_REG_GYR_RANGE);
    Wire.write(0x02);
    Wire.endTransmission();

    imuOk = true;
    Serial.printf("[OK] BMI160 IMU initialized at 0x%02X on I2C0 (+/-4g, +/-500dps).\n", bmi160_addr);
    return true;
}

// ---------------------------------------------------------------------------
//  Sensors Initialization
// ---------------------------------------------------------------------------
inline bool sensors_begin() {
    using namespace _sns;

    Serial.println("\n[SENSORS] Initializing Dual I2C Buses & Peripherals...");

    // 1. Initialize I2C0 (SDA 8, SCL 18, 400kHz) for BMI160 & ToF
    Wire.begin(I2C0_SDA, I2C0_SCL);
    Wire.setClock(400000);
    Wire.setTimeOut(25);

    // 2. Initialize I2C1 (SDA 16, SCL 15, 400kHz) for Yahboom Line Tracker
    Wire1.begin(I2C1_SDA, I2C1_SCL);
    Wire1.setClock(400000);
    Wire1.setTimeOut(25);

    // 3. Initialize BMI160 on I2C0
    _initBMI160();

    // 4. Initialize 3× VL53L0X ToF Sensors on I2C0 (Step-up unique addresses)
    //    Index 0 = Front (No XSHUT -> 0x32)
    //    Index 1 = Left  (XSHUT GPIO 14 -> 0x31)
    //    Index 2 = Right (XSHUT GPIO 13 -> 0x30)
    pinMode(PIN_TOFL_XSHUT, OUTPUT);
    pinMode(PIN_TOFR_XSHUT, OUTPUT);

    // Hardware shutdown for Left and Right sensors
    digitalWrite(PIN_TOFL_XSHUT, LOW);
    digitalWrite(PIN_TOFR_XSHUT, LOW);
    delay(20);

    // Step A: Only Front ToF is powered at default 0x29. Initialize & remap to 0x32
    tofOk[0] = tofSensor[0].begin(TOF_FRONT_ADDR, false, &Wire);
    if (tofOk[0]) {
        tofSensor[0].startRangeContinuous(33);
        Serial.printf("[OK] ToF #0 (Front, No XSHUT) remapped to 0x%02X\n", TOF_FRONT_ADDR);
    } else {
        Serial.println("[WARN] ToF #0 (Front) not responding at default 0x29!");
    }

    // Step B: Wake Left ToF, remap to 0x31
    digitalWrite(PIN_TOFL_XSHUT, HIGH);
    delay(15);
    tofOk[1] = tofSensor[1].begin(TOFL_ADDR, false, &Wire);
    if (tofOk[1]) {
        tofSensor[1].startRangeContinuous(33);
        Serial.printf("[OK] ToF #1 (Left, GPIO %d) remapped to 0x%02X\n", PIN_TOFL_XSHUT, TOFL_ADDR);
    } else {
        Serial.printf("[WARN] ToF #1 (Left, GPIO %d) not found!\n", PIN_TOFL_XSHUT);
    }

    // Step C: Wake Right ToF, remap to 0x30
    digitalWrite(PIN_TOFR_XSHUT, HIGH);
    delay(15);
    tofOk[2] = tofSensor[2].begin(TOFR_ADDR, false, &Wire);
    if (tofOk[2]) {
        tofSensor[2].startRangeContinuous(33);
        Serial.printf("[OK] ToF #2 (Right, GPIO %d) remapped to 0x%02X\n", PIN_TOFR_XSHUT, TOFR_ADDR);
    } else {
        Serial.printf("[WARN] ToF #2 (Right, GPIO %d) not found!\n", PIN_TOFR_XSHUT);
    }

    // 5. Initialize Dual Reflective Color Sensors
    pinMode(PIN_COL1_LDR, INPUT);
    pinMode(PIN_COL2_LDR, INPUT);
    analogReadResolution(12); // ESP32-S3 12-bit ADC (0..4095)

    FastLED.addLeds<WS2812B, PIN_COL1_WS2812, GRB>(ledsCol1, 1);
    FastLED.addLeds<WS2812B, PIN_COL2_WS2812, GRB>(ledsCol2, 1);
    FastLED.clear(true);

    Serial.println("[OK] Sensors initialized successfully.");
    return true;
}

// ---------------------------------------------------------------------------
//  High-Frequency Sensors Read (Called inside gait/control loop)
// ---------------------------------------------------------------------------
inline void sensors_read() {
    using namespace _sns;

    // ── 1. Yahboom 8-Channel Line Sensor on I2C1 (Wire1: 0x12, reg 0x30) ────
    Wire1.beginTransmission(YAHBOOM_I2C_ADDR);
    Wire1.write(YAHBOOM_REG_ADDR);
    Wire1.endTransmission();

    if (Wire1.requestFrom((uint8_t)YAHBOOM_I2C_ADDR, (uint8_t)1) == 1) {
        irRawByte = Wire1.read();
        for (int i = 0; i < 8; i++) {
            irVals[i] = ((irRawByte >> (7 - i)) & 0x01) ? 1.0f : 0.0f;
        }
    }

    // ── 2. 3× VL53L0X ToF (Non-blocking continuous poll on Wire) ────────────
    for (int i = 0; i < 3; i++) {
        if (!tofOk[i]) { tofMm[i] = 0xFFFF; continue; }
        if (tofSensor[i].isRangeComplete()) {
            uint16_t range = tofSensor[i].readRangeResult();
            // Reading < 10 mm indicates out-of-range (distance > max detection range)
            tofMm[i] = (range >= 10 && range < 8190) ? range : 0xFFFF;
        }
    }

    // ── 3. Bosch BMI160 6-Axis IMU on I2C0 (Wire: 0x68) ────────────────────
    if (imuOk) {
        Wire.beginTransmission(bmi160_addr);
        Wire.write(BMI160_REG_DATA_0);
        if (Wire.endTransmission() == 0 && Wire.requestFrom(bmi160_addr, (uint8_t)12) == 12) {
            int16_t raw_gx = (int16_t)(Wire.read() | (Wire.read() << 8));
            int16_t raw_gy = (int16_t)(Wire.read() | (Wire.read() << 8));
            int16_t raw_gz = (int16_t)(Wire.read() | (Wire.read() << 8));
            int16_t raw_ax = (int16_t)(Wire.read() | (Wire.read() << 8));
            int16_t raw_ay = (int16_t)(Wire.read() | (Wire.read() << 8));
            int16_t raw_az = (int16_t)(Wire.read() | (Wire.read() << 8));

            // Scale to milli-units (milli-g and milli-deg/s) to match telemetry
            ax = (int16_t)((float)raw_ax * 1000.0f / 8192.0f);
            ay = (int16_t)((float)raw_ay * 1000.0f / 8192.0f);
            az = (int16_t)((float)raw_az * 1000.0f / 8192.0f);
            gx = (int16_t)((float)raw_gx * 1000.0f / 65.5f);
            gy = (int16_t)((float)raw_gy * 1000.0f / 65.5f);
            gz = (int16_t)((float)raw_gz * 1000.0f / 65.5f);
        }
    }
}

// ---------------------------------------------------------------------------
//  On-Demand Reflective Color Detection (Col1: LDR 9/LED 11, Col2: LDR 10/LED 12)
//  Returns: 0 for Red, 1 for Green, 2 for Blue
// ---------------------------------------------------------------------------
inline uint8_t sensors_read_color() {
    using namespace _sns;

    const uint8_t rgb[3][3] = {
        {255, 0, 0},   // Red
        {0, 255, 0},   // Green
        {0, 0, 255}    // Blue
    };
    float colorAvg[3] = {0.0f, 0.0f, 0.0f};

    for (int c = 0; c < 3; c++) {
        ledsCol1[0] = CRGB(rgb[c][0], rgb[c][1], rgb[c][2]);
        ledsCol2[0] = CRGB(rgb[c][0], rgb[c][1], rgb[c][2]);
        FastLED.show();
        delay(40); // Optical settling

        uint32_t sum = 0;
        for (int i = 0; i < 8; i++) {
            sum += analogRead(PIN_COL1_LDR);
            delay(2);
        }
        colorAvg[c] = sum / 8.0f;
    }

    // Turn off LEDs
    ledsCol1[0] = CRGB::Black;
    ledsCol2[0] = CRGB::Black;
    FastLED.show();

    avgR = (uint16_t)colorAvg[0];
    avgG = (uint16_t)colorAvg[1];
    avgB = (uint16_t)colorAvg[2];

    float maxVal = colorAvg[0];
    detectedColor = 0;
    if (colorAvg[1] > maxVal) { maxVal = colorAvg[1]; detectedColor = 1; }
    if (colorAvg[2] > maxVal) { maxVal = colorAvg[2]; detectedColor = 2; }
    colorMeasured = true;

    // Indicate detected color on Col2 LED for 700ms
    if (detectedColor == 0)      ledsCol2[0] = CRGB::Red;
    else if (detectedColor == 1) ledsCol2[0] = CRGB::Green;
    else                         ledsCol2[0] = CRGB::Blue;
    FastLED.show();
    delay(700);
    ledsCol2[0] = CRGB::Black;
    FastLED.show();

    return detectedColor;
}

// ===========================================================================
//  HEX & Data Accessor Functions
// ===========================================================================

inline const char* sensors_get_ir_hex() {
    static char buf[16];
    snprintf(buf, sizeof(buf), "0x%02X", _sns::irRawByte);
    return buf;
}

inline const float* sensors_get_ir_vals() { return _sns::irVals; }

inline const char* sensors_get_tof_hex(int n) {
    if (n < 0 || n > 2) return "0xFFFF";
    static char buf[3][16];
    snprintf(buf[n], sizeof(buf[n]), "0x%04X", _sns::tofMm[n]);
    return buf[n];
}

inline uint16_t sensors_get_tof_mm(int n) {
    return (n >= 0 && n < 3) ? _sns::tofMm[n] : 0xFFFF;
}

inline const char* sensors_get_imu_hex() {
    static char buf[80];
    snprintf(buf, sizeof(buf),
        "AX:0x%04X AY:0x%04X AZ:0x%04X GX:0x%04X GY:0x%04X GZ:0x%04X",
        (uint16_t)_sns::ax, (uint16_t)_sns::ay, (uint16_t)_sns::az,
        (uint16_t)_sns::gx, (uint16_t)_sns::gy, (uint16_t)_sns::gz);
    return buf;
}

inline bool sensors_get_pitch_roll(float &pitch, float &roll) {
    using namespace _sns;
    if (!imuOk) return false;
    float ax_g = (float)ax / 1000.0f;
    float ay_g = (float)ay / 1000.0f;
    float az_g = (float)az / 1000.0f;
    pitch = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * 180.0f / (float)M_PI;
    roll  = atan2f(ay_g, az_g) * 180.0f / (float)M_PI;
    return true;
}

inline const char* sensors_get_color_hex() {
    static char buf[64];
    snprintf(buf, sizeof(buf),
        "COLOR:0x%02X (R:0x%04X G:0x%04X B:0x%04X)",
        _sns::detectedColor, _sns::avgR, _sns::avgG, _sns::avgB);
    return buf;
}

inline uint8_t sensors_get_color_id() {
    return _sns::detectedColor;
}

struct SensorSnapshot {
    uint8_t  irMask;
    float    irVals[8];
    uint16_t tofMm[3];
    int16_t  ax, ay, az, gx, gy, gz;
    uint8_t  colorId;
    uint16_t cr, cg, cb;
};

inline SensorSnapshot sensors_snapshot() {
    using namespace _sns;
    SensorSnapshot s;
    s.irMask = irRawByte;
    memcpy(s.irVals, irVals, sizeof(s.irVals));
    memcpy(s.tofMm, tofMm, sizeof(s.tofMm));
    s.ax = ax; s.ay = ay; s.az = az;
    s.gx = gx; s.gy = gy; s.gz = gz;
    s.colorId = detectedColor;
    s.cr = avgR; s.cg = avgG; s.cb = avgB;
    return s;
}
