#pragma once
// =============================================================================
//  sensors.h  –  All sensor reads for EN2533 Zeven
//
//  Sensors:
//    • 8-channel IR line sensor array  (GPIO digital)
//    • 3× VL53L0X ToF distance sensors (I2C)
//    • MPU-6050 IMU                    (I2C)
//    • TCS34725 RGBW colour sensor     (I2C)
//
//  PUBLIC INTERFACE
//  ─────────────────
//  sensors_begin()           – initialise all hardware, returns false on error
//  sensors_read()            – read everything; call at ≤ 50 Hz
//  sensors_get_ir_hex()      – returns 8-bit IR bitmask as "0x??" hex string
//  sensors_get_ir_vals()     – returns raw 8-element float array [0.0..1.0]
//  sensors_get_tof_hex(n)    – distance of ToF sensor n as hex mm string "0x????"
//  sensors_get_tof_mm(n)     – distance in mm (uint16_t)
//  sensors_get_imu_hex()     – IMU 6-axis raw hex packet "AX:0x???? AY:... GZ:..."
//  sensors_get_color_hex()   – color RGBC as hex "R:0x???? G:0x???? B:0x???? C:0x????"
// =============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <FastLED.h>
#include "config.h"

// ---------------------------------------------------------------------------
//  Internal state (file-scope)
// ---------------------------------------------------------------------------
namespace _sns {
    // IR (I2C: 0x12, reg 0x30)
    inline uint8_t irRawByte       = 0;
    inline float   irVals[8]       = {};   // 0.0 = no line, 1.0 = line

    // ToF
    inline Adafruit_VL53L0X tofSensor[3];
    inline uint16_t         tofMm[3]   = {};
    inline bool             tofOk[3]   = {};

    // IMU
    inline Adafruit_MPU6050 imu;
    inline bool             imuOk      = false;
    inline int16_t          ax=0, ay=0, az=0;
    inline int16_t          gx=0, gy=0, gz=0;

    // FastLED + LDR Color Sensor
    inline CRGB     leds[1];
    inline CRGB     statusLeds[1];
    inline uint8_t  detectedColor = 0;  // 0=Red, 1=Green, 2=Blue
    inline uint16_t avgR = 0, avgG = 0, avgB = 0;
    inline bool     colorMeasured = false;
}


// ---------------------------------------------------------------------------
//  Initialisation
// ---------------------------------------------------------------------------
inline bool sensors_begin() {
    using namespace _sns;

    // NOTE: Wire.begin() is called by ServoController::begin() which runs first.
    // Calling it again here would reset the bus. Skip to avoid double-init.
    Wire.setClock(400000);

    // ── VL53L0X × 3  (step-up unique I2C addresses via XSHUT) ───────────
    // First, pull all XSHUT LOW → power-cycle all sensors
    for (int i = 0; i < 3; i++) { pinMode(TOF_XSHUT[i], OUTPUT); digitalWrite(TOF_XSHUT[i], LOW); }
    delay(10);
    // Bring up one at a time and assign address, then start continuous ranging
    for (int i = 0; i < 3; i++) {
        digitalWrite(TOF_XSHUT[i], HIGH);
        delay(10);
        tofOk[i] = tofSensor[i].begin(TOF_ADDR[i], false, &Wire);
        if (!tofOk[i]) {
            Serial.printf("[WARN] VL53L0X #%d not found\n", i);
        } else {
            // Continuous ranging: new measurement every ~33 ms, non-blocking poll
            tofSensor[i].startRangeContinuous(33);
        }
    }

    // ── MPU-6050 IMU ─────────────────────────────────────────────────────
    imuOk = imu.begin(IMU_ADDR, &Wire);
    if (!imuOk) Serial.println("[WARN] MPU-6050 not found");
    else {
        imu.setAccelerometerRange(MPU6050_RANGE_4_G);
        imu.setGyroRange(MPU6050_RANGE_500_DEG);
        imu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    }

    // ── WS2812B + LDR Color Sensor (FastLED) ──────────────────────────────
    pinMode(LDR_PIN, INPUT);
    analogReadResolution(12); // ESP32-S3 12-bit ADC (0..4095)
    FastLED.addLeds<WS2812B, COLOR_SENSOR1_LED_PIN, GRB>(leds, 1);
    FastLED.addLeds<WS2812B, WS2812_STATUS_PIN, GRB>(statusLeds, 1);
    leds[0] = CRGB::Black;
    statusLeds[0] = CRGB::Black;
    FastLED.show();

    return true;
}


// ---------------------------------------------------------------------------
//  Read high-frequency sensors (50 Hz gait loop)
//  Does NOT block for color sensing!
// ---------------------------------------------------------------------------
inline void sensors_read() {
    using namespace _sns;

    // ── 8-Channel I2C IR sensor array (addr 0x12, reg 0x30) ───────────────
    Wire.beginTransmission(IR_I2C_ADDR);
    Wire.write(IR_REG_ADDR);
    Wire.endTransmission();

    Wire.requestFrom((uint8_t)IR_I2C_ADDR, (uint8_t)1);
    while (Wire.available()) {
        irRawByte = Wire.read();
    }
    for (int i = 0; i < 8; i++) {
        irVals[i] = ((irRawByte >> (7 - i)) & 0x01) ? 1.0f : 0.0f;
    }

    // ── 3× VL53L0X ToF (non-blocking poll of continuous ranging) ─────────
    for (int i = 0; i < 3; i++) {
        if (!tofOk[i]) { tofMm[i] = 0xFFFF; continue; }
        // Only read if a new measurement is ready (no blocking wait)
        if (tofSensor[i].isRangeComplete()) {
            uint16_t range = tofSensor[i].readRangeResult();
            tofMm[i] = (range < 8190) ? range : 0xFFFF;
        }
        // else keep the previous value
    }

    // ── MPU-6050 IMU ──────────────────────────────────────────────────────
    if (imuOk) {
        sensors_event_t a_evt, g_evt, temp_evt;
        imu.getEvent(&a_evt, &g_evt, &temp_evt);
        ax = (int16_t)(a_evt.acceleration.x * 1000);
        ay = (int16_t)(a_evt.acceleration.y * 1000);
        az = (int16_t)(a_evt.acceleration.z * 1000);
        gx = (int16_t)(g_evt.gyro.x * 1000);
        gy = (int16_t)(g_evt.gyro.y * 1000);
        gz = (int16_t)(g_evt.gyro.z * 1000);
    }
}


// ---------------------------------------------------------------------------
//  On-Demand Color Detection (WS2812B FastLED + LDR)
//  Only runs when requested!
//  Returns: 0 for Red, 1 for Green, 2 for Blue
// ---------------------------------------------------------------------------
inline uint8_t sensors_read_color() {
    using namespace _sns;

    // Channels: Red, Green, Blue
    const uint32_t colorHexes[3] = {COLOR_HEX_R, COLOR_HEX_G, COLOR_HEX_B};
    float colorAvg[3] = {0.0f, 0.0f, 0.0f};

    for (int c = 0; c < 3; c++) {
        uint32_t hex = colorHexes[c];
        uint8_t r = (hex >> 16) & 0xFF;
        uint8_t g = (hex >> 8)  & 0xFF;
        uint8_t b = hex & 0xFF;

        leds[0] = CRGB(r, g, b);
        FastLED.show();
        delay(50); // brief optical & LDR settling delay

        uint32_t sum = 0;
        for (int i = 0; i < 10; i++) {
            uint16_t val = analogRead(LDR_PIN);
            if (i >= 2) {
                sum += val; // discard first 2 samples, sum next 8
            }
            delay(2);
        }
        colorAvg[c] = sum / 8.0f;
    }

    Serial.printf("[COLOR] R: %.1f, G: %.1f, B: %.1f\n", colorAvg[0], colorAvg[1], colorAvg[2]);

    // Turn off LED after measurement
    leds[0] = CRGB::Black;
    statusLeds[0] = CRGB::Black;
    FastLED.show();

    avgR = (uint16_t)colorAvg[0];
    avgG = (uint16_t)colorAvg[1];
    avgB = (uint16_t)colorAvg[2];

    // Find the color channel with the maximum value
    // 0 = Red, 1 = Green, 2 = Blue
    float maxVal = colorAvg[0];
    detectedColor = 0;
    if (colorAvg[1] > maxVal) {
        maxVal = colorAvg[1];
        detectedColor = 1;
    }
    if (colorAvg[2] > maxVal) {
        maxVal = colorAvg[2];
        detectedColor = 2;
    }

    colorMeasured = true;

    // Show the detected color on WS2812B at pin 48 for 1 second, then turn it off
    CRGB showColor = CRGB::Black;
    if (detectedColor == 0)      showColor = CRGB::Red;
    else if (detectedColor == 1) showColor = CRGB::Green;
    else if (detectedColor == 2) showColor = CRGB::Blue;

    statusLeds[0] = showColor;
    FastLED.show();

    delay(1000); // show color for 1 second

    statusLeds[0] = CRGB::Black;
    FastLED.show();

    return detectedColor;
}


// ===========================================================================
//  HEX accessor functions  (open interface, return raw hex)
// ===========================================================================

/**
 * sensors_get_ir_hex()
 * Returns the 8-channel IR sensor as a 1-byte bitmask in hex.
 * Example: "0xFF" means all 8 sensors detect the line.
 */
inline const char* sensors_get_ir_hex() {
    // FIX: use a dedicated static buffer per accessor so ArduinoJson
    // const char* pointers are never overwritten by subsequent calls.
    static char buf[16];
    snprintf(buf, sizeof(buf), "0x%02X", _sns::irRawByte);
    return buf;
}

/** Returns raw float array [0.0..1.0] for each IR sensor (S1..S8). */
inline const float* sensors_get_ir_vals() { return _sns::irVals; }

/**
 * sensors_get_tof_hex(n)
 * Returns distance of ToF sensor n (0,1,2) as a hex string in mm.
 * 0xFFFF means out of range / sensor error.
 * Example: "0x00C8" = 200 mm
 */
inline const char* sensors_get_tof_hex(int n) {
    if (n < 0 || n > 2) return "0xFFFF";
    // FIX: dedicated static buffers per sensor index
    static char buf[3][16];
    snprintf(buf[n], sizeof(buf[n]), "0x%04X", _sns::tofMm[n]);
    return buf[n];
}

/** Returns ToF distance in mm (0xFFFF = error). */
inline uint16_t sensors_get_tof_mm(int n) {
    return (n >= 0 && n < 3) ? _sns::tofMm[n] : 0xFFFF;
}

/**
 * sensors_get_imu_hex()
 * Returns 6-axis IMU data as a hex string.
 * Values are scaled ×1000 (milli-units) and stored as signed 16-bit hex.
 * Format: "AX:0x???? AY:0x???? AZ:0x???? GX:0x???? GY:0x???? GZ:0x????"
 */
inline const char* sensors_get_imu_hex() {
    // FIX: dedicated static buffer
    static char buf[80];
    snprintf(buf, sizeof(buf),
        "AX:0x%04X AY:0x%04X AZ:0x%04X GX:0x%04X GY:0x%04X GZ:0x%04X",
        (uint16_t)_sns::ax, (uint16_t)_sns::ay, (uint16_t)_sns::az,
        (uint16_t)_sns::gx, (uint16_t)_sns::gy, (uint16_t)_sns::gz);
    return buf;
}

/**
 * sensors_get_color_hex()
 * Returns detected color (0=RED, 1=GREEN, 2=BLUE) and raw channel averages as hex.
 * Format: "COLOR:0x00 (R:0x???? G:0x???? B:0x????)"
 */
inline const char* sensors_get_color_hex() {
    // FIX: dedicated static buffer
    static char buf[64];
    snprintf(buf, sizeof(buf),
        "COLOR:0x%02X (R:0x%04X G:0x%04X B:0x%04X)",
        _sns::detectedColor, _sns::avgR, _sns::avgG, _sns::avgB);
    return buf;
}

/** Returns detected color ID directly: 0 for Red, 1 for Green, 2 for Blue */
inline uint8_t sensors_get_color_id() {
    return _sns::detectedColor;
}

// Convenience: fill a JSON-ready struct
struct SensorSnapshot {
    uint8_t  irMask;
    float    irVals[8];
    uint16_t tofMm[3];
    int16_t  ax, ay, az, gx, gy, gz;
    uint8_t  colorId; // 0=Red, 1=Green, 2=Blue
    uint16_t cr, cg, cb;
};

inline SensorSnapshot sensors_snapshot() {
    using namespace _sns;
    SensorSnapshot s;
    s.irMask = irRawByte;
    memcpy(s.irVals, irVals, sizeof(s.irVals));
    memcpy(s.tofMm, tofMm, sizeof(s.tofMm));
    s.ax=ax; s.ay=ay; s.az=az;
    s.gx=gx; s.gy=gy; s.gz=gz;
    s.colorId = detectedColor;
    s.cr=avgR; s.cg=avgG; s.cb=avgB;
    return s;
}
