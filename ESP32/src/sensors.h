#pragma once
// =============================================================================
//  sensors.h – Modular Dual-I2C & Optical Sensor Manager for EN2533 Zeven
//  Target: ESP32-S3 (Dual-Core Xtensa LX7)
//
//  Hardware Allocation:
//    • I2C0 (Wire  - SDA 8, SCL 18 @ 400kHz):
//        - Bosch BMI160 6-Axis IMU (0x68)
//        - 3× VL53L0X Laser ToF Sensors:
//            Front: Remapped to 0x32 (No XSHUT)
//            Left:  Remapped to 0x31 (XSHUT GPIO 13)
//            Right: Remapped to 0x30 (XSHUT GPIO 14)
//    • I2C1 (Wire1 - SDA 16, SCL 15 @ 400kHz):
//        - Yahboom 8-Channel IR Line Tracker (0x12, Reg 0x30)
//    • Dual Color Sensors (Active Reflective):
//        - Col1: LDR (GPIO 9, ADC1) + WS2812B (GPIO 11)
//        - Col2: LDR (GPIO 10, ADC1) + WS2812B (GPIO 3)
// =============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <FastLED.h>
#include <cmath>
#include "config.h"
#include "settings.h"

// =============================================================================
//  1. Independent Modular Sensor Snapshots (Decoupled update rates)
// =============================================================================

// ── Line Tracking Junction Classification ───────────────────────────────────
enum class JunctionType : uint8_t {
    NONE       = 0, // Normal continuous line (tracking straight or gentle curve)
    T_JUNCTION = 1, // T-Junction or Cross (both left & right wings active)
    LEFT_TURN  = 2, // 90° Left Turn / Left branch (left wing active, right clear)
    RIGHT_TURN = 3, // 90° Right Turn / Right branch (right wing active, left clear)
    LINE_LOST  = 4  // No line detected (all sensors 0)
};

inline const char* junctionToString(JunctionType j) {
    switch (j) {
        case JunctionType::T_JUNCTION: return "T_JUNCTION";
        case JunctionType::LEFT_TURN:  return "LEFT_TURN";
        case JunctionType::RIGHT_TURN: return "RIGHT_TURN";
        case JunctionType::LINE_LOST:  return "LINE_LOST";
        default:                       return "NONE";
    }
}

// ── Line Tracking Sensor Data (Fast I2C1, e.g. 50-100 Hz, Pure Integers) ─────
struct LineSnapshot {
    uint32_t     timestamp_ms = 0;
    uint8_t      raw_mask     = 0;       // 8-bit sensor bitmask (1 = line detected)
    uint8_t      vals[8]      = {};      // Binary 0 or 1 per sensor (pure integer)
    int16_t      error_mm     = 0;       // Centroid offset in whole mm (-35mm to +35mm)
    bool         on_line      = false;   // True if at least one sensor detects the line
    JunctionType junction     = JunctionType::NONE; // T, Left, Right, None, Line Lost
    uint8_t      active_count = 0;       // Total number of sensors detecting line
};

// ── 3× VL53L0X ToF Distance Data (Medium I2C0, ~30-33 Hz) ────────────────────
struct ToFSnapshot {
    uint32_t timestamp_ms = 0;

    // 1. Raw uncorrected hardware readings (mm)
    uint16_t front_raw_mm = 0xFFFF;  // 0xFFFF = out-of-range / open corridor
    uint16_t left_raw_mm  = 0xFFFF;
    uint16_t right_raw_mm = 0xFFFF;

    // 2. Offset-corrected distances: corr = raw + offset (mm)
    uint16_t front_mm     = 0xFFFF;
    uint16_t left_mm      = 0xFFFF;
    uint16_t right_mm     = 0xFFFF;

    // 3. Calibrated & Low-Pass Filtered distances (mm) - Full Range
    uint16_t front_lpf_mm = 0xFFFF;  // Offset-corrected + LPF filtered
    uint16_t left_lpf_mm  = 0xFFFF;
    uint16_t right_lpf_mm = 0xFFFF;

    // 4. Dedicated Wall-Following Filtered Distances (mm)
    // Valid strictly within [WALL_FOLLOW_MIN, WALL_FOLLOW_MAX], else 0xFFFF (absent/disregarded)
    uint16_t left_wall_mm  = 0xFFFF;
    uint16_t right_wall_mm = 0xFFFF;

    bool     front_ok     = false;
    bool     left_ok      = false;
    bool     right_ok     = false;

    // 5. Time (ms) of the read cycle that delivered each sensor's latest sample.
    // Unchanged = no new sample since then (used to run PID once per sample).
    uint32_t front_sample_ms = 0;
    uint32_t left_sample_ms  = 0;
    uint32_t right_sample_ms = 0;

    uint16_t get(int index) const {
        if (index == 0) return front_mm;
        if (index == 1) return left_mm;
        if (index == 2) return right_mm;
        return 0xFFFF;
    }

    uint16_t getLpf(int index) const {
        if (index == 0) return front_lpf_mm;
        if (index == 1) return left_lpf_mm;
        if (index == 2) return right_lpf_mm;
        return 0xFFFF;
    }

    uint16_t getRaw(int index) const {
        if (index == 0) return front_raw_mm;
        if (index == 1) return left_raw_mm;
        if (index == 2) return right_raw_mm;
        return 0xFFFF;
    }
};

// ── Gyro Yaw Integrator with Zero-Velocity Bias Tracking (ZUPT) ─────────────
// Integrates the bias-corrected gyro Z rate. When the low-passed rate has stayed
// near zero for STILL_SAMPLES samples the robot is standing still, so the gyro
// output is pure bias: the bias estimate slowly tracks it and the heading is
// held, which removes drift while standing and corrects calibration error.
// (Name kept for compatibility; this is not a Kalman filter.)
struct KalmanYaw {
    float    angle      = 0.0f; // Yaw heading (deg), continuous (not wrapped)
    float    bias       = 0.0f; // Estimated gyro Z-axis bias (deg/s)
    float    rateLpf    = 0.0f; // Low-passed bias-corrected rate (deg/s), for stillness detection
    uint16_t stillCount = 0;    // Consecutive samples judged still
    uint32_t last_us    = 0;

    static constexpr float    STILL_RATE_DPS = 0.5f;   // |filtered rate| below this counts as still
    static constexpr uint16_t STILL_SAMPLES  = 250;    // ~0.5 s at 500 Hz before declaring still
    static constexpr float    RATE_LPF_ALPHA = 0.05f;  // ~40 ms time constant at 500 Hz
    static constexpr float    BIAS_GAIN      = 0.002f; // ~1 s bias tracking time constant at 500 Hz

    void reset(float new_angle = 0.0f) {
        angle      = new_angle;
        rateLpf    = 0.0f;
        stillCount = 0;
        last_us    = micros();
    }

    void update(float gz_dps, uint32_t now_us) {
        if (last_us == 0) {
            last_us = now_us;
            return;
        }
        float dt = (float)(now_us - last_us) / 1000000.0f;
        last_us = now_us;
        if (dt <= 0.0f || dt > 0.5f) return;

        float rate = gz_dps - bias;
        rateLpf += RATE_LPF_ALPHA * (rate - rateLpf);

        if (fabsf(rateLpf) < STILL_RATE_DPS) {
            if (stillCount < STILL_SAMPLES) stillCount++;
        } else {
            stillCount = 0;
        }

        if (stillCount >= STILL_SAMPLES) {
            bias += BIAS_GAIN * rate; // Standing still: learn bias, hold heading
            return;
        }
        angle += rate * dt;
    }
};

// ── Bosch BMI160 6-Axis IMU Data (Fast I2C0, e.g. 50-100 Hz) ─────────────────
struct IMUSnapshot {
    uint32_t timestamp_ms = 0;
    bool     ok           = false;
    int16_t  ax = 0, ay = 0, az = 0; // Accelerometer in milli-g (1000 = 1g)
    int16_t  gx = 0, gy = 0, gz = 0; // Gyroscope in 0.1 deg/s (+/-5000 = +/-500 deg/s)
    int16_t  pitch_deg    = 0;        // Pitch angle in integer degrees (-180..+180)
    int16_t  roll_deg     = 0;        // Roll angle in integer degrees  (-180..+180)
    float    yaw_deg      = 0.0f;     // Kalman-filtered continuous yaw heading (deg)
};

// ── Optical Dual Reflective Color Sensor Data (Slow / On-Demand) ─────────────
struct SingleColorData {
    uint32_t timestamp_ms = 0;
    uint8_t  color_id     = 0;       // 0=Red, 1=Green, 2=Blue
    uint16_t r = 0, g = 0, b = 0;    // Optical reflection intensities (ambient baseline subtracted)
    uint16_t dark         = 0;       // Ambient dark level
    bool     measured     = false;
};

struct ColorSnapshot {
    uint32_t timestamp_ms = 0;

    // Dual sensor instances
    SingleColorData s1;              // Color Sensor 1 (GPIO 9 LDR + GPIO 11 LED)
    SingleColorData s2;              // Color Sensor 2 (GPIO 10 LDR + GPIO 3 LED)

    // Flat backward-compatible aliases for legacy single-sensor access (mapped to Sensor 1):
    uint8_t  color_id     = 0;       // 0=Red, 1=Green, 2=Blue (Sensor 1)
    uint16_t r = 0, g = 0, b = 0;    // Sensor 1 intensities
    bool     measured     = false;

    // Direct access to Sensor 2
    uint8_t  color2_id    = 0;       // 0=Red, 1=Green, 2=Blue (Sensor 2)
    uint16_t r2 = 0, g2 = 0, b2 = 0; // Sensor 2 intensities
};

// ── Transitional Composite for Legacy Mailbox (Unbundled in Module 5) ────────
struct SensorSnapshot {
    LineSnapshot  line;
    ToFSnapshot   tof;
    IMUSnapshot   imu;
    ColorSnapshot color;

    // Legacy flat fields
    uint8_t  irMask;
    uint8_t  irVals[8];
    uint16_t tofMm[3];
    int16_t  ax, ay, az, gx, gy, gz;
    uint8_t  colorId;
    uint16_t cr, cg, cb;
    uint8_t  color2Id;
    uint16_t c2r, c2g, c2b;
};

// =============================================================================
//  2. BMI160 Direct Lightweight Register Definitions
// =============================================================================
constexpr uint8_t BMI160_REG_CHIPID          = 0x00;
constexpr uint8_t BMI160_REG_DATA_0          = 0x0C;
constexpr uint8_t BMI160_REG_ACC_CONF        = 0x40;
constexpr uint8_t BMI160_REG_ACC_RANGE       = 0x41;
constexpr uint8_t BMI160_REG_GYR_CONF        = 0x42;
constexpr uint8_t BMI160_REG_GYR_RANGE       = 0x43;
constexpr uint8_t BMI160_REG_CMD             = 0x7E;
constexpr uint8_t BMI160_CMD_ACC_MODE_NORMAL = 0x11;
constexpr uint8_t BMI160_CMD_GYR_MODE_NORMAL = 0x15;

// =============================================================================
//  3. Sensor Manager Class
// =============================================================================
class SensorManager {
public:
    LineSnapshot  line;
    ToFSnapshot   tof;
    IMUSnapshot   imu;
    ColorSnapshot color;
    KalmanYaw     kalmanYaw;

    float getYaw() const { return imu.yaw_deg; }
    void  resetYaw(float angle = 0.0f) { kalmanYaw.reset(angle); imu.yaw_deg = angle; }

    /**
     * Zero-rate gyro bias and stationary attitude calibration.
     * Call when robot is stationary (e.g. standing stable).
     */
    bool calibrateIMU(uint16_t samples = 500) {
        if (!imu.ok) {
            if (!initIMU()) return false;
        }

        delay(150); // Settle vibrations from servo movement

        int32_t gz_sum = 0;
        int32_t ax_sum = 0;
        int32_t ay_sum = 0;
        int32_t az_sum = 0;
        int valid_cnt = 0;

        for (uint16_t i = 0; i < samples; i++) {
            // Blink indicator LED blue during calibration
            if ((i % 50) == 0) {
                _ledIndicator[0] = ((i / 50) % 2 == 0) ? CRGB::Blue : CRGB::Black;
                FastLED.show();
            }

            Wire.beginTransmission(_bmi160_addr);
            Wire.write(BMI160_REG_DATA_0);
            if (Wire.endTransmission() == 0 && Wire.requestFrom(_bmi160_addr, (uint8_t)12) == 12) {
                // Gyro data
                Wire.read(); Wire.read(); // gx
                Wire.read(); Wire.read(); // gy
                int16_t raw_gz = (int16_t)(Wire.read() | (Wire.read() << 8));
                int16_t raw_ax = (int16_t)(Wire.read() | (Wire.read() << 8));
                int16_t raw_ay = (int16_t)(Wire.read() | (Wire.read() << 8));
                int16_t raw_az = (int16_t)(Wire.read() | (Wire.read() << 8));

                gz_sum += raw_gz;
                ax_sum += raw_ax;
                ay_sum += raw_ay;
                az_sum += raw_az;
                valid_cnt++;
            }
            delay(4);
        }

        if (valid_cnt > 0) {
            // Gyro: +/-500 deg/s -> 65.536 LSB/(deg/s)
            float gz_bias_dps = ((float)gz_sum / (float)valid_cnt) / 65.536f;
            kalmanYaw.bias = gz_bias_dps;

            // Accel attitude baseline in standing pose
            float ax_avg = (float)ax_sum / (float)valid_cnt;
            float ay_avg = (float)ay_sum / (float)valid_cnt;
            float az_avg = (float)az_sum / (float)valid_cnt;

            imu.pitch_deg = (int16_t)(atan2f(-ax_avg, sqrtf(ay_avg * ay_avg + az_avg * az_avg)) * 57.29578f);
            imu.roll_deg  = (int16_t)(atan2f(ay_avg, az_avg) * 57.29578f);
        }

        kalmanYaw.reset(0.0f);
        imu.yaw_deg = 0.0f;

        // Turn indicator off / solid green when done
        _ledIndicator[0] = CRGB::Black;
        FastLED.show();

        // Audio confirmation beep on buzzer (GPIO 38)
        digitalWrite(BUZZER_PIN, HIGH);
        delay(60);
        digitalWrite(BUZZER_PIN, LOW);

        Serial.printf("[OK] IMU Calibrated in Standing Pose (%d samples): Gyro Z bias = %.4f deg/s | Pitch: %d deg, Roll: %d deg\n",
                      valid_cnt, kalmanYaw.bias, imu.pitch_deg, imu.roll_deg);
        return true;
    }

    /**
     * Initialize all hardware buses and sensors.
     */
    bool begin() {
        Serial.println("\n[SENSORS] Initializing Dual I2C Buses & Peripherals...");

        // 1. I2C0 (Wire: SDA 8, SCL 18 @ 400kHz) for BMI160 & ToF array
        Wire.begin(I2C0_SDA, I2C0_SCL);
        Wire.setClock(400000);
        Wire.setTimeOut(25);

        // 2. I2C1 (Wire1: SDA 16, SCL 15 @ 400kHz) for Yahboom line tracker
        Wire1.begin(I2C1_SDA, I2C1_SCL);
        Wire1.setClock(400000);
        Wire1.setTimeOut(25);

        // 3. Initialize BMI160 IMU
        initIMU();

        // 4. Initialize 3× VL53L0X ToF Sensors with step-up readdressing
        initToF();

        // 5. Initialize Color Sensor ADCs and WS2812B LEDs
        pinMode(PIN_COL1_LDR, INPUT);
        pinMode(PIN_COL2_LDR, INPUT);
        analogReadResolution(12);

        FastLED.addLeds<WS2812B, PIN_COL1_WS2812, GRB>(_ledCol1, 1);
        FastLED.addLeds<WS2812B, PIN_COL2_WS2812, GRB>(_ledCol2, 1);
        FastLED.addLeds<WS2812B, PIN_INDICATOR_WS2812, GRB>(_ledIndicator, 1);
        FastLED.clear(true);

        Serial.println("[OK] Sensor Manager initialized successfully.");
        return true;
    }

    void update() {
        updateLine();
        updateToF();
        updateIMU();
    }

    // Indicator WS2812B LED (GPIO 42)
    void setIndicator(CRGB color) {
        _ledIndicator[0] = color;
        FastLED.show();
    }

    void updateLine() { readLineTracker(); }
    void updateToF()  { readToF(); }
    void updateIMU()  { readIMU(); }

    // Independent snapshot getters (decoupled)
    LineSnapshot  getLine() const  { return line; }
    ToFSnapshot   getToF() const   { return tof; }
    IMUSnapshot   getIMU() const   { return imu; }
    ColorSnapshot getColor() const { return color; }

    static uint16_t sampleLdrAverage(uint8_t pin, uint8_t samples = 8) {
        uint32_t sum = 0;
        analogRead(pin); // Flush ADC mux
        analogRead(pin);
        for (uint8_t i = 0; i < samples; i++) {
            sum += analogRead(pin);
            delay(2);
        }
        return (uint16_t)(sum / samples);
    }

    /**
     * On-demand active color reading for BOTH reflective color sensors (Col1 & Col2).
     * 1. Measures ambient dark baseline on both LDRs.
     * 2. Sequentially strobes Red, Green, Blue on each unit's WS2812B LED.
     * 3. Subtracts ambient baseline for ambient light rejection.
     * 4. Classifies dominant reflection (0=Red, 1=Green, 2=Blue) for each sensor independently.
     * 5. Displays brief visual confirmation on each unit's LED.
     */
    uint8_t readColor() {
        static constexpr uint8_t rgb[3][3] = {
            {255, 0, 0}, // Red
            {0, 255, 0}, // Green
            {0, 0, 255}  // Blue
        };

        // 1. Dark (Ambient) Baseline
        _ledCol1[0] = CRGB::Black;
        _ledCol2[0] = CRGB::Black;
        FastLED.show();
        delay(50);

        uint16_t c1_dark = sampleLdrAverage(PIN_COL1_LDR, 8);
        uint16_t c2_dark = sampleLdrAverage(PIN_COL2_LDR, 8);

        uint16_t c1_rgb[3] = {0, 0, 0};
        uint16_t c2_rgb[3] = {0, 0, 0};

        // 2. Strobe Red, Green, Blue on both sensor LEDs
        for (int c = 0; c < 3; c++) {
            _ledCol1[0] = CRGB(rgb[c][0], rgb[c][1], rgb[c][2]);
            _ledCol2[0] = CRGB(rgb[c][0], rgb[c][1], rgb[c][2]);
            FastLED.show();
            delay(50); // Optical & LDR settling

            c1_rgb[c] = sampleLdrAverage(PIN_COL1_LDR, 8);
            c2_rgb[c] = sampleLdrAverage(PIN_COL2_LDR, 8);
        }

        // Turn off illumination LEDs
        _ledCol1[0] = CRGB::Black;
        _ledCol2[0] = CRGB::Black;
        FastLED.show();

        // 3. Ambient baseline subtraction & delta computation
        int32_t d1[3], d2[3];
        for (int c = 0; c < 3; c++) {
            int32_t diff1 = (int32_t)c1_rgb[c] - (int32_t)c1_dark;
            int32_t diff2 = (int32_t)c2_rgb[c] - (int32_t)c2_dark;
            d1[c] = (diff1 > 0) ? diff1 : 0;
            d2[c] = (diff2 > 0) ? diff2 : 0;
        }

        // 4. Sensor 1 Dominant Color (0=Red, 1=Green, 2=Blue)
        uint8_t id1 = 0;
        int32_t max1 = d1[0];
        if (d1[1] > max1) { max1 = d1[1]; id1 = 1; }
        if (d1[2] > max1) { max1 = d1[2]; id1 = 2; }

        color.s1.timestamp_ms = millis();
        color.s1.dark         = c1_dark;
        color.s1.r            = (uint16_t)d1[0];
        color.s1.g            = (uint16_t)d1[1];
        color.s1.b            = (uint16_t)d1[2];
        color.s1.color_id     = id1;
        color.s1.measured     = true;

        // 5. Sensor 2 Dominant Color (0=Red, 1=Green, 2=Blue)
        uint8_t id2 = 0;
        int32_t max2 = d2[0];
        if (d2[1] > max2) { max2 = d2[1]; id2 = 1; }
        if (d2[2] > max2) { max2 = d2[2]; id2 = 2; }

        color.s2.timestamp_ms = millis();
        color.s2.dark         = c2_dark;
        color.s2.r            = (uint16_t)d2[0];
        color.s2.g            = (uint16_t)d2[1];
        color.s2.b            = (uint16_t)d2[2];
        color.s2.color_id     = id2;
        color.s2.measured     = true;

        // Populate flat legacy fields (Sensor 1 default, Sensor 2 fields exposed)
        color.timestamp_ms = millis();
        color.measured     = true;
        color.color_id     = id1;
        color.r            = color.s1.r;
        color.g            = color.s1.g;
        color.b            = color.s1.b;
        color.color2_id    = id2;
        color.r2           = color.s2.r;
        color.g2           = color.s2.g;
        color.b2           = color.s2.b;

        // 6. Visual feedback: show detected color on each unit's respective LED for 600ms
        _ledCol1[0] = (id1 == 0) ? CRGB::Red : ((id1 == 1) ? CRGB::Green : CRGB::Blue);
        _ledCol2[0] = (id2 == 0) ? CRGB::Red : ((id2 == 1) ? CRGB::Green : CRGB::Blue);
        FastLED.show();
        delay(600);
        _ledCol1[0] = CRGB::Black;
        _ledCol2[0] = CRGB::Black;
        FastLED.show();

        return id1;
    }

    /**
     * Produce a self-contained snapshot for telemetry streaming.
     */
    SensorSnapshot getSnapshot() const {
        SensorSnapshot s;
        s.line  = line;
        s.tof   = tof;
        s.imu   = imu;
        s.color = color;

        // Populate legacy fields for compatibility
        s.irMask = line.raw_mask;
        memcpy(s.irVals, line.vals, sizeof(s.irVals));
        s.tofMm[0] = tof.front_mm;
        s.tofMm[1] = tof.left_mm;
        s.tofMm[2] = tof.right_mm;
        s.ax = imu.ax; s.ay = imu.ay; s.az = imu.az;
        s.gx = imu.gx; s.gy = imu.gy; s.gz = imu.gz;
        s.colorId  = color.s1.color_id;
        s.cr       = color.s1.r;
        s.cg       = color.s1.g;
        s.cb       = color.s1.b;
        s.color2Id = color.s2.color_id;
        s.c2r      = color.s2.r;
        s.c2g      = color.s2.g;
        s.c2b      = color.s2.b;
        return s;
    }

private:
    CRGB _ledCol1[1];
    CRGB _ledCol2[1];
    CRGB _ledIndicator[1];
    Adafruit_VL53L0X _tofSensors[3];
    uint8_t _bmi160_addr = BMI160_ADDR;
    int32_t _tofLpf[3]  = {-1, -1, -1}; // Continuous fixed-point LPF state across full range
    int32_t _wallLpf[3] = {-1, -1, -1}; // Dedicated fixed-point LPF state for wall following

    // ── 1. Line Tracker Acquisition & Junction Classification (I2C1) ────────
    // Pure integer processing: binary values, integer offsets, rounded error.
    void readLineTracker() {
        Wire1.beginTransmission(YAHBOOM_I2C_ADDR);
        Wire1.write(YAHBOOM_REG_ADDR);
        Wire1.endTransmission();

        if (Wire1.requestFrom((uint8_t)YAHBOOM_I2C_ADDR, (uint8_t)1) == 1) {
            line.timestamp_ms = millis();
            line.raw_mask = Wire1.read();

            // Fixed millimeter offsets of the 8 sensors relative to center (-35mm to +35mm)
            static constexpr int16_t weights[8] = {-35, -25, -15, -5, 5, 15, 25, 35};
            int16_t weighted_sum = 0;
            uint8_t left_wing    = 0; // Sensors 0, 1, 2
            uint8_t center       = 0; // Sensors 3, 4
            uint8_t right_wing   = 0; // Sensors 5, 6, 7

            for (int i = 0; i < 8; i++) {
                uint8_t active = (line.raw_mask >> (7 - i)) & 0x01;
                line.vals[i] = active;
                if (active) {
                    weighted_sum += weights[i];
                    if (i <= 2)      left_wing++;
                    else if (i >= 5) right_wing++;
                    else             center++;
                }
            }

            line.active_count = left_wing + center + right_wing;

            if (line.active_count == 0) {
                line.on_line  = false;
                line.junction = JunctionType::LINE_LOST;
                line.error_mm = 0;
            } else {
                line.on_line  = true;
                // Pure integer centroid error with nearest-integer rounding
                if (weighted_sum >= 0) {
                    line.error_mm = (int16_t)((weighted_sum + (line.active_count >> 1)) / line.active_count);
                } else {
                    line.error_mm = (int16_t)((weighted_sum - (line.active_count >> 1)) / line.active_count);
                }

                // Junction Classification. The line itself covers up to
                // LINE_MAX_SENSORS adjacent sensors, so only a wider pattern is a
                // crossing line. A 90° branch reaches the outermost sensor on its
                // side (0 = far left, 7 = far right) and joins the line under the
                // centre sensors (3, 4). A plain line drifted to one edge (e.g.
                // sensors 0-2 on a sharp curve) is NOT a junction.
                const bool farLeft  = line.vals[0];
                const bool farRight = line.vals[7];
                if (line.active_count <= LINE_MAX_SENSORS) {
                    line.junction = JunctionType::NONE;       // Plain line, anywhere under the array
                } else if (farLeft && farRight) {
                    line.junction = JunctionType::T_JUNCTION; // Spans the full width
                } else if (farLeft && center > 0) {
                    line.junction = JunctionType::LEFT_TURN;
                } else if (farRight && center > 0) {
                    line.junction = JunctionType::RIGHT_TURN;
                } else {
                    line.junction = JunctionType::NONE;       // Wide but ambiguous (line at an angle)
                }
            }
        }
    }

    // ── 2. ToF Distances Acquisition (I2C0 with NVS Offsets & Continuous + Wall LPF) ──
    void updateSingleToF(uint8_t idx, Adafruit_VL53L0X &sensor, bool ok, int16_t offset,
                         uint16_t &raw_mm, uint16_t &corr_mm, uint16_t &lpf_mm, uint16_t &wall_mm,
                         int32_t alpha_pct, uint32_t cycle_ms, uint32_t &sample_ms) {
        if (!ok || !sensor.isRangeComplete()) return;

        sample_ms = cycle_ms;
        uint16_t r = sensor.readRangeResult();
        if (r >= 10 && r < 8190) {
            raw_mm = r;
            int32_t corr = (int32_t)r + offset;
            corr_mm = (corr > 0) ? (uint16_t)corr : 0;

            // 1. Keep continuous LPF across entire sensor range (telemetry, dashboard, general ranging)
            int32_t target = (int32_t)corr_mm;
            if (_tofLpf[idx] < 0) {
                _tofLpf[idx] = target; // Instant latch on first valid reading
            } else {
                _tofLpf[idx] = (alpha_pct * target + (100 - alpha_pct) * _tofLpf[idx] + 50) / 100;
            }
            lpf_mm = (uint16_t)_tofLpf[idx];

            // 2. Dedicated Wall Follow reading:
            // Valid strictly within [WALL_FOLLOW_MIN, WALL_FOLLOW_MAX].
            // If outside this window, disregard the LPF reading and reset wall filter state.
            if (idx == 1 || idx == 2) {
                if (corr_mm >= (uint16_t)g_settings.wall.min_dist_mm &&
                    corr_mm <= (uint16_t)g_settings.wall.max_dist_mm) {
                    if (_wallLpf[idx] < 0) {
                        _wallLpf[idx] = target; // Instant latch when wall appears
                    } else {
                        _wallLpf[idx] = (alpha_pct * target + (100 - alpha_pct) * _wallLpf[idx] + 50) / 100;
                    }
                    wall_mm = (uint16_t)_wallLpf[idx];
                } else {
                    _wallLpf[idx] = -1; // Reset filter state: disregard LPF reading for absent wall
                    wall_mm = 0xFFFF;
                }
            } else {
                wall_mm = lpf_mm;
            }
        } else {
            raw_mm   = 0xFFFF;
            corr_mm  = 0xFFFF;
            lpf_mm   = 0xFFFF;
            wall_mm  = 0xFFFF;
            _tofLpf[idx]  = -1; // Reset filter state on open space
            _wallLpf[idx] = -1;
        }
    }

    void readToF() {
        const int32_t alpha_pct = constrain((int32_t)(g_settings.tof.lpf_alpha * 100.0f + 0.5f), 1, 100);
        const uint32_t now_ms = millis();
        tof.timestamp_ms = now_ms;

        uint16_t dummy_wall = 0xFFFF;
        updateSingleToF(0, _tofSensors[0], tof.front_ok, g_settings.tof.front_offset_mm,
                        tof.front_raw_mm, tof.front_mm, tof.front_lpf_mm, dummy_wall, alpha_pct,
                        now_ms, tof.front_sample_ms);
        updateSingleToF(1, _tofSensors[1], tof.left_ok,  g_settings.tof.left_offset_mm,
                        tof.left_raw_mm,  tof.left_mm,  tof.left_lpf_mm,  tof.left_wall_mm, alpha_pct,
                        now_ms, tof.left_sample_ms);
        updateSingleToF(2, _tofSensors[2], tof.right_ok, g_settings.tof.right_offset_mm,
                        tof.right_raw_mm, tof.right_mm, tof.right_lpf_mm, tof.right_wall_mm, alpha_pct,
                        now_ms, tof.right_sample_ms);
    }

    // ── 3. IMU Acquisition (I2C0, Pure Integer Math) ────────────────────────
    void readIMU() {
        if (!imu.ok) return;

        Wire.beginTransmission(_bmi160_addr);
        Wire.write(BMI160_REG_DATA_0);
        if (Wire.endTransmission() == 0 && Wire.requestFrom(_bmi160_addr, (uint8_t)12) == 12) {
            imu.timestamp_ms = millis();
            int16_t raw_gx = (int16_t)(Wire.read() | (Wire.read() << 8));
            int16_t raw_gy = (int16_t)(Wire.read() | (Wire.read() << 8));
            int16_t raw_gz = (int16_t)(Wire.read() | (Wire.read() << 8));
            int16_t raw_ax = (int16_t)(Wire.read() | (Wire.read() << 8));
            int16_t raw_ay = (int16_t)(Wire.read() | (Wire.read() << 8));
            int16_t raw_az = (int16_t)(Wire.read() | (Wire.read() << 8));

            // Accel scaling: +/-4g -> 8192 LSB/g. (raw * 1000) / 8192 milli-g
            imu.ax = (int16_t)(((int32_t)raw_ax * 1000) / 8192);
            imu.ay = (int16_t)(((int32_t)raw_ay * 1000) / 8192);
            imu.az = (int16_t)(((int32_t)raw_az * 1000) / 8192);

            // Gyro scaling: +/-500 deg/s -> 65.536 LSB/(deg/s)
            // Compute float deg/s directly to prevent 16-bit integer overflow during fast turns
            float gx_dps = (float)raw_gx / 65.536f;
            float gy_dps = (float)raw_gy / 65.536f;
            float gz_dps = (float)raw_gz / 65.536f;

            // Safe telemetry integers in 0.1 deg/s (range +/-500.0 deg/s -> +/-5000)
            imu.gx = (int16_t)constrain((int32_t)roundf(gx_dps * 10.0f), -32768, 32767);
            imu.gy = (int16_t)constrain((int32_t)roundf(gy_dps * 10.0f), -32768, 32767);
            imu.gz = (int16_t)constrain((int32_t)roundf(gz_dps * 10.0f), -32768, 32767);

            // Body pitch and roll in integer degrees (-180..+180)
            float ax_f = (float)imu.ax;
            float ay_f = (float)imu.ay;
            float az_f = (float)imu.az;
            imu.pitch_deg = (int16_t)(atan2f(-ax_f, sqrtf(ay_f * ay_f + az_f * az_f)) * 57.29578f);
            imu.roll_deg  = (int16_t)(atan2f(ay_f, az_f) * 57.29578f);

            // Kalman filter yaw integration directly with full-precision dps
            kalmanYaw.update(gz_dps, micros());
            imu.yaw_deg = kalmanYaw.angle;
        }
    }

    // ── Internal Helpers ─────────────────────────────────────────────────────
    bool initIMU() {
        _bmi160_addr = 0x68;
        Wire.beginTransmission(_bmi160_addr);
        Wire.write(BMI160_REG_CHIPID);
        if (Wire.endTransmission() != 0 || Wire.requestFrom(_bmi160_addr, (uint8_t)1) != 1) {
            _bmi160_addr = 0x69;
            Wire.beginTransmission(_bmi160_addr);
            Wire.write(BMI160_REG_CHIPID);
            if (Wire.endTransmission() != 0 || Wire.requestFrom(_bmi160_addr, (uint8_t)1) != 1) {
                Serial.println("[WARN] BMI160 IMU not responding on I2C0!");
                imu.ok = false;
                return false;
            }
        }
        Wire.read(); // Consume chip ID

        // Normal mode command
        Wire.beginTransmission(_bmi160_addr);
        Wire.write(BMI160_REG_CMD);
        Wire.write(BMI160_CMD_ACC_MODE_NORMAL);
        Wire.endTransmission();
        delay(10);

        Wire.beginTransmission(_bmi160_addr);
        Wire.write(BMI160_REG_CMD);
        Wire.write(BMI160_CMD_GYR_MODE_NORMAL);
        Wire.endTransmission();
        delay(100); // BMI160 requires >= 80ms startup delay from suspend to normal mode before register configuration

        // Configure ODR: 800 Hz ODR for both Accel and Gyro (for 500 Hz IMU loop)
        Wire.beginTransmission(_bmi160_addr);
        Wire.write(BMI160_REG_ACC_CONF);
        Wire.write(0x2B); // 800 Hz ODR, Normal bandwidth
        Wire.endTransmission();

        Wire.beginTransmission(_bmi160_addr);
        Wire.write(BMI160_REG_GYR_CONF);
        Wire.write(0x2B); // 800 Hz ODR, Normal bandwidth
        Wire.endTransmission();

        // Range: Accel = +/-4g, Gyro = +/-500 deg/s
        Wire.beginTransmission(_bmi160_addr);
        Wire.write(BMI160_REG_ACC_RANGE);
        Wire.write(0x05);
        Wire.endTransmission();

        Wire.beginTransmission(_bmi160_addr);
        Wire.write(BMI160_REG_GYR_RANGE);
        Wire.write(0x02);
        Wire.endTransmission();

        imu.ok = true;
        Serial.printf("[OK] BMI160 IMU initialized at 0x%02X on I2C0.\n", _bmi160_addr);
        return true;
    }

    // ── Raw VL53L0X register access (before the Adafruit driver owns the chip)
    static bool i2cProbe(uint8_t addr) {
        Wire.beginTransmission(addr);
        return Wire.endTransmission() == 0;
    }

    static bool vl53Write(uint8_t addr, uint8_t reg, uint8_t val) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        Wire.write(val);
        return Wire.endTransmission() == 0;
    }

    static int vl53Read(uint8_t addr, uint8_t reg) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        if (Wire.endTransmission(false) != 0) return -1;
        if (Wire.requestFrom(addr, (uint8_t)1) != 1) return -1;
        return Wire.read();
    }

    // Poll IDENTIFICATION_MODEL_ID (0xC0) until it reads zero (wantZero) or
    // non-zero, for at most timeoutMs
    static bool vl53WaitModelId(uint8_t addr, bool wantZero, uint32_t timeoutMs) {
        const uint32_t t0 = millis();
        do {
            const int id = vl53Read(addr, 0xC0);
            if (id >= 0 && ((id == 0) == wantZero)) return true;
            delay(1);
        } while (millis() - t0 < timeoutMs);
        return false;
    }

    // The front ToF has no XSHUT, so after an ESP32 reset that doesn't cut
    // power (upload, crash, EN button) it is still at TOF_FRONT_ADDR and still
    // ranging, while Adafruit begin() always starts at the default 0x29.
    // Soft-reset it (same sequence as ST VL53L0X_ResetDevice: stops ranging,
    // restores power-up registers, keeps the I2C address), then move it back to
    // 0x29 so begin() can initialise it as on a cold boot. Left/right ToFs are
    // held in reset by XSHUT here, so only the front sensor can answer.
    void recoverFrontToFAddress() {
        const uint8_t a = TOF_FRONT_ADDR;
        if (!i2cProbe(a)) return; // Cold boot: the sensor is waiting at 0x29

        Serial.printf("[ToF] Front sensor still at 0x%02X from before the reset -> soft reset to 0x29\n", a);
        vl53Write(a, 0xBF, 0x00);          // SOFT_RESET_GO2_SOFT_RESET_N: enter reset
        vl53WaitModelId(a, true, 50);
        vl53Write(a, 0xBF, 0x01);          // Release reset
        if (!vl53WaitModelId(a, false, 50)) {
            if (!i2cProbe(0x29)) {
                Serial.println("[WARN] Front ToF did not come back after soft reset");
            }
            return; // Either lost, or it already went back to 0x29
        }
        vl53Write(a, 0x8A, 0x29);          // I2C_SLAVE_DEVICE_ADDRESS (7-bit) -> default
        delay(2);
    }

    void initToF() {
        pinMode(PIN_TOFL_XSHUT, OUTPUT);
        pinMode(PIN_TOFR_XSHUT, OUTPUT);
        digitalWrite(PIN_TOFL_XSHUT, LOW);
        digitalWrite(PIN_TOFR_XSHUT, LOW);
        delay(20);

        // 1. Front ToF (Remap from default 0x29 to 0x32)
        recoverFrontToFAddress();
        tof.front_ok = _tofSensors[0].begin(TOF_FRONT_ADDR, false, &Wire);
        if (tof.front_ok) {
            _tofSensors[0].startRangeContinuous(33);
            Serial.printf("[OK] Front ToF remapped to 0x%02X\n", TOF_FRONT_ADDR);
        } else {
            Serial.println("[WARN] Front ToF init failed (power-cycle the robot; "
                           "an XSHUT pin on the front sensor makes resets reliable)");
        }

        // 2. Left ToF (Wake pin 13, remap to 0x31)
        digitalWrite(PIN_TOFL_XSHUT, HIGH);
        delay(15);
        tof.left_ok = _tofSensors[1].begin(TOFL_ADDR, false, &Wire);
        if (tof.left_ok) {
            _tofSensors[1].startRangeContinuous(33);
            Serial.printf("[OK] Left  ToF remapped to 0x%02X\n", TOFL_ADDR);
        }

        // 3. Right ToF (Wake pin 14, remap to 0x30)
        digitalWrite(PIN_TOFR_XSHUT, HIGH);
        delay(15);
        tof.right_ok = _tofSensors[2].begin(TOFR_ADDR, false, &Wire);
        if (tof.right_ok) {
            _tofSensors[2].startRangeContinuous(33);
            Serial.printf("[OK] Right ToF remapped to 0x%02X\n", TOFR_ADDR);
        }
    }
};

// Global sensor instance
inline SensorManager sensors;

// =============================================================================
//  4. Compatibility Wrapper Functions for Existing Code
// =============================================================================
inline bool sensors_begin()                       { return sensors.begin(); }
inline void sensors_read()                        { sensors.update(); }
inline uint8_t sensors_read_color()               { return sensors.readColor(); }
inline SensorSnapshot sensors_snapshot()          { return sensors.getSnapshot(); }
inline const uint8_t* sensors_get_ir_vals()       { return sensors.line.vals; }
inline uint16_t       sensors_get_tof_mm(int n)       { return sensors.tof.get(n); }
inline uint8_t        sensors_get_color_id()           { return sensors.color.color_id; }
inline uint8_t        sensors_get_color1_id()          { return sensors.color.s1.color_id; }
inline uint8_t        sensors_get_color2_id()          { return sensors.color.s2.color_id; }
inline bool           sensors_get_pitch_roll(float &p, float &r) {
    if (!sensors.imu.ok) return false;
    p = (float)sensors.imu.pitch_deg;
    r = (float)sensors.imu.roll_deg;
    return true;
}
inline bool           sensors_get_pitch_roll(int16_t &p, int16_t &r) {
    if (!sensors.imu.ok) return false;
    p = sensors.imu.pitch_deg;
    r = sensors.imu.roll_deg;
    return true;
}
inline JunctionType sensors_get_junction()        { return sensors.line.junction; }
inline const char*  sensors_get_junction_name()   { return junctionToString(sensors.line.junction); }
inline float        sensors_get_yaw()             { return sensors.getYaw(); }
inline void         sensors_reset_yaw(float a = 0.0f) { sensors.resetYaw(a); }
inline bool         sensors_calibrate_imu(uint16_t samples = 100) { return sensors.calibrateIMU(samples); }
