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
//  1. Sensor Snapshots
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

// ── Line Tracking Sensor Data (I2C1, pure integers) ──────────────────────────
struct LineSnapshot {
    uint32_t     timestamp_ms = 0;       // Time of the last successful read
    uint8_t      raw_mask     = 0;       // 8-bit sensor bitmask (1 = line detected)
    int16_t      error_mm     = 0;       // Centroid offset in whole mm (-35mm to +35mm)
    bool         on_line      = false;   // True if at least one sensor detects the line
    JunctionType junction     = JunctionType::NONE; // T, Left, Right, None, Line Lost
};

// ── 3× VL53L0X ToF Distance Data (I2C0, ~30 Hz), indexed TOF_FRONT/LEFT/RIGHT ─
enum ToFIndex : uint8_t { TOF_FRONT = 0, TOF_LEFT = 1, TOF_RIGHT = 2 };

struct ToFSnapshot {
    uint16_t raw_mm[3]    = {0xFFFF, 0xFFFF, 0xFFFF}; // Uncorrected (0xFFFF = out of range)
    uint16_t lpf_mm[3]    = {0xFFFF, 0xFFFF, 0xFFFF}; // Offset-corrected + low-pass filtered
    // Wall-following distance: valid only within [wall.min_dist_mm, wall.max_dist_mm],
    // else 0xFFFF (wall absent). Not used for the front sensor.
    uint16_t wall_mm[3]   = {0xFFFF, 0xFFFF, 0xFFFF};
    // Time (ms) of the read cycle that delivered each sensor's latest sample.
    // Unchanged = no new sample since then (used to run PID once per sample).
    uint32_t sample_ms[3] = {0, 0, 0};
    bool     ok[3]        = {false, false, false};
};

// ── Gyro Yaw Integrator with Zero-Velocity Bias Tracking (ZUPT) ─────────────
// Integrates the bias-corrected gyro Z rate. When the low-passed rate has stayed
// near zero for STILL_SAMPLES samples the robot is standing still, so the gyro
// output is pure bias: the bias estimate slowly tracks it and the heading is
// held, which removes drift while standing and corrects calibration error.
struct YawIntegrator {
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

// ── Bosch BMI160 6-Axis IMU Data (I2C0, 500 Hz) ──────────────────────────────
struct IMUSnapshot {
    bool     ok           = false;
    int16_t  ax = 0, ay = 0, az = 0; // Accelerometer in milli-g (1000 = 1g)
    int16_t  gx = 0, gy = 0, gz = 0; // Gyroscope in 0.1 deg/s (+/-5000 = +/-500 deg/s)
    int16_t  pitch_deg    = 0;        // Pitch angle in integer degrees (-180..+180)
    int16_t  roll_deg     = 0;        // Roll angle in integer degrees  (-180..+180)
    float    yaw_deg      = 0.0f;     // Continuous yaw heading (deg)
};

// ── Optical Reflective Color Sensor Data (on demand), one per sensor ────────
struct ColorReading {
    uint8_t  color_id = 0;           // 0=Red, 1=Green, 2=Blue
    uint16_t rgb[3]   = {0, 0, 0};   // Reflection intensities (ambient baseline subtracted)
    uint16_t dark     = 0;           // Ambient dark level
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
constexpr float   BMI160_GYRO_LSB_PER_DPS    = 65.536f; // +/-500 deg/s range
constexpr float   RAD_TO_DEG_IMU             = 57.29578f;

// =============================================================================
//  3. Sensor Manager Class
// =============================================================================
class SensorManager {
public:
    LineSnapshot  line;
    ToFSnapshot   tof;
    IMUSnapshot   imu;
    ColorReading  color[2];   // Color sensor 1 (GPIO 9/11) and 2 (GPIO 10/3)
    uint32_t      colorReadMs = 0; // millis() of the last colour reading (0 = none yet)
    YawIntegrator yaw;

    float getYaw() const { return imu.yaw_deg; }

    // Status indicator WS2812B (GPIO 42). Call on changes only: each call
    // pushes all three LEDs.
    void setIndicator(const CRGB &c) {
        _ledIndicator[0] = c;
        FastLED.show();
    }

    // Colour sensor s's own WS2812B (s = 0: sensor 1, 1: sensor 2)
    void setColorLed(uint8_t s, const CRGB &c) {
        _ledCol[s & 1][0] = c;
        FastLED.show();
    }

    /**
     * Zero-rate gyro bias and stationary attitude calibration.
     * Call when robot is stationary (e.g. standing stable).
     */
    bool calibrateIMU(uint16_t samples = 500) {
        if (!imu.ok && !initIMU()) return false;

        delay(150); // Settle vibrations from servo movement

        int32_t sum[6] = {0, 0, 0, 0, 0, 0}; // gx, gy, gz, ax, ay, az
        int valid_cnt = 0;
        for (uint16_t i = 0; i < samples; i++) {
            // Blink indicator LED blue during calibration
            if ((i % 50) == 0) {
                _ledIndicator[0] = ((i / 50) % 2 == 0) ? CRGB::Blue : CRGB::Black;
                FastLED.show();
            }
            int16_t raw[6];
            if (readBmiRaw(raw)) {
                for (int k = 0; k < 6; k++) sum[k] += raw[k];
                valid_cnt++;
            }
            delay(4);
        }

        if (valid_cnt > 0) {
            yaw.bias = ((float)sum[2] / valid_cnt) / BMI160_GYRO_LSB_PER_DPS;
            setAttitude((float)sum[3] / valid_cnt, (float)sum[4] / valid_cnt, (float)sum[5] / valid_cnt);
        }
        yaw.reset(0.0f);
        imu.yaw_deg = 0.0f;

        _ledIndicator[0] = CRGB::Black;
        FastLED.show();

        // Audio confirmation beep on buzzer (GPIO 38)
        digitalWrite(BUZZER_PIN, HIGH);
        delay(60);
        digitalWrite(BUZZER_PIN, LOW);

        Serial.printf("[OK] IMU Calibrated in Standing Pose (%d samples): Gyro Z bias = %.4f deg/s | Pitch: %d deg, Roll: %d deg\n",
                      valid_cnt, yaw.bias, imu.pitch_deg, imu.roll_deg);
        return true;
    }

    /**
     * Initialize all hardware buses and sensors.
     */
    bool begin() {
        Serial.println("\n[SENSORS] Initializing Dual I2C Buses & Peripherals...");

        // I2C0 (BMI160 & ToF array) and I2C1 (line tracker), both 400 kHz
        Wire.begin(I2C0_SDA, I2C0_SCL);
        Wire.setClock(400000);
        Wire.setTimeOut(25);
        Wire1.begin(I2C1_SDA, I2C1_SCL);
        Wire1.setClock(400000);
        Wire1.setTimeOut(25);
        delay(I2C_POWERUP_DELAY_MS); // Let the buses and sensors power up before the first access

        initIMU();
        initToF();

        // Color sensor ADCs and WS2812B LEDs
        pinMode(PIN_COL1_LDR, INPUT);
        pinMode(PIN_COL2_LDR, INPUT);
        analogReadResolution(12);
        FastLED.addLeds<WS2812B, PIN_COL1_WS2812, GRB>(_ledCol[0], 1);
        FastLED.addLeds<WS2812B, PIN_COL2_WS2812, GRB>(_ledCol[1], 1);
        FastLED.addLeds<WS2812B, PIN_INDICATOR_WS2812, GRB>(_ledIndicator, 1);
        FastLED.clear(true);

        Serial.println("[OK] Sensor Manager initialized successfully.");
        return true;
    }

    // ── Line Tracker Acquisition & Junction Classification (I2C1) ───────────
    void updateLine() {
        Wire1.beginTransmission(YAHBOOM_I2C_ADDR);
        Wire1.write(YAHBOOM_REG_ADDR);
        Wire1.endTransmission();
        if (Wire1.requestFrom((uint8_t)YAHBOOM_I2C_ADDR, (uint8_t)1) != 1) return;

        line.timestamp_ms = millis();
        line.raw_mask = Wire1.read();

        // Fixed millimeter offsets of the 8 sensors relative to center (-35mm to +35mm)
        static constexpr int16_t weights[8] = {-35, -25, -15, -5, 5, 15, 25, 35};
        int16_t weighted_sum = 0;
        uint8_t active_count = 0;
        uint8_t center       = 0; // Sensors 3, 4
        for (int i = 0; i < 8; i++) {
            if ((line.raw_mask >> (7 - i)) & 0x01) {
                weighted_sum += weights[i];
                active_count++;
                if (i == 3 || i == 4) center++;
            }
        }

        if (active_count == 0) {
            line.on_line  = false;
            line.junction = JunctionType::LINE_LOST;
            line.error_mm = 0;
            return;
        }
        line.on_line = true;
        // Integer centroid error rounded to the nearest mm
        const int16_t half = active_count >> 1;
        line.error_mm = (int16_t)((weighted_sum + (weighted_sum >= 0 ? half : -half)) / active_count);

        // Junction Classification. The line itself covers up to LINE_MAX_SENSORS
        // adjacent sensors, so only a wider pattern is a crossing line. A 90°
        // branch reaches the outermost sensor on its side (0 = far left, 7 = far
        // right) and joins the line under the centre sensors (3, 4). A plain
        // line drifted to one edge (e.g. sensors 0-2 on a sharp curve) is NOT a
        // junction.
        const bool farLeft  = line.raw_mask & 0x80; // sensor 0
        const bool farRight = line.raw_mask & 0x01; // sensor 7
        if (active_count <= LINE_MAX_SENSORS) {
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

    // ── ToF Distances (I2C0) with NVS offsets, continuous LPF and wall LPF ──
    void updateToF() {
        const int32_t alpha_pct = constrain((int32_t)(g_settings.tof.lpf_alpha * 100.0f + 0.5f), 1, 100);
        const int16_t offset[3] = {g_settings.tof.front_offset_mm, g_settings.tof.left_offset_mm,
                                   g_settings.tof.right_offset_mm};
        const uint32_t now_ms = millis();

        for (uint8_t i = 0; i < 3; i++) {
            if (!tof.ok[i] || !_tofSensors[i].isRangeComplete()) continue;
            tof.sample_ms[i] = now_ms;
            const uint16_t r = _tofSensors[i].readRangeResult();
            if (r < 10 || r >= 8190) {
                // Out of range / open space: reset both filters
                tof.raw_mm[i] = tof.lpf_mm[i] = tof.wall_mm[i] = 0xFFFF;
                _tofLpf[i] = _wallLpf[i] = -1;
                continue;
            }
            tof.raw_mm[i] = r;
            const int32_t corr = max((int32_t)r + offset[i], (int32_t)0);

            // Continuous LPF across the full range (telemetry, dashboard)
            tof.lpf_mm[i] = (uint16_t)lowPass(_tofLpf[i], corr, alpha_pct);

            // Wall-follow reading: valid strictly within [min_dist, max_dist];
            // outside it the wall is absent and its filter restarts
            if (i != TOF_FRONT && corr >= (int32_t)g_settings.wall.min_dist_mm &&
                corr <= (int32_t)g_settings.wall.max_dist_mm) {
                tof.wall_mm[i] = (uint16_t)lowPass(_wallLpf[i], corr, alpha_pct);
            } else {
                _wallLpf[i] = -1;
                tof.wall_mm[i] = 0xFFFF;
            }
        }
    }

    // ── IMU Acquisition (I2C0) ──────────────────────────────────────────────
    void updateIMU() {
        int16_t raw[6]; // gx, gy, gz, ax, ay, az
        if (!imu.ok || !readBmiRaw(raw)) return;

        // Accel: +/-4g -> 8192 LSB/g, stored in milli-g
        imu.ax = (int16_t)(((int32_t)raw[3] * 1000) / 8192);
        imu.ay = (int16_t)(((int32_t)raw[4] * 1000) / 8192);
        imu.az = (int16_t)(((int32_t)raw[5] * 1000) / 8192);

        // Gyro in float deg/s (no 16-bit overflow on fast turns); telemetry in 0.1 deg/s
        const float gz_dps = (float)raw[2] / BMI160_GYRO_LSB_PER_DPS;
        int16_t *g[3] = {&imu.gx, &imu.gy, &imu.gz};
        for (int k = 0; k < 3; k++) {
            *g[k] = (int16_t)constrain((int32_t)roundf((float)raw[k] / BMI160_GYRO_LSB_PER_DPS * 10.0f),
                                       -32768, 32767);
        }

        setAttitude(imu.ax, imu.ay, imu.az);
        yaw.update(gz_dps, micros());
        imu.yaw_deg = yaw.angle;
    }

    /**
     * On-demand active color reading for both reflective color sensors:
     * measure the ambient dark level, strobe red/green/blue on each unit's
     * WS2812B, subtract the ambient baseline, classify the dominant reflection
     * (0=Red, 1=Green, 2=Blue) per sensor and show it briefly on each LED.
     * Blocks for ~0.9 s. sensor: 0 = colour sensor 1 (LDR 9 / LED 11), 1 = colour
     * sensor 2 (LDR 10 / LED 3), -1 = both. Only the sensor(s) in use are lit and
     * read. The result is shown on that sensor's LED and on the indicator LED for
     * 600 ms (the indicator then goes back to what it showed). Returns the colour
     * of the sensor read (sensor 1 when both).
     */
    uint8_t readColor(int8_t sensor = -1) {
        static const CRGB strobe[3] = {CRGB(255, 0, 0), CRGB(0, 255, 0), CRGB(0, 0, 255)};
        static const uint8_t ldrPin[2] = {PIN_COL1_LDR, PIN_COL2_LDR};
        const int s0 = sensor < 0 ? 0 : (sensor & 1);
        const int s1 = sensor < 0 ? 1 : (sensor & 1);

        // Dark (ambient) baseline, then one reading per strobe color
        uint16_t level[2][4]; // [sensor][dark, r, g, b]
        for (int c = 0; c < 4; c++) {
            for (int s = s0; s <= s1; s++)
                _ledCol[s][0] = (c == 0) ? CRGB(CRGB::Black) : strobe[c - 1];
            FastLED.show();
            delay(50); // Optical & LDR settling
            for (int s = s0; s <= s1; s++) level[s][c] = sampleLdrAverage(ldrPin[s], 8);
        }

        for (int s = s0; s <= s1; s++) {
            ColorReading &out = color[s];
            out.dark = level[s][0];
            out.color_id = 0;
            for (int c = 0; c < 3; c++) {
                const int32_t d = (int32_t)level[s][c + 1] - (int32_t)out.dark;
                out.rgb[c] = (uint16_t)max(d, (int32_t)0);
                if (out.rgb[c] > out.rgb[out.color_id]) out.color_id = c;
            }
            _ledCol[s][0] = strobe[out.color_id]; // Visual feedback for 600 ms
        }
        const CRGB indicatorBefore = _ledIndicator[0];
        _ledIndicator[0] = strobe[color[s0].color_id]; // Indicator shows the result too
        FastLED.show();
        delay(600);
        for (int s = s0; s <= s1; s++)
            _ledCol[s][0] = CRGB::Black;
        _ledIndicator[0] = indicatorBefore;
        FastLED.show();
        colorReadMs = millis() | 1; // Never 0 once read
        return color[s0].color_id;
    }

private:
    CRGB _ledCol[2][1];
    CRGB _ledIndicator[1];
    Adafruit_VL53L0X _tofSensors[3];
    uint8_t _bmi160_addr = BMI160_ADDR;
    int32_t _tofLpf[3]  = {-1, -1, -1}; // Continuous fixed-point LPF state (-1 = empty)
    int32_t _wallLpf[3] = {-1, -1, -1}; // Wall-following LPF state (-1 = empty)

    // Integer low-pass filter step; an empty state (-1) latches the first value
    static int32_t lowPass(int32_t &state, int32_t target, int32_t alpha_pct) {
        state = (state < 0) ? target : (alpha_pct * target + (100 - alpha_pct) * state + 50) / 100;
        return state;
    }

    static uint16_t sampleLdrAverage(uint8_t pin, uint8_t samples) {
        uint32_t sum = 0;
        analogRead(pin); // Flush ADC mux
        analogRead(pin);
        for (uint8_t i = 0; i < samples; i++) {
            sum += analogRead(pin);
            delay(2);
        }
        return (uint16_t)(sum / samples);
    }

    // Pitch and roll in integer degrees from an accelerometer vector
    void setAttitude(float ax, float ay, float az) {
        imu.pitch_deg = (int16_t)(atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_IMU);
        imu.roll_deg  = (int16_t)(atan2f(ay, az) * RAD_TO_DEG_IMU);
    }

    // ── Raw I2C register access on Wire (BMI160, VL53L0X before its driver runs)
    static bool i2cProbe(uint8_t addr) {
        Wire.beginTransmission(addr);
        return Wire.endTransmission() == 0;
    }

    static bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        Wire.write(val);
        return Wire.endTransmission() == 0;
    }

    static int i2cRead8(uint8_t addr, uint8_t reg) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        if (Wire.endTransmission(false) != 0) return -1;
        if (Wire.requestFrom(addr, (uint8_t)1) != 1) return -1;
        return Wire.read();
    }

    // Burst-read gyro XYZ then accel XYZ (raw int16) from the BMI160
    bool readBmiRaw(int16_t raw[6]) {
        Wire.beginTransmission(_bmi160_addr);
        Wire.write(BMI160_REG_DATA_0);
        if (Wire.endTransmission() != 0 || Wire.requestFrom(_bmi160_addr, (uint8_t)12) != 12) return false;
        for (int k = 0; k < 6; k++) raw[k] = (int16_t)(Wire.read() | (Wire.read() << 8));
        return true;
    }

    // The BMI160 sometimes does not answer right after power-up: probe it
    // (chip ID 0xD1 at 0x68 or 0x69) up to IMU_INIT_TRIES times, then soft-reset it
    bool initIMU() {
        imu.ok = false;
        int id = -1;
        for (uint8_t attempt = 1; attempt <= IMU_INIT_TRIES && !imu.ok; attempt++) {
            for (uint8_t addr : {BMI160_ADDR, (uint8_t)(BMI160_ADDR + 1)}) { // SDO low / high
                id = i2cRead8(addr, BMI160_REG_CHIPID);
                if (id == 0xD1) {
                    _bmi160_addr = addr;
                    imu.ok = true;
                    if (attempt > 1)
                        Serial.printf("[IMU] BMI160 answered on attempt %u\n", attempt);
                    break;
                }
            }
            if (!imu.ok)
                delay(IMU_INIT_RETRY_MS);
        }
        if (!imu.ok) {
            Serial.printf("[WARN] BMI160 IMU not responding on I2C0 after %u tries (last ID read %d)\n",
                          IMU_INIT_TRIES, id);
            return false;
        }

        i2cWrite(_bmi160_addr, BMI160_REG_CMD, 0xB6); // Soft reset: known state after a warm reset
        delay(60);                                    // >= 55 ms after the soft reset

        i2cWrite(_bmi160_addr, BMI160_REG_CMD, BMI160_CMD_ACC_MODE_NORMAL);
        delay(10);
        i2cWrite(_bmi160_addr, BMI160_REG_CMD, BMI160_CMD_GYR_MODE_NORMAL);
        delay(100); // >= 80 ms from suspend to normal mode before configuring
        i2cWrite(_bmi160_addr, BMI160_REG_ACC_CONF, 0x2B);  // 800 Hz ODR, normal bandwidth
        i2cWrite(_bmi160_addr, BMI160_REG_GYR_CONF, 0x2B);  // 800 Hz ODR, normal bandwidth
        i2cWrite(_bmi160_addr, BMI160_REG_ACC_RANGE, 0x05); // +/-4 g
        i2cWrite(_bmi160_addr, BMI160_REG_GYR_RANGE, 0x02); // +/-500 deg/s

        Serial.printf("[OK] BMI160 IMU initialized at 0x%02X on I2C0.\n", _bmi160_addr);
        return true;
    }

    // Poll VL53L0X IDENTIFICATION_MODEL_ID (0xC0) until it reads zero
    // (wantZero) or non-zero, for at most timeoutMs
    static bool vl53WaitModelId(uint8_t addr, bool wantZero, uint32_t timeoutMs) {
        const uint32_t t0 = millis();
        do {
            const int id = i2cRead8(addr, 0xC0);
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
        i2cWrite(a, 0xBF, 0x00);          // SOFT_RESET_GO2_SOFT_RESET_N: enter reset
        vl53WaitModelId(a, true, 50);
        i2cWrite(a, 0xBF, 0x01);          // Release reset
        if (!vl53WaitModelId(a, false, 50)) {
            if (!i2cProbe(0x29)) {
                Serial.println("[WARN] Front ToF did not come back after soft reset");
            }
            return; // Either lost, or it already went back to 0x29
        }
        i2cWrite(a, 0x8A, 0x29);          // I2C_SLAVE_DEVICE_ADDRESS (7-bit) -> default
        delay(2);
    }

    // Log every device answering on I2C0 (diagnostics before / after ToF start-up)
    static void scanI2C0(const char *when) {
        Serial.printf("[I2C0] %s:", when);
        uint8_t n = 0;
        for (uint8_t a = 1; a < 127; a++) {
            if (i2cProbe(a)) {
                Serial.printf(" 0x%02X", a);
                n++;
            }
        }
        Serial.println(n ? "" : " nothing");
    }

    // Wake the ToFs one at a time (front has no XSHUT) and move each from the
    // default 0x29 to its own address. Every sensor is retried; a front sensor
    // that still fails is moved off 0x29 so it cannot collide with the left and
    // right sensors, which also start at 0x29.
    void initToF() {
        static const int8_t   xshut[3] = {-1, PIN_TOFL_XSHUT, PIN_TOFR_XSHUT};
        static const uint8_t  addr[3]  = {TOF_FRONT_ADDR, TOFL_ADDR, TOFR_ADDR};
        static const char    *name[3]  = {"Front", "Left ", "Right"};

        pinMode(PIN_TOFL_XSHUT, OUTPUT);
        pinMode(PIN_TOFR_XSHUT, OUTPUT);
        digitalWrite(PIN_TOFL_XSHUT, LOW);
        digitalWrite(PIN_TOFR_XSHUT, LOW);
        Serial.printf("[ToF] Waiting %lu ms (left/right off, front booting)...\n",
                      (unsigned long)TOF_BOOT_DELAY_MS);
        delay(TOF_BOOT_DELAY_MS); // Left/right fully off; front (always powered) finishes booting
        scanI2C0("before ToF start-up (expect IMU 0x68/0x69, OLED 0x3C, front ToF 0x29 or 0x32)");

        for (uint8_t i = 0; i < 3; i++) {
            if (xshut[i] >= 0) {
                if (i2cProbe(0x29)) // Something (a failed front sensor) still sits on 0x29
                    Serial.printf("[WARN] 0x29 is still occupied before the %s ToF starts\n", name[i]);
                digitalWrite(xshut[i], HIGH);
                Serial.printf("[ToF] %s switched on, waiting %lu ms before init...\n", name[i],
                              (unsigned long)TOF_BOOT_DELAY_MS);
                delay(TOF_BOOT_DELAY_MS); // Let the sensor boot before talking to it
            }
            tof.ok[i] = false;
            for (uint8_t attempt = 1; attempt <= TOF_INIT_TRIES && !tof.ok[i]; attempt++) {
                if (i == TOF_FRONT)
                    recoverFrontToFAddress(); // Back to 0x29 if it kept 0x32 over a warm reset
                tof.ok[i] = _tofSensors[i].begin(addr[i], false, &Wire);
                if (!tof.ok[i]) {
                    Serial.printf("[WARN] %s ToF init failed (try %u/%u)\n", name[i], attempt, TOF_INIT_TRIES);
                    if (xshut[i] >= 0) { // Power-cycle it through XSHUT before the next try
                        digitalWrite(xshut[i], LOW);
                        delay(10);
                        digitalWrite(xshut[i], HIGH);
                    }
                    delay(TOF_RETRY_MS);
                }
            }
            if (tof.ok[i]) {
                _tofSensors[i].startRangeContinuous(33);
                Serial.printf("[OK] %s ToF remapped to 0x%02X\n", name[i], addr[i]);
            } else {
                if (xshut[i] >= 0) {
                    digitalWrite(xshut[i], LOW); // Keep a dead side sensor off the bus
                } else if (i2cProbe(0x29)) {
                    // Front answers but won't initialise: move it off 0x29 so it can't
                    // collide with the left / right sensors that start there
                    i2cWrite(0x29, 0x8A, TOF_FRONT_ADDR);
                    delay(2);
                    Serial.printf("[WARN] Front ToF moved off 0x29 to 0x%02X so the side sensors can start\n",
                                  TOF_FRONT_ADDR);
                }
                Serial.printf("[FAIL] %s ToF not working%s\n", name[i],
                              i == TOF_FRONT ? " (power-cycle the robot; an XSHUT pin on the front "
                                               "sensor makes resets reliable)" : "");
            }
            if (i < 2) {
                Serial.printf("[ToF] Waiting %lu ms before the next sensor...\n",
                              (unsigned long)TOF_INIT_GAP_MS);
                delay(TOF_INIT_GAP_MS); // Gap before switching on the next sensor
            }
        }
        scanI2C0("after ToF start-up (expect 0x30 right, 0x31 left, 0x32 front)");
        Serial.printf("[ToF] Front %s | Left %s | Right %s\n", tof.ok[TOF_FRONT] ? "OK" : "FAIL",
                      tof.ok[TOF_LEFT] ? "OK" : "FAIL", tof.ok[TOF_RIGHT] ? "OK" : "FAIL");
    }
};

// Global sensor instance
inline SensorManager sensors;
