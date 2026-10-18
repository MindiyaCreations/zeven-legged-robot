#pragma once
// =============================================================================
//  servo_ctrl.h  –  8-Channel Servo Controller via PCA9685 (I2C)
//  Direct lightweight register driver using Wire (no external library required)
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "kinematics.h"

// -----------------------------------------------------------------------------
//  PCA9685 Register Definitions
// -----------------------------------------------------------------------------
constexpr uint8_t PCA9685_REG_MODE1       = 0x00;
constexpr uint8_t PCA9685_REG_MODE2       = 0x01;
constexpr uint8_t PCA9685_REG_LED0_ON_L   = 0x06;
constexpr uint8_t PCA9685_REG_PRESCALE    = 0xFE;

// Map degrees (delta from 90-deg neutral) -> microseconds
// delta = 0  -> SERVO_MID_US (1500 us)
// delta = +90 -> SERVO_MAX_US (2500 us)   (full CW)
// delta = -90 -> SERVO_MIN_US (500 us)    (full CCW)
inline uint32_t degToUs(float deltaDeg) {
    deltaDeg = fmaxf(-90.0f, fminf(90.0f, deltaDeg));
    float us = SERVO_MID_US + deltaDeg * (float)(SERVO_MAX_US - SERVO_MID_US) / 90.0f;
    return (uint32_t)fmaxf((float)SERVO_MIN_US, fminf((float)SERVO_MAX_US, us));
}

// Convert pulse width in microseconds to 12-bit PCA9685 tick count (0..4095) for SERVO_FREQ PWM
// Period = 1,000,000 / SERVO_FREQ µs (e.g. 10,000 µs at 100 Hz, 20,000 µs at 50 Hz)
constexpr uint32_t SERVO_PERIOD_US = 1000000UL / SERVO_FREQ;
inline uint16_t usToTicks(uint32_t us) {
    uint32_t ticks = (us * 4096UL + (SERVO_PERIOD_US / 2)) / SERVO_PERIOD_US;
    return (uint16_t)fminf(4095.0f, (float)ticks);
}

class ServoController {
public:
    /**
     * Initialize PCA9685 at given I2C address (default 0x40) with 50 Hz PWM.
     */
    bool begin(uint8_t addr = PCA9685_ADDR) {
        _addr = addr;

        // Ensure I2C bus is initialized
        Wire.begin(I2C_SDA, I2C_SCL);
        Wire.setClock(400000);

        // Ping PCA9685
        Wire.beginTransmission(_addr);
        if (Wire.endTransmission() != 0) {
            Serial.printf("[ERROR] PCA9685 not detected at I2C address 0x%02X!\n", _addr);
            _connected = false;
            return false;
        }

        // 1. Reset MODE1
        writeRegister(PCA9685_REG_MODE1, 0x00);

        // 2. Set PWM frequency to 50 Hz (prescale = 121)
        setPWMFreq(SERVO_FREQ);

        // 3. Set MODE2 to totem pole (OUTDRV = 1) for driving servos directly
        writeRegister(PCA9685_REG_MODE2, 0x04);

        // 4. Set MODE1: Auto-Increment (bit 5) enabled, normal mode
        writeRegister(PCA9685_REG_MODE1, 0x20);

        _connected = true;

        // Move to standing pose immediately
        standPose();
        Serial.printf("[OK] PCA9685 initialized at 0x%02X (50 Hz, 8 channels)\n", _addr);
        return true;
    }

    /**
     * Set PWM pulse for a given channel with on and off counts (0..4095).
     */
    void setPWM(uint8_t channel, uint16_t on, uint16_t off) {
        if (channel > 15 || !_connected) return;
        uint8_t reg = PCA9685_REG_LED0_ON_L + 4 * channel;
        Wire.beginTransmission(_addr);
        Wire.write(reg);
        Wire.write((uint8_t)(on & 0xFF));
        Wire.write((uint8_t)((on >> 8) & 0x0F));
        Wire.write((uint8_t)(off & 0xFF));
        Wire.write((uint8_t)((off >> 8) & 0x0F));
        Wire.endTransmission();
    }

    /**
     * Set pulse width in microseconds for a channel.
     */
    void setMicroseconds(uint8_t channel, uint32_t us) {
        uint16_t off = usToTicks(us);
        setPWM(channel, 0, off);
    }

    // Per-servo trim in degrees, added to the final servo angle (matches root main.cpp)
    float servoTrim[8] = {
        0, 0,     // FL1 FL2
        0, 0,     // RL1 RL2
        0, 0,     // FR1 FR2
        0, 0      // RR1 RR2
    };

    /**
     * Write single servo angle in absolute degrees (0..180, 90 = neutral mid).
     * Matches writeServo() from root main.cpp exactly.
     */
    void writeAngle(uint8_t channel, float angleDeg) {
        if (channel > 7 || !_connected) return;
        angleDeg += servoTrim[channel];
        if (angleDeg < 0.0f)   angleDeg = 0.0f;
        if (angleDeg > 180.0f) angleDeg = 180.0f;
        float us = (float)SERVO_MIN_US + (angleDeg * (float)(SERVO_MAX_US - SERVO_MIN_US)) / 180.0f;
        uint32_t usInt = (uint32_t)(us + 0.5f);
        setMicroseconds(SERVO_CHANNEL[channel], usInt);
        _lastUs[channel] = usInt;
    }

    /**
     * Write all 8 joint angles (absolute degrees 0..180).
     */
    void write(const JointTargets& targets) {
        for (int i = 0; i < 8; i++) {
            writeAngle(i, targets.angle[i]);
        }
    }

    /** Move all servos to neutral position (90 deg = mid position 1500 µs). */
    void standPose() {
        for (int i = 0; i < 8; i++) {
            writeAngle(i, 90.0f);
        }
    }

    /** Return last commanded µs for joint i (for diagnostics). */
    uint32_t lastUs(int i) const { return (i >= 0 && i < 8) ? _lastUs[i] : SERVO_MID_US; }

    /** Return last commanded angle in degrees (0..180 deg) for joint i. */
    float lastDeg(int i) const {
        if (i < 0 || i > 7) return 90.0f;
        float us = (float)_lastUs[i];
        return (us - (float)SERVO_MIN_US) * 180.0f / (float)(SERVO_MAX_US - SERVO_MIN_US);
    }

    /** Check if PCA9685 responded during begin(). */
    bool isConnected() const { return _connected; }

private:
    uint8_t  _addr = PCA9685_ADDR;
    bool     _connected = false;
    uint32_t _lastUs[8] = {};

    void writeRegister(uint8_t reg, uint8_t val) {
        Wire.beginTransmission(_addr);
        Wire.write(reg);
        Wire.write(val);
        Wire.endTransmission();
    }

    void setPWMFreq(float freq) {
        // prescale = round(25MHz / (4096 * freq)) - 1
        float prescaleval = 25000000.0f;
        prescaleval /= 4096.0f;
        prescaleval /= freq;
        prescaleval -= 1.0f;
        uint8_t prescale = (uint8_t)(prescaleval + 0.5f);

        // Read current MODE1
        Wire.beginTransmission(_addr);
        Wire.write(PCA9685_REG_MODE1);
        Wire.endTransmission();
        Wire.requestFrom(_addr, (uint8_t)1);
        uint8_t oldmode = Wire.available() ? Wire.read() : 0x00;

        // SLEEP bit must be 1 to write PRE_SCALE
        uint8_t newmode = (oldmode & ~0x80) | 0x10;
        writeRegister(PCA9685_REG_MODE1, newmode);
        writeRegister(PCA9685_REG_PRESCALE, prescale);
        writeRegister(PCA9685_REG_MODE1, oldmode);
        delayMicroseconds(500); // 500 µs wait for internal oscillator to stabilize
        writeRegister(PCA9685_REG_MODE1, oldmode | 0xA0); // RESTART + Auto-Increment
    }
};
