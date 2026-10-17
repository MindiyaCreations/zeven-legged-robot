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

// Map radians (delta from stand) → microseconds
inline uint32_t radToUs(float rad) {
    // clamp to ±SERVO_MAX_RAD
    rad = fmaxf(-SERVO_MAX_RAD, fminf(SERVO_MAX_RAD, rad));
    // map: -MAX_RAD → MIN_US,  0 → MID_US,  +MAX_RAD → MAX_US
    float us = SERVO_MID_US + rad * (float)(SERVO_MAX_US - SERVO_MID_US) / SERVO_MAX_RAD;
    return (uint32_t)fmaxf(SERVO_MIN_US, fminf(SERVO_MAX_US, us));
}

// Convert pulse width in microseconds to 12-bit PCA9685 tick count (0..4095) for 50 Hz PWM
// Period = 20,000 µs; Tick interval = 20,000 / 4096 ≈ 4.8828 µs
inline uint16_t usToTicks(uint32_t us) {
    uint32_t ticks = (us * 4096UL + 10000UL) / 20000UL;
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

    /**
     * Write all 8 joint angles (radians, delta from stand pose).
     */
    void write(const JointTargets& targets) {
        for (int i = 0; i < 8; i++) {
            uint32_t us = radToUs(targets.angle[i]);
            setMicroseconds(SERVO_CHANNEL[i], us);
            _lastUs[i] = us;
        }
    }

    /** Move all servos to standing pose (mid position 1500 µs). */
    void standPose() {
        for (int i = 0; i < 8; i++) {
            setMicroseconds(SERVO_CHANNEL[i], SERVO_MID_US);
            _lastUs[i] = SERVO_MID_US;
        }
    }

    /** Return last commanded µs for joint i (for diagnostics). */
    uint32_t lastUs(int i) const { return _lastUs[i]; }

    /** Return last commanded angle in degrees for joint i. */
    float lastDeg(int i) const {
        float us  = (float)_lastUs[i];
        float rad = (us - SERVO_MID_US) * SERVO_MAX_RAD / (SERVO_MAX_US - SERVO_MID_US);
        return rad * 180.0f / M_PI;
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
