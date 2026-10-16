#pragma once
// =============================================================================
//  servo_ctrl.h  –  8-Channel Servo Controller using ESP32 LEDC
// =============================================================================
#include <Arduino.h>
#include "config.h"
#include "kinematics.h"

// Map microseconds → LEDC duty cycle
inline uint32_t usToDuty(uint32_t us) {
    // Period = 1e6 / 50 = 20000 µs
    // duty   = (us / 20000) * (2^16 - 1)
    return (uint32_t)((uint64_t)us * ((1UL << SERVO_RES) - 1) / 20000UL);
}

// Map radians (delta from stand) → microseconds
inline uint32_t radToUs(float rad) {
    // clamp to ±SERVO_MAX_RAD
    rad = fmaxf(-SERVO_MAX_RAD, fminf(SERVO_MAX_RAD, rad));
    // map: -MAX_RAD → MIN_US,  0 → MID_US,  +MAX_RAD → MAX_US
    float us = SERVO_MID_US + rad * (float)(SERVO_MAX_US - SERVO_MID_US) / SERVO_MAX_RAD;
    return (uint32_t)fmaxf(SERVO_MIN_US, fminf(SERVO_MAX_US, us));
}


class ServoController {
public:
    void begin() {
        for (int i = 0; i < 8; i++) {
            ledcSetup(i, SERVO_FREQ, SERVO_RES);
            ledcAttachPin(SERVO_PIN[i], i);
            // Move to standing (mid) position
            ledcWrite(i, usToDuty(SERVO_MID_US));
        }
    }

    /**
     * Write all 8 joint angles (radians, delta from stand pose).
     */
    void write(const JointTargets& targets) {
        for (int i = 0; i < 8; i++) {
            uint32_t us = radToUs(targets.angle[i]);
            ledcWrite(i, usToDuty(us));
            _lastUs[i] = us;
        }
    }

    /** Move all servos to standing pose (mid position). */
    void standPose() {
        for (int i = 0; i < 8; i++) {
            ledcWrite(i, usToDuty(SERVO_MID_US));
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

private:
    uint32_t _lastUs[8] = {};
};
