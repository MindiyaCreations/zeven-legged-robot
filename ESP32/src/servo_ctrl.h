#pragma once
// =============================================================================
//  servo_ctrl.h – Direct ESP32-S3 Hardware PWM Servo Controller
//  Robot: EN2533 Zeven Quadruped
//
//  Hardware Allocation:
//    • 8 Leg Servos:  ESP32-S3 LEDC PWM (50 Hz, 14-bit resolution)
//                     Pins: {6, 5, 7, 17, 2, 1, 48, 47}
//    • Gripper Servo: Direct GPIO 4  via MCPWM Unit 0 / Timer 0 / OPR_A
//    • Extra Aux:     Direct GPIO 41 via MCPWM Unit 0 / Timer 0 / OPR_B
//  Trims come from g_settings.servo_trim (loaded from NVS before begin()).
// =============================================================================

#include <Arduino.h>
#include <cmath>
#include "config.h"
#include "settings.h"
#include "kinematics.h"

#include <driver/mcpwm.h>

#ifndef ESP_ARDUINO_VERSION_VAL
#define ESP_ARDUINO_VERSION_VAL(major, minor, patch) ((major << 16) | (minor << 8) | (patch))
#endif
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
#define SERVO_LEDC_CORE3 1 // Core 3.x LEDC API addresses channels by pin
#endif

constexpr uint32_t SERVO_LEDC_RES_BITS = 14;
constexpr uint32_t SERVO_PERIOD_US     = 20000; // 20,000 µs = 50 Hz
constexpr uint8_t  CH_AUX              = 9;     // Auxiliary servo (MCPWM OPR_B)

// Convert angle in degrees [0..180] to pulse width in microseconds [SERVO_MIN_US..SERVO_MAX_US]
inline uint32_t angleToUs(float deg) {
    deg = constrain(deg, 0.0f, 180.0f);
    return SERVO_MIN_US + (uint32_t)((deg * (float)(SERVO_MAX_US - SERVO_MIN_US) / 180.0f) + 0.5f);
}

// Convert pulse width in microseconds to LEDC 14-bit duty count (pure 32-bit arithmetic with rounding)
inline uint32_t usToDuty(uint32_t us) {
    return (uint32_t)(((us * ((1UL << SERVO_LEDC_RES_BITS) - 1)) + (SERVO_PERIOD_US >> 1)) / SERVO_PERIOD_US);
}

class ServoController {
public:
    /**
     * Initialize hardware PWM channels and command the neutral pose.
     */
    bool begin() {
        Serial.println("[SERVOS] Initializing 8 LEDC PWM channels (50 Hz, 14-bit) for legs...");
        for (int i = 0; i < 8; i++) {
#ifdef SERVO_LEDC_CORE3
            ledcAttach(SERVO_PIN[i], SERVO_PWM_FREQ, SERVO_LEDC_RES_BITS);
#else
            ledcSetup(i, SERVO_PWM_FREQ, SERVO_LEDC_RES_BITS);
            ledcAttachPin(SERVO_PIN[i], i);
#endif
        }

        Serial.println("[SERVOS] Initializing Gripper (GPIO 4) & Aux Servo (GPIO 41) via MCPWM...");
        mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, GRAB_SERVO_PIN);
        mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, EXTRA_SERVO_PIN);
        mcpwm_config_t mcpwm_cfg = {};
        mcpwm_cfg.frequency = SERVO_PWM_FREQ;
        mcpwm_cfg.counter_mode = MCPWM_UP_COUNTER;
        mcpwm_cfg.duty_mode = MCPWM_DUTY_MODE_0;
        mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &mcpwm_cfg);

        // Neutral standing pose (90 deg legs, gripper at its home angle)
        for (int i = 0; i < 8; i++) {
            writeAngle(i, 90.0f);
        }
        writeAngle(CH_GRAB, g_settings.gripper.home_angle);
        Serial.println("[OK] Direct ESP32-S3 Hardware Servos initialized.");
        return true;
    }

    /**
     * Write single servo pulse width in microseconds directly.
     */
    void writeMicroseconds(uint8_t channel, uint32_t us) {
        if (channel > CH_AUX) return;
        us = constrain(us, SERVO_MIN_US, SERVO_MAX_US);
        _lastUs[channel] = us;

        if (channel < 8) {
#ifdef SERVO_LEDC_CORE3
            ledcWrite(SERVO_PIN[channel], usToDuty(us));
#else
            ledcWrite(channel, usToDuty(us));
#endif
        } else {
            mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0,
                                 channel == CH_GRAB ? MCPWM_OPR_A : MCPWM_OPR_B, us);
        }
    }

    /**
     * Write single servo angle in absolute degrees [0.0° .. 180.0°] (90° = neutral),
     * adding the leg's calibration trim.
     */
    void writeAngle(uint8_t channel, float angleDeg) {
        if (isnan(angleDeg)) angleDeg = 90.0f;
        if (channel < 8 && !isnan(g_settings.servo_trim[channel])) {
            angleDeg += g_settings.servo_trim[channel];
        }
        writeMicroseconds(channel, angleToUs(angleDeg));
    }

    /**
     * Write all 8 leg joint angles plus ball grab mechanism servo.
     */
    void write(const JointTargets &targets) {
        for (int i = 0; i < NUM_SERVOS; i++) {
            writeAngle(i, targets.angle[i]);
        }
    }

    /**
     * Query last commanded angle in degrees (including trim).
     */
    float lastDeg(int i) const {
        if (i < 0 || i > CH_AUX) return 90.0f;
        return ((float)_lastUs[i] - (float)SERVO_MIN_US) * 180.0f / (float)(SERVO_MAX_US - SERVO_MIN_US);
    }

private:
    uint32_t _lastUs[10] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
};
