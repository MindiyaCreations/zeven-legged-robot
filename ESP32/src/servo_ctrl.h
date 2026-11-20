#pragma once
// =============================================================================
//  servo_ctrl.h  –  Direct ESP32-S3 GPIO Servo Controller (LEDC + MCPWM)
//  Robot: EN2533 Zeven Quadruped
//
//  Hardware Allocation:
//    • 8 Leg Servos:  Direct ESP32-S3 LEDC PWM (50 Hz, 14-bit resolution)
//                     PINS: {6, 5, 7, 17, 2, 1, 48, 47}
//    • Gripper Servo: Direct GPIO 4  via MCPWM Unit 0 / Timer 0 / OPR_A
//    • Extra Aux:     Direct GPIO 41 via MCPWM Unit 0 / Timer 0 / OPR_B
// =============================================================================
#include "config.h"
#include "kinematics.h"
#include <Arduino.h>
#include <cmath>

#if __has_include(<driver/mcpwm.h>)
#include <driver/mcpwm.h>
#define HAVE_MCPWM 1
#else
#define HAVE_MCPWM 0
#endif

#ifndef ESP_ARDUINO_VERSION_VAL
#define ESP_ARDUINO_VERSION_VAL(major, minor, patch) ((major << 16) | (minor << 8) | (patch))
#endif

constexpr uint32_t SERVO_LEDC_RES_BITS = 14;
constexpr uint32_t SERVO_PERIOD_US     = 20000; // 20,000 µs = 50 Hz

inline uint32_t angleToUs(float deg) {
    if (isnan(deg)) deg = 90.0f;
    deg = constrain(deg, 0.0f, 180.0f);
    return SERVO_MIN_US + (uint32_t)((deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
}

inline uint32_t usToDuty(uint32_t us) {
    return (uint32_t)(((uint64_t)us * ((1UL << SERVO_LEDC_RES_BITS) - 1)) / SERVO_PERIOD_US);
}

#if !HAVE_MCPWM
static volatile uint32_t _soft_us_gripper = 1500;
static volatile uint32_t _soft_us_extra   = 1500;
static esp_timer_handle_t _soft_timer     = NULL;

static void IRAM_ATTR _soft_pwm_callback(void* arg) {
    digitalWrite(GRAB_SERVO_PIN, HIGH);
    digitalWrite(EXTRA_SERVO_PIN, HIGH);
    uint32_t us_g = _soft_us_gripper;
    uint32_t us_e = _soft_us_extra;
    uint32_t min_us = (us_g < us_e) ? us_g : us_e;
    uint32_t max_us = (us_g > us_e) ? us_g : us_e;
    delayMicroseconds(min_us);
    if (us_g <= us_e) digitalWrite(GRAB_SERVO_PIN, LOW);
    else digitalWrite(EXTRA_SERVO_PIN, LOW);
    delayMicroseconds(max_us - min_us);
    digitalWrite(GRAB_SERVO_PIN, LOW);
    digitalWrite(EXTRA_SERVO_PIN, LOW);
}

static inline void _initSoftPwm() {
    pinMode(GRAB_SERVO_PIN, OUTPUT);
    pinMode(EXTRA_SERVO_PIN, OUTPUT);
    esp_timer_create_args_t timer_args;
    memset(&timer_args, 0, sizeof(timer_args));
    timer_args.callback = &_soft_pwm_callback;
    timer_args.name = "soft_servo_pwm";
    esp_timer_create(&timer_args, &_soft_timer);
    esp_timer_start_periodic(_soft_timer, 20000);
}
#endif

class ServoController {
public:
    // Per-servo trim in degrees (-15..+15 deg, added to final servo angle)
    float servoTrim[8] = {0, 0, 0, 0, 0, 0, 0, 0};

    /**
     * Initialize 8 LEDC PWM channels for legs + MCPWM for Gripper & Extra.
     */
    bool begin(uint8_t addr = 0) {
        (void)addr; // Kept for API compatibility

        Serial.println("[SERVOS] Initializing 8 LEDC PWM channels (50 Hz, 14-bit) for legs...");
        for (int i = 0; i < 8; i++) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
            ledcAttach(SERVO_PIN[i], SERVO_FREQ, SERVO_LEDC_RES_BITS);
#else
            ledcSetup(i, SERVO_FREQ, SERVO_LEDC_RES_BITS);
            ledcAttachPin(SERVO_PIN[i], i);
#endif
            _lastUs[i] = SERVO_MID_US;
        }

        Serial.println("[SERVOS] Initializing Gripper (GPIO 4) & Extra Servo (GPIO 41)...");
#if HAVE_MCPWM
        mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, GRAB_SERVO_PIN);
        mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, EXTRA_SERVO_PIN);
        mcpwm_config_t mcpwm_cfg;
        memset(&mcpwm_cfg, 0, sizeof(mcpwm_cfg));
        mcpwm_cfg.frequency = 50;
        mcpwm_cfg.cmpr_a = 0;
        mcpwm_cfg.cmpr_b = 0;
        mcpwm_cfg.counter_mode = MCPWM_UP_COUNTER;
        mcpwm_cfg.duty_mode = MCPWM_DUTY_MODE_0;
        mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &mcpwm_cfg);
#else
        _initSoftPwm();
#endif
        _lastUs[CH_GRAB] = SERVO_MID_US;
        _lastUs[9]       = SERVO_MID_US;

        _connected = true;

        // Move to neutral 90 deg standing pose immediately
        standPose();
        Serial.println("[OK] Direct ESP32-S3 Hardware PWM Servos initialized successfully.");
        return true;
    }

    /**
     * Set pulse width in microseconds directly.
     */
    void writeMicroseconds(uint8_t channel, uint32_t us) {
        if (channel >= 10) return;
        us = constrain(us, SERVO_MIN_US, SERVO_MAX_US);
        _lastUs[channel] = us;

        if (channel < 8) {
            uint32_t duty = usToDuty(us);
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
            ledcWrite(SERVO_PIN[channel], duty);
#else
            ledcWrite(channel, duty);
#endif
        }
        else if (channel == CH_GRAB) {
#if HAVE_MCPWM
            mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, us);
#else
            _soft_us_gripper = us;
#endif
        }
        else if (channel == 9) {
#if HAVE_MCPWM
            mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, us);
#else
            _soft_us_extra = us;
#endif
        }
    }

    /**
     * Write single servo angle in absolute degrees (0..180, 90 = neutral mid).
     */
    void writeAngle(uint8_t channel, float angleDeg) {
        if (channel > 9) return;
        if (isnan(angleDeg)) angleDeg = 90.0f;
        float trim = (channel < 8) ? servoTrim[channel] : 0.0f;
        if (isnan(trim)) trim = 0.0f;
        angleDeg += trim;
        angleDeg = constrain(angleDeg, 0.0f, 180.0f);
        uint32_t us = angleToUs(angleDeg);
        writeMicroseconds(channel, us);
    }

    /**
     * Write all 8 leg joint angles plus ball grab servo (CH_GRAB / ch 8).
     */
    void write(const JointTargets &targets) {
        for (int i = 0; i < 8; i++) {
            writeAngle(i, targets.angle[i]);
        }
        writeAngle(CH_GRAB, targets.angle[CH_GRAB]);
    }

    /** Move all servos to neutral standing position (90 deg). */
    void standPose() {
        for (int i = 0; i < 8; i++) {
            writeAngle(i, 90.0f);
        }
        writeAngle(CH_GRAB, GRAB_HOME_ANGLE);
    }

    /** Return last commanded µs for joint i (for diagnostics). */
    uint32_t lastUs(int i) const {
        return (i >= 0 && i < 10) ? _lastUs[i] : SERVO_MID_US;
    }

    /** Return last commanded angle in degrees (0..180 deg) for joint i. */
    float lastDeg(int i) const {
        if (i < 0 || i > 9) return 90.0f;
        float us = (float)_lastUs[i];
        return (us - (float)SERVO_MIN_US) * 180.0f / (float)(SERVO_MAX_US - SERVO_MIN_US);
    }

    /** Returns true since servos are directly attached to ESP32-S3 GPIO. */
    bool isConnected() const { return _connected; }

private:
    bool _connected = false;
    uint32_t _lastUs[10] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
};
