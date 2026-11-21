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
// =============================================================================

#include <Arduino.h>
#include <cmath>
#include "config.h"
#include "settings.h"
#include "kinematics.h"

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

// Convert angle in degrees [0..180] to pulse width in microseconds [SERVO_MIN_US..SERVO_MAX_US]
inline uint32_t angleToUs(float deg) {
    if (isnan(deg)) deg = 90.0f;
    deg = constrain(deg, 0.0f, 180.0f);
    return SERVO_MIN_US + (uint32_t)((deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
}

// Convert pulse width in microseconds to LEDC 14-bit duty count
inline uint32_t usToDuty(uint32_t us) {
    return (uint32_t)(((uint64_t)us * ((1UL << SERVO_LEDC_RES_BITS) - 1)) / SERVO_PERIOD_US);
}

#if !HAVE_MCPWM
// Fallback soft-timer PWM if MCPWM headers are absent
static volatile uint32_t _soft_us_gripper = SERVO_MID_US;
static volatile uint32_t _soft_us_extra   = SERVO_MID_US;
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
    else              digitalWrite(EXTRA_SERVO_PIN, LOW);
    delayMicroseconds(max_us - min_us);
    digitalWrite(GRAB_SERVO_PIN, LOW);
    digitalWrite(EXTRA_SERVO_PIN, LOW);
}

static inline void _initSoftPwm() {
    pinMode(GRAB_SERVO_PIN, OUTPUT);
    pinMode(EXTRA_SERVO_PIN, OUTPUT);
    esp_timer_create_args_t timer_args = {};
    timer_args.callback = &_soft_pwm_callback;
    timer_args.name = "soft_servo_pwm";
    esp_timer_create(&timer_args, &_soft_timer);
    esp_timer_start_periodic(_soft_timer, SERVO_PERIOD_US);
}
#endif

class ServoController {
public:
    // Per-servo angular trim offsets in degrees (-15.0° .. +15.0°)
    float servoTrim[8] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    /**
     * Initialize hardware PWM channels on the ESP32-S3.
     */
    bool begin() {
        Serial.println("[SERVOS] Initializing 8 LEDC PWM channels (50 Hz, 14-bit) for legs...");
        for (int i = 0; i < 8; i++) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
            ledcAttach(SERVO_PIN[i], SERVO_PWM_FREQ, SERVO_LEDC_RES_BITS);
#else
            ledcSetup(i, SERVO_PWM_FREQ, SERVO_LEDC_RES_BITS);
            ledcAttachPin(SERVO_PIN[i], i);
#endif
            _lastUs[i] = SERVO_MID_US;
        }

        Serial.println("[SERVOS] Initializing Gripper (GPIO 4) & Aux Servo (GPIO 41)...");
#if HAVE_MCPWM
        mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, GRAB_SERVO_PIN);
        mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, EXTRA_SERVO_PIN);
        mcpwm_config_t mcpwm_cfg = {};
        mcpwm_cfg.frequency = SERVO_PWM_FREQ;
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

        // Load persisted calibration trims from NVS
        loadTrims();

        // Immediately command neutral standing pose (90 deg)
        standPose();
        Serial.println("[OK] Direct ESP32-S3 Hardware Servos initialized.");
        return true;
    }

    /**
     * Load servo trims from NVS Flash (namespace: "trims").
     */
    void loadTrims() {
        Preferences prefs;
        prefs.begin("trims", true);
        for (int i = 0; i < 8; i++) {
            char key[8];
            snprintf(key, sizeof(key), "t%d", i);
            float t = prefs.getFloat(key, 0.0f);
            if (isnan(t)) t = 0.0f;
            servoTrim[i] = constrain(t, -15.0f, 15.0f);
        }
        prefs.end();
        Serial.printf("[TRIMS] Loaded: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f]\n",
                      servoTrim[0], servoTrim[1], servoTrim[2], servoTrim[3],
                      servoTrim[4], servoTrim[5], servoTrim[6], servoTrim[7]);
    }

    /**
     * Save current servo trims permanently to NVS Flash.
     */
    void saveTrims() {
        Preferences prefs;
        prefs.begin("trims", false);
        for (int i = 0; i < 8; i++) {
            char key[8];
            snprintf(key, sizeof(key), "t%d", i);
            prefs.putFloat(key, servoTrim[i]);
        }
        prefs.end();
        Serial.println("[TRIMS] Saved to NVS flash successfully.");
    }

    /**
     * Write single servo pulse width in microseconds directly.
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
     * Write single servo angle in absolute degrees [0.0° .. 180.0°] (90° = neutral).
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
     * Write all 8 leg joint angles plus ball grab mechanism servo.
     */
    void write(const JointTargets &targets) {
        for (int i = 0; i < 8; i++) {
            writeAngle(i, targets.angle[i]);
        }
        writeAngle(CH_GRAB, targets.angle[CH_GRAB]);
    }

    /**
     * Move all servos to neutral standing position (90 deg).
     */
    void standPose() {
        for (int i = 0; i < 8; i++) {
            writeAngle(i, 90.0f);
        }
        writeAngle(CH_GRAB, GRAB_HOME_ANGLE);
    }

    /**
     * Query last commanded pulse in microseconds.
     */
    uint32_t lastUs(int i) const {
        return (i >= 0 && i < 10) ? _lastUs[i] : SERVO_MID_US;
    }

    /**
     * Query last commanded angle in degrees.
     */
    float lastDeg(int i) const {
        if (i < 0 || i > 9) return 90.0f;
        float us = (float)_lastUs[i];
        return (us - (float)SERVO_MIN_US) * 180.0f / (float)(SERVO_MAX_US - SERVO_MIN_US);
    }

    bool isConnected() const { return _connected; }

private:
    bool _connected = false;
    uint32_t _lastUs[10] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
};
