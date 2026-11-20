// =============================================================================
//  test_color_led.cpp  –  Color LED Diagnostic for GPIO 11 & GPIO 3
//  Robot: EN2533 Zeven Quadruped (ESP32-S3)
// =============================================================================
//  Pin 11: Color Sensor 1 WS2812B (Verified working)
//  Pin 3:  Color Sensor 2 WS2812B (New assignment, moved from GPIO 12)
// =============================================================================

#include <Arduino.h>
#include <FastLED.h>

constexpr uint8_t PIN_LED_11 = 11; // Color Sensor 1 LED
constexpr uint8_t PIN_LED_3  = 3;  // Color Sensor 2 LED (GPIO 3)

CRGB leds11[1];
CRGB leds3[1];

void setup() {
    Serial.begin(115200);
    delay(1500);

    Serial.println("\n=======================================================");
    Serial.println("  ESP32-S3 Dual Color LED Diagnostic (GPIO 11 & GPIO 3) ");
    Serial.println("=======================================================");
    Serial.printf("  • LED 1: GPIO %u (Sensor 1)\n", PIN_LED_11);
    Serial.printf("  • LED 2: GPIO %u (Sensor 2)\n", PIN_LED_3);
    Serial.println("-------------------------------------------------------\n");

    // Initialize both LEDs using FastLED
    FastLED.addLeds<WS2812B, PIN_LED_11, GRB>(leds11, 1);
    FastLED.addLeds<WS2812B, PIN_LED_3,  GRB>(leds3,  1);
    FastLED.clear(true);
}

void loop() {
    // 1. Both RED
    Serial.println("[TEST] LEDs -> RED (255, 0, 0)...");
    leds11[0] = CRGB::Red;
    leds3[0]  = CRGB::Red;
    FastLED.show();
    delay(1500);

    // 2. Both GREEN
    Serial.println("[TEST] LEDs -> GREEN (0, 255, 0)...");
    leds11[0] = CRGB::Green;
    leds3[0]  = CRGB::Green;
    FastLED.show();
    delay(1500);

    // 3. Both BLUE
    Serial.println("[TEST] LEDs -> BLUE (0, 0, 255)...");
    leds11[0] = CRGB::Blue;
    leds3[0]  = CRGB::Blue;
    FastLED.show();
    delay(1500);

    // 4. Alternate: LED 1 RED, LED 2 BLUE
    Serial.println("[TEST] LED 1 RED | LED 2 BLUE...");
    leds11[0] = CRGB::Red;
    leds3[0]  = CRGB::Blue;
    FastLED.show();
    delay(1500);

    // 5. Alternate: LED 1 BLUE, LED 2 GREEN
    Serial.println("[TEST] LED 1 BLUE | LED 2 GREEN...");
    leds11[0] = CRGB::Blue;
    leds3[0]  = CRGB::Green;
    FastLED.show();
    delay(1500);

    // 6. Turn OFF
    Serial.println("[TEST] LEDs -> OFF\n");
    leds11[0] = CRGB::Black;
    leds3[0]  = CRGB::Black;
    FastLED.show();
    delay(1000);
}
