// LED test: lights two LEDs in green, nothing else.
//
//   pio run -e led_test -t upload
//
// Drives both LED connectors of the main board:
//   P5   key lights (APA102): pin 1 GND, 2 data IO8, 3 clock IO7, 4 supply
//   P12  NeoPixel header:     pin 1 GND, 2 data IO46, 3 supply
// The boost and the motor driver stay off.

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

#define NEO_PIN 46
#define LED_CI 7
#define LED_DI 8

#define EN_8V_PIN 21
#define SLEEP_DRIVE 9

static const int NUM_LEDS = 2;

// Change the color here, 0 to 255 each.
static const uint8_t RED = 0;
static const uint8_t GREEN = 60;
static const uint8_t BLUE = 0;

static Adafruit_NeoPixel neo(NUM_LEDS, NEO_PIN, NEO_GRB + NEO_KHZ800);

static void apaByte(uint8_t value)
{
    for (int bit = 7; bit >= 0; bit--)
    {
        digitalWrite(LED_DI, (value >> bit) & 1);
        delayMicroseconds(1);
        digitalWrite(LED_CI, HIGH); // the LED reads data on the rising edge
        delayMicroseconds(1);
        digitalWrite(LED_CI, LOW);
    }
}

static void apaShow()
{
    for (int i = 0; i < 4; i++) apaByte(0x00); // start frame
    for (int i = 0; i < NUM_LEDS; i++)
    {
        apaByte(0xE0 | 31); // full global brightness, the color sets the level
        apaByte(BLUE);
        apaByte(GREEN);
        apaByte(RED);
    }
    for (int i = 0; i < 4; i++) apaByte(0x00); // end frame
}

void setup()
{
    pinMode(SLEEP_DRIVE, OUTPUT);
    digitalWrite(SLEEP_DRIVE, LOW);
    pinMode(EN_8V_PIN, OUTPUT);
    digitalWrite(EN_8V_PIN, LOW);

    Serial.begin(115200);

    pinMode(LED_CI, OUTPUT);
    digitalWrite(LED_CI, LOW);
    pinMode(LED_DI, OUTPUT);
    neo.begin();
    neo.fill(neo.Color(RED, GREEN, BLUE));
}

void loop()
{
    // Sent again and again, so the LEDs recover from a loose wire.
    apaShow();
    neo.show();
    Serial.println("LED test: P5 and P12 should be green");
    delay(500);
}
