#include <Arduino.h>
#include <motorDriver.h>

#define NEO_PIN 46
#define LED_CI 7
#define LED_DI 8

#define POT1_SLIDE_PIN 1
#define POT1_T_PIN 2
#define POT1_SERVO_PIN 4

#define POT2_SLIDE_PIN 14
#define POT2_T_PIN 17
#define POT2_SERVO_PIN 18

#define SW_1_PIN 5
#define SW_2_PIN 6

#define EN_8V_PIN 21
#define SLEEP_DRIVE 9
#define DRIVE_1A_PIN 10
#define DRIVE_1B_PIN 11
#define DRIVE_2A_PIN 13
#define DRIVE_2B_PIN 12

#define SDA_PIN 38
#define SCL_PIN 37

motorDriver motorA(DRIVE_1A_PIN,DRIVE_1B_PIN,SLEEP_DRIVE);
motorDriver motorB(DRIVE_2A_PIN,DRIVE_2B_PIN,SLEEP_DRIVE);

void setup() {
  Serial.begin(115200);

  motorA.init();
  motorB.init();
  // Drive setup

  pinMode(POT1_SLIDE_PIN, INPUT);
  pinMode(POT1_T_PIN, INPUT);
  pinMode(POT1_SERVO_PIN, INPUT);
  pinMode(EN_8V_PIN,OUTPUT);
  digitalWrite(EN_8V_PIN,1);


}

void loop() {
  static unsigned long last_time = 0;
  
  uint32_t touch = touchRead(POT1_T_PIN);
  uint16_t slide = analogRead(POT1_SLIDE_PIN);
  uint16_t servo = analogRead(POT1_SERVO_PIN);
  static bool side = 0;
  if(touch > 150000)
  {
    if(servo > 2000)
    {
      Serial.println("one side");
        motorA.move(50);
        delay(500);
        motorA.stop();
    }
    else
    {
        Serial.println("one side");
        motorA.move(-50);
        delay(500);
        motorA.stop();
    }
  }
  if(millis() - last_time > 100)
  {
    last_time = millis();
    

    // Serial.printf("Touch: %f, slide: %f, servo: %f\n",touch,slide,servo);
    Serial.print("Touch:");
    Serial.print(touch);
    
    Serial.print("  slide:");
    Serial.print(slide);
    Serial.print("  servo:");
    Serial.println(servo);

  }
}
