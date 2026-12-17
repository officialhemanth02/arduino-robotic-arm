/*
 * 5-DOF Robotic Arm — Safe First-Power-Up Calibration Sketch
 * ----------------------------------------------------------
 * Run this BEFORE bolting servo horns onto the arm frame!
 * 1. Detach all servo horns.
 * 2. Flash this sketch and power the PCA9685 external 5V-6V rail.
 * 3. Every servo moves cleanly to center (90 deg; gripper 60 deg).
 * 4. Attach horns in the neutral upright pose.
 * 5. Send "<channel> <angle>" over Serial (115200 baud) to find safe min/max limits.
 *    Example: "1 60" moves Shoulder (CH1) to 60 deg.
 *
 * Library required: Adafruit PWM Servo Driver Library
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const uint16_t SERVO_FREQ = 50;
const uint16_t SERVO_MIN_US = 500;
const uint16_t SERVO_MAX_US = 2500;
const uint8_t NUM_JOINTS = 5;

const int HOME_DEG[NUM_JOINTS] = { 90, 90, 90, 90, 60 };

uint16_t degToTicks(int deg) {
  deg = constrain(deg, 0, 180);
  uint16_t us = map(deg, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  // 50 Hz -> 20000 us period across 4096 PCA9685 ticks
  return (uint16_t)((unsigned long)us * 4096UL / 20000UL);
}

void writeJoint(uint8_t ch, int deg) {
  pwm.setPWM(ch, 0, degToTicks(deg));
  Serial.print(F("CH")); Serial.print(ch);
  Serial.print(F(" -> ")); Serial.print(deg); Serial.println(F(" deg"));
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ);
  delay(20);

  Serial.println(F("=== 5-DOF Robotic Arm Calibration ==="));
  Serial.println(F("Centering all 5 joints (attach horns with arm upright)..."));
  for (uint8_t ch = 0; ch < NUM_JOINTS; ch++) {
    writeJoint(ch, HOME_DEG[ch]);
    delay(350); // Stagger startup to avoid simultaneous current surge
  }
  Serial.println(F("Ready. Send: <ch 0-4> <angle 0-180> (e.g., '0 120')"));
}

void loop() {
  if (Serial.available()) {
    int ch = Serial.parseInt();
    int deg = Serial.parseInt();
    while (Serial.available() && Serial.read() != '\n') {}
    if (ch >= 0 && ch < NUM_JOINTS && deg >= 0 && deg <= 180) {
      writeJoint((uint8_t)ch, deg);
    } else {
      Serial.println(F("Invalid input. Use: <ch 0-4> <angle 0-180>"));
    }
  }
}
