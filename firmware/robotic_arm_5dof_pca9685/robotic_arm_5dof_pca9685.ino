/*
 * 5-DOF Arduino Robotic Arm (PCA9685 + Smooth Interpolation + EEPROM Playback + Serial API)
 * -----------------------------------------------------------------------------------------
 * - Base (CH0), Shoulder (CH1), Elbow (CH2), Wrist (CH3), Gripper (CH4)
 * - Per-joint software angle limits prevent mechanical collisions
 * - Non-blocking millis() smooth easing/interpolation (avoids servo snap & current spikes)
 * - Manual potentiometer mode + automated EEPROM waypoint playback (up to 24 poses)
 * - Serial command parser at 115200 baud: SET, HOME, SAVE, PLAY, STOP, CLEAR, STATUS
 *
 * Library required: Adafruit PWM Servo Driver Library
 */

#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_PWMServoDriver.h>

// Uncomment if using an Arduino Nano/Mega with a 5th pot wired to A6
// #define USE_FIFTH_POT

// ===================== HARDWARE & PIN CONFIG =====================
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const uint8_t NUM_JOINTS = 5;
const uint16_t SERVO_FREQ_HZ = 50;
const uint16_t SERVO_MIN_US  = 500;
const uint16_t SERVO_MAX_US  = 2500;

const uint8_t POT_PINS[4]    = { A0, A1, A2, A3 }; // Base, Shoulder, Elbow, Wrist
#ifdef USE_FIFTH_POT
const uint8_t PIN_POT_GRIP   = A6;
#endif

const uint8_t PIN_BTN_MODE   = 2;  // Toggle MANUAL <-> PLAYBACK
const uint8_t PIN_BTN_SAVE   = 3;  // Record current pose to EEPROM
const uint8_t PIN_BTN_GRIP   = 5;  // Toggle Gripper open/closed when no 5th pot
const uint8_t PIN_LED        = 13;

// ===================== SAFE JOINT LIMITS (DEGREES) =====================
// Adjust these after running calibration_first_boot.ino!
const int JOINT_MIN[NUM_JOINTS]  = {  10,  25,  20,  15,  35 };
const int JOINT_MAX[NUM_JOINTS]  = { 170, 155, 160, 165, 115 };
const int JOINT_HOME[NUM_JOINTS] = {  90,  90,  90,  90,  60 };
const int GRIP_OPEN_DEG          = 35;
const int GRIP_CLOSED_DEG        = 110;

// ===================== MOTION & TIMING =====================
const unsigned long MOTION_TICK_MS    = 20;   // 50 Hz servo update rate
const float MAX_STEP_DEG              = 1.8f; // Smooth speed limit (~90 deg/sec)
const unsigned long POT_READ_MS       = 40;
const unsigned long WAYPOINT_HOLD_MS  = 500;  // Pause after reaching each recorded pose
const unsigned long DEBOUNCE_MS       = 40;
const unsigned long LED_BLINK_MS      = 300;

// ===================== EEPROM STORAGE LAYOUT =====================
const uint16_t EEPROM_MAGIC_ADDR = 0;
const uint8_t  EEPROM_MAGIC_VAL  = 0xA5;
const uint16_t EEPROM_COUNT_ADDR = 1;
const uint16_t EEPROM_DATA_ADDR  = 2;
const uint8_t  MAX_WAYPOINTS     = 24;

struct Pose {
  uint8_t deg[NUM_JOINTS];
};

// ===================== GLOBAL STATE =====================
enum ArmMode : uint8_t {
  MODE_MANUAL,
  MODE_PLAYBACK
};

ArmMode mode = MODE_MANUAL;
bool serialOverride = false;
bool gripperClosed  = false;

float currentDeg[NUM_JOINTS];
int   targetDeg[NUM_JOINTS];

uint8_t waypointCount = 0;
uint8_t playbackIdx   = 0;
bool waitingHold      = false;
unsigned long holdStartMs = 0;

unsigned long lastMotionMs = 0;
unsigned long lastPotMs    = 0;
unsigned long lastLedMs    = 0;
bool ledState              = false;

// Button debounce state
struct Button {
  uint8_t pin;
  bool lastRaw;
  bool stable;
  unsigned long lastChangeMs;
};

Button btnMode = { PIN_BTN_MODE, HIGH, HIGH, 0 };
Button btnSave = { PIN_BTN_SAVE, HIGH, HIGH, 0 };
Button btnGrip = { PIN_BTN_GRIP, HIGH, HIGH, 0 };

// Serial input buffer
char cmdBuf[64];
uint8_t cmdLen = 0;

// ===================== PCA9685 HELPERS =====================
uint16_t degToTicks(float deg) {
  float clamped = constrain(deg, 0.0f, 180.0f);
  float us = SERVO_MIN_US + (clamped / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
  return (uint16_t)((us * 4096.0f) / 20000.0f);
}

void writeJointHardware(uint8_t ch, float deg) {
  pwm.setPWM(ch, 0, degToTicks(deg));
}

void setTargetPose(const int angles[NUM_JOINTS]) {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    targetDeg[i] = constrain(angles[i], JOINT_MIN[i], JOINT_MAX[i]);
  }
}

bool atTargetPose() {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (fabs(currentDeg[i] - (float)targetDeg[i]) > 0.6f) return false;
  }
  return true;
}

// ===================== EEPROM HELPERS =====================
void loadWaypointCount() {
  if (EEPROM.read(EEPROM_MAGIC_ADDR) == EEPROM_MAGIC_VAL) {
    uint8_t c = EEPROM.read(EEPROM_COUNT_ADDR);
    waypointCount = (c <= MAX_WAYPOINTS) ? c : 0;
  } else {
    EEPROM.write(EEPROM_MAGIC_ADDR, EEPROM_MAGIC_VAL);
    EEPROM.write(EEPROM_COUNT_ADDR, 0);
    waypointCount = 0;
  }
}

void saveCurrentWaypoint() {
  if (waypointCount >= MAX_WAYPOINTS) {
    Serial.println(F("ERR: EEPROM waypoint buffer full (max 24)."));
    return;
  }
  Pose p;
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    p.deg[i] = (uint8_t)constrain(targetDeg[i], JOINT_MIN[i], JOINT_MAX[i]);
  }
  int addr = EEPROM_DATA_ADDR + waypointCount * sizeof(Pose);
  EEPROM.put(addr, p);
  waypointCount++;
  EEPROM.write(EEPROM_COUNT_ADDR, waypointCount);
  Serial.print(F("OK: Saved waypoint #"));
  Serial.println(waypointCount);
}

Pose readWaypoint(uint8_t idx) {
  Pose p;
  int addr = EEPROM_DATA_ADDR + idx * sizeof(Pose);
  EEPROM.get(addr, p);
  return p;
}

void clearWaypoints() {
  waypointCount = 0;
  playbackIdx = 0;
  EEPROM.write(EEPROM_COUNT_ADDR, 0);
  Serial.println(F("OK: Cleared all waypoints."));
}

// ===================== BUTTON & STATUS HELPERS =====================
bool checkButtonPress(Button &b, unsigned long now) {
  bool raw = digitalRead(b.pin);
  if (raw != b.lastRaw) {
    b.lastRaw = raw;
    b.lastChangeMs = now;
  }
  if ((now - b.lastChangeMs) >= DEBOUNCE_MS && raw != b.stable) {
    b.stable = raw;
    if (b.stable == LOW) return true; // Pressed (INPUT_PULLUP)
  }
  return false;
}

void printStatus() {
  Serial.print(F("{\"mode\":\""));
  Serial.print(mode == MODE_PLAYBACK ? F("PLAYBACK") : F("MANUAL"));
  Serial.print(F("\",\"waypoints\":"));
  Serial.print(waypointCount);
  Serial.print(F(",\"angles\":["));
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    Serial.print((int)round(currentDeg[i]));
    if (i < NUM_JOINTS - 1) Serial.print(',');
  }
  Serial.println(F("]}"));
}

// ===================== SERIAL COMMAND PARSER =====================
void handleSerialCommand(char *line) {
  // Trim trailing whitespace/CR
  int len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == ' ' || line[len - 1] == '\t')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  if (strncasecmp(line, "SET ", 4) == 0) {
    int parsed[NUM_JOINTS];
    char *tok = strtok(line + 4, ", ");
    uint8_t idx = 0;
    while (tok != NULL && idx < NUM_JOINTS) {
      parsed[idx++] = atoi(tok);
      tok = strtok(NULL, ", ");
    }
    if (idx == NUM_JOINTS) {
      mode = MODE_MANUAL;
      serialOverride = true;
      setTargetPose(parsed);
      Serial.println(F("OK: SET accepted."));
    } else {
      Serial.println(F("ERR: Use 'SET b,s,e,w,g'"));
    }
  } else if (strcasecmp(line, "HOME") == 0) {
    mode = MODE_MANUAL;
    serialOverride = true;
    setTargetPose(JOINT_HOME);
    Serial.println(F("OK: Moving HOME."));
  } else if (strcasecmp(line, "SAVE") == 0) {
    saveCurrentWaypoint();
  } else if (strcasecmp(line, "PLAY") == 0) {
    if (waypointCount == 0) {
      Serial.println(F("ERR: No waypoints saved."));
    } else {
      mode = MODE_PLAYBACK;
      playbackIdx = 0;
      waitingHold = false;
      Pose p = readWaypoint(0);
      int arr[NUM_JOINTS];
      for (uint8_t i = 0; i < NUM_JOINTS; i++) arr[i] = p.deg[i];
      setTargetPose(arr);
      Serial.println(F("OK: PLAY started."));
    }
  } else if (strcasecmp(line, "STOP") == 0) {
    mode = MODE_MANUAL;
    serialOverride = false;
    Serial.println(F("OK: Stopped (MANUAL mode)."));
  } else if (strcasecmp(line, "CLEAR") == 0) {
    clearWaypoints();
  } else if (strcasecmp(line, "STATUS") == 0) {
    printStatus();
  } else {
    Serial.println(F("ERR: Unknown cmd. Use SET/HOME/SAVE/PLAY/STOP/CLEAR/STATUS"));
  }
}

void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      handleSerialCommand(cmdBuf);
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

// ===================== SETUP & LOOP =====================
void setup() {
  pinMode(PIN_BTN_MODE, INPUT_PULLUP);
  pinMode(PIN_BTN_SAVE, INPUT_PULLUP);
  pinMode(PIN_BTN_GRIP, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);

  Serial.begin(115200);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ_HZ);
  delay(20);

  loadWaypointCount();

  // Initialize safely to home pose (staggered to reduce startup surge)
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    currentDeg[i] = (float)JOINT_HOME[i];
    targetDeg[i]  = JOINT_HOME[i];
    writeJointHardware(i, currentDeg[i]);
    delay(250);
  }

  Serial.println(F("5-DOF Arm Ready. Commands: SET b,s,e,w,g | HOME | SAVE | PLAY | STOP | CLEAR | STATUS"));
  printStatus();
}

void loop() {
  unsigned long now = millis();
  pollSerial();

  // Mode toggle button
  if (checkButtonPress(btnMode, now)) {
    if (mode == MODE_MANUAL && waypointCount > 0) {
      mode = MODE_PLAYBACK;
      playbackIdx = 0;
      waitingHold = false;
      Pose p = readWaypoint(0);
      int arr[NUM_JOINTS];
      for (uint8_t i = 0; i < NUM_JOINTS; i++) arr[i] = p.deg[i];
      setTargetPose(arr);
      Serial.println(F("Mode -> PLAYBACK"));
    } else {
      mode = MODE_MANUAL;
      serialOverride = false;
      Serial.println(F("Mode -> MANUAL"));
    }
  }

  // Save waypoint button
  if (checkButtonPress(btnSave, now)) {
    saveCurrentWaypoint();
  }

  // Gripper toggle button (when no 5th pot is attached)
  if (checkButtonPress(btnGrip, now)) {
    gripperClosed = !gripperClosed;
    targetDeg[4] = gripperClosed ? GRIP_CLOSED_DEG : GRIP_OPEN_DEG;
    Serial.println(gripperClosed ? F("Gripper -> CLOSED") : F("Gripper -> OPEN"));
  }

  // Manual potentiometer reading
  if (mode == MODE_MANUAL && !serialOverride && (now - lastPotMs >= POT_READ_MS)) {
    lastPotMs = now;
    for (uint8_t i = 0; i < 4; i++) {
      int raw = analogRead(POT_PINS[i]);
      targetDeg[i] = map(raw, 0, 1023, JOINT_MIN[i], JOINT_MAX[i]);
    }
#ifdef USE_FIFTH_POT
    int rawGrip = analogRead(PIN_POT_GRIP);
    targetDeg[4] = map(rawGrip, 0, 1023, JOINT_MIN[4], JOINT_MAX[4]);
#endif
  }

  // Automated waypoint playback state logic
  if (mode == MODE_PLAYBACK && waypointCount > 0) {
    if (atTargetPose()) {
      if (!waitingHold) {
        waitingHold = true;
        holdStartMs = now;
      } else if (now - holdStartMs >= WAYPOINT_HOLD_MS) {
        waitingHold = false;
        playbackIdx = (playbackIdx + 1) % waypointCount;
        Pose p = readWaypoint(playbackIdx);
        int arr[NUM_JOINTS];
        for (uint8_t i = 0; i < NUM_JOINTS; i++) arr[i] = p.deg[i];
        setTargetPose(arr);
      }
    }
  }

  // Smooth non-blocking interpolation (50 Hz)
  if (now - lastMotionMs >= MOTION_TICK_MS) {
    lastMotionMs = now;
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      float diff = (float)targetDeg[i] - currentDeg[i];
      if (fabs(diff) <= MAX_STEP_DEG) {
        currentDeg[i] = (float)targetDeg[i];
      } else {
        currentDeg[i] += (diff > 0.0f) ? MAX_STEP_DEG : -MAX_STEP_DEG;
      }
      writeJointHardware(i, currentDeg[i]);
    }
  }

  // Status LED
  if (mode == MODE_MANUAL) {
    digitalWrite(PIN_LED, HIGH);
  } else if (now - lastLedMs >= LED_BLINK_MS) {
    lastLedMs = now;
    ledState = !ledState;
    digitalWrite(PIN_LED, ledState);
  }
}
