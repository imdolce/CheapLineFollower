//v2.7pt 10:37 7/3/26

#include <Arduino.h>
#include <FastLED.h>
#include <Preferences.h>


Preferences preferences;

// ================ Pin Definitions ================
// Be sure to adjust these to the specific GPIO pins available on your ESP32-S2 board
#define START_PIN 42    // Start sig pin (often the BOOT button on ESP32)
#define WS2812_PIN 16  // WS2812B Data Pin
#define NUM_LEDS 1     // Number of WS2812B LEDs

// MX1508 Motor Pins
#define MOT_A_IN1 11    // Left motor IN1
#define MOT_A_IN2 10    // Left motor IN2

#define MOT_B_IN1 7    // Right motor IN1
#define MOT_B_IN2 6  // Right motor IN2

// MUX Pins
#define S0 5           // Mux pin S0
#define S1 4           // Mux pin S1
#define S2 3          // Mux pin S2
#define S3 2          // Mux pin S3
#define SENSOR_OUT 1  // Sensor output (Must be an ADC-capable pin)

// ================ LEDC (PWM) Configuration ================
const int pwmFreq = 500;
const int pwmResolution = 8; // 8-bit resolution (0-255) to match your original speeds
const int chA1 = 0;
const int chA2 = 1;
const int chB1 = 2;
const int chB2 = 3;

// ================ Coefficients ================
float KP = 0.2;
float KI = 0;
float KD = 0.6;
int lastError = 0;
int integral = 0;
int straightTolerance = 50;

// ================ Speed Variables ================
int baseSpeed = 120;
int turnSpeed = 120;
int maxSpeed = 200;
int posturnOffset = 0;
int negturnOffset = 0;

// ================ Sensor Variables ================
#define NUM_SENSORS 16
const int ADC_MAX = 8191;
int sensorValues[NUM_SENSORS];
int lastPosition = 7500;
int sensorThreshold = 5600;
bool invertLine = false;
bool autoInvert = true;
bool activeInvertLine = false;
int autoInvertMaxLineSensors = 6;
int autoInvertSwitchFrames = 3;
int autoInvertPendingCount = 0;
bool autoInvertPendingValue = false;
int gapHoldMs = 80;
int gapTurnSpeed = 95;
unsigned long lastLineSeenMs = 0;
int lastLineError = 0;

// MUX control pins
int controlPin[] = { S0, S1, S2, S3 };

// MUX channel mapping
int muxChannel[16][4] = {
  { 0, 0, 0, 0 }, { 1, 0, 0, 0 }, { 0, 1, 0, 0 }, { 1, 1, 0, 0 },
  { 0, 0, 1, 0 }, { 1, 0, 1, 0 }, { 0, 1, 1, 0 }, { 1, 1, 1, 0 },
  { 0, 0, 0, 1 }, { 1, 0, 0, 1 }, { 0, 1, 0, 1 }, { 1, 1, 0, 1 },
  { 0, 0, 1, 1 }, { 1, 0, 1, 1 }, { 0, 1, 1, 1 }, { 1, 1, 1, 1 }
};

int errorHistory[6] = { 7500, 7500, 7500, 7500, 7500, 7500 };
int errorIndex = 0;

// ================ Status & State Variables ================
int rightLimit = 9000;
int leftLimit = 6000;
CRGB leds[NUM_LEDS];
bool debug = true;
bool debugSensors = true;
bool isRunning = false; // Tracks if the robot is currently following the line

// ================ Motor Control Functions (MX1508) ================
void setMotorA(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    ledcWrite(chA1, speed);
    ledcWrite(chA2, 0);
  } else if (speed < 0) {
    ledcWrite(chA1, 0);
    ledcWrite(chA2, abs(speed));
  } else {
    ledcWrite(chA1, 0);
    ledcWrite(chA2, 0);
  }
}

void setMotorB(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    ledcWrite(chB1, speed);
    ledcWrite(chB2, 0);
  } else if (speed < 0) {
    ledcWrite(chB1, 0);
    ledcWrite(chB2, abs(speed));
  } else {
    ledcWrite(chB1, 0);
    ledcWrite(chB2, 0);
  }
}

void stopAll() {
  setMotorA(0);
  setMotorB(0);
}

// ================ Sensor Functions ================
void selectMuxChannel(byte channel) {
  for (int i = 0; i < 4; i++) {
    digitalWrite(controlPin[i], muxChannel[channel][i]);
  }
}

int rawSensorValues[NUM_SENSORS];

void loadSettings() {
  // Open NVS namespace "pid_tuning" in read/write mode (false)
  preferences.begin("pid_tuning", false);

  // Load variables, using your original values as the default fallbacks
  KP = preferences.getFloat("kp", 0.2);
  KI = preferences.getFloat("ki", 0.0);
  KD = preferences.getFloat("kd", 0.6);
  
  baseSpeed = preferences.getInt("bs", 115);
  turnSpeed = preferences.getInt("ts", 115);
  maxSpeed = preferences.getInt("ms", 150);

  negturnOffset = preferences.getInt("ngo", 0);
  posturnOffset = preferences.getInt("pso", 0);
  straightTolerance = preferences.getInt("tol", 50);
  debugSensors = preferences.getBool("ds", true);
  leftLimit = preferences.getInt("ll", 6000);
  rightLimit = preferences.getInt("rl", 9000);
  sensorThreshold = preferences.getInt("thr", 5600);
  invertLine = preferences.getBool("inv", false);
  autoInvert = preferences.getBool("ainv", true);
  autoInvertMaxLineSensors = preferences.getInt("amls", 6);
  autoInvertSwitchFrames = preferences.getInt("aswf", 3);
  gapHoldMs = preferences.getInt("ghm", 80);
  gapTurnSpeed = preferences.getInt("gts", 95);
  sensorThreshold = constrain(sensorThreshold, 0, ADC_MAX);
  autoInvertMaxLineSensors = constrain(autoInvertMaxLineSensors, 1, NUM_SENSORS / 2);
  autoInvertSwitchFrames = constrain(autoInvertSwitchFrames, 1, 20);
  gapHoldMs = max(0, gapHoldMs);
  gapTurnSpeed = constrain(gapTurnSpeed, 0, 255);
  activeInvertLine = invertLine;
  autoInvertPendingCount = 0;



  Serial.println("Settings loaded from memory.");

  // It's good practice to close preferences after you're done.
  preferences.end();
}

void printSettings() {
  Serial.println("--- Current Settings ---");
  Serial.print("KP: "); Serial.print(KP, 4);
  Serial.print(" | KI: "); Serial.print(KI, 4);
  Serial.print(" | KD: "); Serial.println(KD, 4);
  Serial.print("BS: "); Serial.print(baseSpeed);
  Serial.print(" | TS: "); Serial.print(turnSpeed);
  Serial.print(" | MS: "); Serial.println(maxSpeed);
  Serial.print("Positive turn offset: "); Serial.print(posturnOffset);
  Serial.print(" | Negative turn offset: "); Serial.println(negturnOffset);
  Serial.print("Straight Tolerance: "); Serial.println(straightTolerance);
  Serial.print("Debug Sensors: "); Serial.println(debugSensors);
  Serial.print("Left Limit: "); Serial.print(leftLimit);
  Serial.print(" | Right Limit: "); Serial.println(rightLimit);
  Serial.print("Sensor Threshold: "); Serial.println(sensorThreshold);
  Serial.print("Invert Line: "); Serial.println(invertLine);
  Serial.print("Auto Invert: "); Serial.print(autoInvert);
  Serial.print(" | Active Invert: "); Serial.println(activeInvertLine);
  Serial.print("Auto Max Line Sensors: "); Serial.print(autoInvertMaxLineSensors);
  Serial.print(" | Auto Switch Frames: "); Serial.println(autoInvertSwitchFrames);
  Serial.print("Gap Hold (ms): "); Serial.print(gapHoldMs);
  Serial.print(" | Gap Turn Speed: "); Serial.println(gapTurnSpeed);
  Serial.println("------------------------");
}

void handleSerialCommands() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim(); // Remove whitespace/carriage returns
    if (input.length() == 0) return;

    if (input.equalsIgnoreCase("all")) {
      printSettings();
      return;
    }

    int spaceIdx = input.indexOf(' ');
    if (spaceIdx > 0) {
      String cmd = input.substring(0, spaceIdx);
      cmd.toLowerCase();
      String valStr = input.substring(spaceIdx + 1);

      // Open preferences before writing
      preferences.begin("pid_tuning", false);

      if (cmd == "kp") {
        KP = valStr.toFloat();
        preferences.putFloat("kp", KP);
        Serial.print("Saved KP: "); Serial.println(KP, 4);
      } else if (cmd == "ki") {
        KI = valStr.toFloat();
        preferences.putFloat("ki", KI);
        Serial.print("Saved KI: "); Serial.println(KI, 4);
      } else if (cmd == "kd") {
        KD = valStr.toFloat();
        preferences.putFloat("kd", KD);
        Serial.print("Saved KD: "); Serial.println(KD, 4);
      } else if (cmd == "bs") {
        baseSpeed = valStr.toInt();
        preferences.putInt("bs", baseSpeed);
        Serial.print("Saved Base Speed: "); Serial.println(baseSpeed);
      } else if (cmd == "ts") {
        turnSpeed = valStr.toInt();
        preferences.putInt("ts", turnSpeed);
        Serial.print("Saved Turn Speed: "); Serial.println(turnSpeed);
      } else if (cmd == "ms") {
        maxSpeed = valStr.toInt();
        preferences.putInt("ms", maxSpeed);
        Serial.print("Saved Max Speed: "); Serial.println(maxSpeed);
      } else if (cmd == "pso") {
        posturnOffset = valStr.toInt();
        preferences.putInt("pso", posturnOffset);
        Serial.print("Saved positive turn offset: "); Serial.println(posturnOffset);
      } else if (cmd == "ngo") {
        negturnOffset = valStr.toInt();
        preferences.putInt("ngo", negturnOffset);
        Serial.print("Saved negative turn offset: "); Serial.println(negturnOffset);
      } else if (cmd == "tol") {
        straightTolerance = valStr.toInt();
        preferences.putInt("tol", straightTolerance);
        Serial.print("Saved tolerance: "); Serial.println(straightTolerance);
      } else if (cmd == "ds") {
        debugSensors = (valStr.toInt() != 0);
        preferences.putBool("ds", debugSensors);
        Serial.print("Saved Debug Sensors: "); Serial.println(debugSensors);
      } else if (cmd == "ll") {
        leftLimit = valStr.toInt();
        preferences.putInt("ll", leftLimit);
        Serial.print("Saved Left Limit: "); Serial.println(leftLimit);
      } else if (cmd == "rl") {
        rightLimit = valStr.toInt();
        preferences.putInt("rl", rightLimit);
        Serial.print("Saved Right Limit: "); Serial.println(rightLimit);
      } else if (cmd == "thr") {
        sensorThreshold = constrain(valStr.toInt(), 0, ADC_MAX);
        preferences.putInt("thr", sensorThreshold);
        Serial.print("Saved Sensor Threshold: "); Serial.println(sensorThreshold);
      } else if (cmd == "inv") {
        invertLine = (valStr.toInt() != 0);
        preferences.putBool("inv", invertLine);
        activeInvertLine = invertLine;
        autoInvertPendingCount = 0;
        Serial.print("Saved Invert Line: "); Serial.println(invertLine);
      } else if (cmd == "ainv") {
        autoInvert = (valStr.toInt() != 0);
        preferences.putBool("ainv", autoInvert);
        if (!autoInvert) {
          activeInvertLine = invertLine;
        }
        autoInvertPendingCount = 0;
        Serial.print("Saved Auto Invert: "); Serial.println(autoInvert);
      } else if (cmd == "amls") {
        autoInvertMaxLineSensors = constrain(valStr.toInt(), 1, NUM_SENSORS / 2);
        preferences.putInt("amls", autoInvertMaxLineSensors);
        Serial.print("Saved Auto Max Line Sensors: "); Serial.println(autoInvertMaxLineSensors);
      } else if (cmd == "aswf") {
        autoInvertSwitchFrames = constrain(valStr.toInt(), 1, 20);
        preferences.putInt("aswf", autoInvertSwitchFrames);
        Serial.print("Saved Auto Switch Frames: "); Serial.println(autoInvertSwitchFrames);
      } else if (cmd == "ghm") {
        gapHoldMs = max(0, (int)valStr.toInt());
        preferences.putInt("ghm", gapHoldMs);
        Serial.print("Saved Gap Hold (ms): "); Serial.println(gapHoldMs);
      } else if (cmd == "gts") {
        gapTurnSpeed = constrain(valStr.toInt(), 0, 255);
        preferences.putInt("gts", gapTurnSpeed);
        Serial.print("Saved Gap Turn Speed: "); Serial.println(gapTurnSpeed);
      } else {
        Serial.println("Error: Unknown command.");
      }

      // Close preferences to commit changes to NVS
      preferences.end();
    } else {
      Serial.println("Error: Invalid format. Use 'cmd value' (e.g., 'kp 0.5').");
    }
  }
}

bool getAutoInvertCandidate(int highCount, bool &candidateInvert) {
  int lowCount = NUM_SENSORS - highCount;
  if (highCount == 0 || lowCount == 0) {
    return false;
  }

  int minorityCount = min(highCount, lowCount);
  int majorityCount = max(highCount, lowCount);
  if (minorityCount > autoInvertMaxLineSensors) {
    return false;
  }
  if ((majorityCount - minorityCount) < 2) {
    return false;
  }

  // If low readings are minority, the line is dark and we need inverted polarity.
  candidateInvert = (lowCount < highCount);
  return true;
}

int readSensors(bool &hasLine) {
  int position = 0;
  long weightedSum = 0;
  int total = 0;
  int sensorsOnLine = 0;
  int highCount = 0;

  for (int i = 0; i < NUM_SENSORS; i++) {
    selectMuxChannel(i);
    delayMicroseconds(10);
    int rawValue = analogRead(SENSOR_OUT); 
    rawSensorValues[i] = rawValue; // Store the pure unedited value for debugging
    if (rawValue >= sensorThreshold) {
      highCount++;
    }
  }

  if (autoInvert) {
    bool candidateInvert = activeInvertLine;
    if (getAutoInvertCandidate(highCount, candidateInvert)) {
      if (candidateInvert == activeInvertLine) {
        autoInvertPendingCount = 0;
      } else {
        if (candidateInvert != autoInvertPendingValue) {
          autoInvertPendingValue = candidateInvert;
          autoInvertPendingCount = 1;
        } else {
          autoInvertPendingCount++;
        }

        if (autoInvertPendingCount >= autoInvertSwitchFrames) {
          activeInvertLine = candidateInvert;
          autoInvertPendingCount = 0;
        }
      }
    } else {
      autoInvertPendingCount = 0;
    }
  } else {
    activeInvertLine = invertLine;
    autoInvertPendingCount = 0;
  }

  bool polarityInverted = autoInvert ? activeInvertLine : invertLine;
  for (int i = 0; i < NUM_SENSORS; i++) {
    int rawValue = rawSensorValues[i];
    int value = 0;
    bool lineDetected = polarityInverted ? (rawValue < sensorThreshold) : (rawValue >= sensorThreshold);
    if (lineDetected) {
      sensorsOnLine++;
      value = polarityInverted ? (ADC_MAX - rawValue) : rawValue;
    }

    // Invert the index so the physical left side is 0 and the right side is 15000
    int pos = ((NUM_SENSORS - 1 - i) * 15000) / (NUM_SENSORS - 1);
    weightedSum += (long)value * pos;
    total += value;
    sensorValues[i] = value;
  }

  if (total != 0) {
    position = weightedSum / total;
    lastPosition = position;
  } else {
    position = lastPosition;
  }
  hasLine = (sensorsOnLine > 0);
  if (hasLine) {
    lastLineSeenMs = millis();
  }

  // Improved Debug Output
  if (debugSensors) {
    Serial.print("Raw Sensors: ");
    for (int i = 0; i < NUM_SENSORS; i++) {
      Serial.print(rawSensorValues[i]);
      Serial.print("\t"); // Tab separator for clean columns
    }
    Serial.print(" | Calculated Pos: ");
    Serial.print(position);
    Serial.print(" | Sensors On Line: ");
    Serial.print(sensorsOnLine);
    Serial.print(" | HighCount: ");
    Serial.print(highCount);
    Serial.print(" | AutoInv: ");
    Serial.print(autoInvert);
    Serial.print(" | ActiveInvert: ");
    Serial.println(polarityInverted);
  }
  
  return position;
}

int readSensorsTimed(unsigned long &duration, bool &hasLine) {
  unsigned long startTime = micros();
  int position = readSensors(hasLine);
  duration = micros() - startTime;
  return position;
}

int calculateIntegral(int newError) {
  errorHistory[errorIndex] = newError;
  errorIndex = (errorIndex + 1) % 6;

  int currentIntegral = 0;
  for (int i = 0; i < 6; i++) {
    currentIntegral += errorHistory[i];
  }
  return currentIntegral;
}

// ================ Initialization Function ================
void initSystem() {
  // Setup LEDC (PWM) channels
  ledcSetup(chA1, pwmFreq, pwmResolution);
  ledcSetup(chA2, pwmFreq, pwmResolution);
  ledcSetup(chB1, pwmFreq, pwmResolution);
  ledcSetup(chB2, pwmFreq, pwmResolution);

  // Attach pins to LEDC channels
  ledcAttachPin(MOT_A_IN1, chA1);
  ledcAttachPin(MOT_A_IN2, chA2);
  ledcAttachPin(MOT_B_IN1, chB1);
  ledcAttachPin(MOT_B_IN2, chB2);

  pinMode(START_PIN, INPUT_PULLUP);

  
  for (int i = 0; i < 4; i++) {
    pinMode(controlPin[i], OUTPUT);
  }


  analogReadResolution(13);
  analogSetAttenuation(ADC_11db);

  // Setup WS2812B
  FastLED.addLeds<WS2812B, WS2812_PIN, GRB>(leds, NUM_LEDS);
  leds[0] = CRGB::Blue; // Set to Idle Color
  FastLED.show();

  stopAll();
  lastLineSeenMs = millis();
}

// ================ Main Setup ================
void setup() {
  Serial.begin(921600);
  initSystem();
  loadSettings();
}

// ================ Main Loop ================
void loop() {
  // Start/Stop Button Logic (Simple Debounce & Toggle)
  handleSerialCommands();
  if (digitalRead(START_PIN) == LOW) {
    delay(50); // Debounce
    if (digitalRead(START_PIN) == LOW) {
      isRunning = !isRunning;
      
      // Update Status LED
      if(isRunning) {
        leds[0] = CRGB::Green;
        lastLineSeenMs = millis();
      } else {
        leds[0] = CRGB::Blue;
        stopAll();
      }
      FastLED.show();
      
      // Wait for button release
      while(digitalRead(START_PIN) == LOW); 
    }
  }

  // Only run the PID and motors if active
  if (isRunning) {
    unsigned long sensorReadTime;
    bool hasLine = false;
    int position = readSensorsTimed(sensorReadTime, hasLine);
    unsigned long lineGapMs = millis() - lastLineSeenMs;
    int leftSpeed = 0;
    int rightSpeed = 0;
    bool recoveringGap = (!hasLine && lineGapMs > (unsigned long)gapHoldMs);

    if (recoveringGap) {
      int recoveryTurn = constrain(gapTurnSpeed, 0, maxSpeed);
      bool recoverLeft = (lastLineError >= 0);
      if (recoverLeft) {
        leftSpeed = -recoveryTurn - negturnOffset;
        rightSpeed = recoveryTurn + posturnOffset;
      } else {
        leftSpeed = recoveryTurn + posturnOffset;
        rightSpeed = -recoveryTurn - negturnOffset;
      }

      setMotorA(leftSpeed);
      setMotorB(rightSpeed);
    } else {
      int error = 7500 - position;
      if (abs(error) <= straightTolerance) {
        error = 0;
      }
      if (hasLine) {
        lastLineError = error;
      }

      // PID Calculations
      integral = calculateIntegral(error);
      int derivative = error - lastError;
      lastError = error;

      int speedDifference = (KP * error) + (KI * integral) + (KD * derivative);

      leftSpeed = baseSpeed - speedDifference;
      rightSpeed = baseSpeed + speedDifference;

      leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
      rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

      // Hard turn logic for sharp corners
      if (position <= leftLimit) {
        // Hard turn left - Override PID
        leftSpeed = -turnSpeed - negturnOffset;
        rightSpeed = turnSpeed + posturnOffset;
        setMotorA(leftSpeed);
        setMotorB(rightSpeed);
      } else if (position >= rightLimit) {
        // Hard turn right - Override PID
        leftSpeed = turnSpeed + posturnOffset;
        rightSpeed = -turnSpeed - negturnOffset;
        setMotorA(leftSpeed);
        setMotorB(rightSpeed);
      } else {
        // Normal PID forward
        setMotorA(leftSpeed);
        setMotorB(rightSpeed);
      }
    }

    if (debug) {
      Serial.print("Position: ");
      Serial.print(position);
      Serial.print(" | Has Line: ");
      Serial.print(hasLine);
      Serial.print(" | ActiveInvert: ");
      Serial.print(activeInvertLine);
      Serial.print(" | Gap (ms): ");
      Serial.print(lineGapMs);
      Serial.print(" | Gap Recover: ");
      Serial.print(recoveringGap);
      Serial.print(" | Left Speed: ");
      Serial.print(leftSpeed);
      Serial.print(" | Right Speed: ");
      Serial.print(rightSpeed);
      Serial.print(" | Sensor Time (us): ");
      Serial.println(sensorReadTime);
    }
  }
}
