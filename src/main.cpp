//v2.1 12:27pm 3/3/26

#include <Arduino.h>
#include <FastLED.h>
#include <Preferences.h>

//v2.1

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
int sensorValues[NUM_SENSORS];
int lastPosition = 7500;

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
#define rightLimit 9000
#define leftLimit 6000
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

int readSensors() {
  int position = 0;
  long weightedSum = 0;
  int total = 0;
  int sensorsOnLine = 0;

  for (int i = 0; i < NUM_SENSORS; i++) {
    selectMuxChannel(i);
    delayMicroseconds(10);
    int rawValue = analogRead(SENSOR_OUT); 
    
    rawSensorValues[i] = rawValue; // Store the pure unedited value for debugging
    int value = rawValue;

    // 13-bit ADC threshold
    if (value < 5600) {
      value = 0;
    } else {
      sensorsOnLine = sensorsOnLine + 1;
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

  // Improved Debug Output
  if (debugSensors) {
    Serial.print("Raw Sensors: ");
    for (int i = 0; i < NUM_SENSORS; i++) {
      Serial.print(rawSensorValues[i]);
      Serial.print("\t"); // Tab separator for clean columns
    }
    Serial.print(" | Calculated Pos: ");
    Serial.println(position);
  }
  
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

  // Setup WS2812B
  FastLED.addLeds<WS2812B, WS2812_PIN, GRB>(leds, NUM_LEDS);
  leds[0] = CRGB::Blue; // Set to Idle Color
  FastLED.show();

  stopAll();
}

// ================ Main Setup ================
void setup() {
  if (debug || debugSensors) {
    Serial.begin(115200);
  }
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
    int position = readSensors();
    int error = 7500 - position;
    if (abs(error) <= straightTolerance) {
      error = 0;
    }

    // PID Calculations
    integral = calculateIntegral(error);
    int derivative = error - lastError;
    lastError = error;

    int speedDifference = (KP * error) + (KI * integral) + (KD * derivative);

    int leftSpeed = baseSpeed - speedDifference;
    int rightSpeed = baseSpeed + speedDifference;

    leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
    rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

    // Hard turn logic for sharp corners
    if (position <= leftLimit) {
      while (position <= leftLimit && isRunning) {
        setMotorA(-turnSpeed-negturnOffset);
        setMotorB(turnSpeed+posturnOffset);
        position = readSensors();
        
        // Safety check to exit loop if button is pressed
        if (digitalRead(START_PIN) == LOW) {
          isRunning = false;
          stopAll();
          leds[0] = CRGB::Blue;
          FastLED.show();
          while(digitalRead(START_PIN) == LOW); 
        }
      }
    } else if (position >= rightLimit) {
      while (position >= rightLimit && isRunning) {
        setMotorA(turnSpeed+posturnOffset);
        setMotorB(-turnSpeed-negturnOffset);
        position = readSensors();
        
        // Safety check to exit loop if button is pressed
        if (digitalRead(START_PIN) == LOW) {
          isRunning = false;
          stopAll();
          leds[0] = CRGB::Blue;
          FastLED.show();
          while(digitalRead(START_PIN) == LOW); 
        }
      }
    } else {
      // Normal PID forward
      setMotorA(leftSpeed);
      setMotorB(rightSpeed);
    }

    if (debug) {
      Serial.print("Position: ");
      Serial.print(position);
      Serial.print(" | Left Speed: ");
      Serial.print(leftSpeed);
      Serial.print(" | Right Speed: ");
      Serial.println(rightSpeed);
    }
  }
}
