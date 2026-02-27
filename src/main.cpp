#include <Arduino.h>

// This is a derivative of the HLR_v5 bot: https://oshwlab.com/bicicleta11/hyperline-robotics-hlr_v5

// ================ Pin Definitions ================
#define START_PIN 12   // Start sig pin (12)
#define AIN1 6         // Left motor pin 1 
#define AIN2 7         // Left motor pin 2 
#define BIN1 10         // Right motor pin 1 
#define BIN2 11         // Right motor pin 2 
#define LED 13         // LED pin (13)
#define S0 2         // Mux pin S0
#define S1 3          // Mux pin S1
#define S2 4          // Mux pin S2
#define S3 5          // Mux pin S3
#define SENSOR_OUT 1  // Sensor output
#define RESET_PIN 9    // Reset pin

// ================ PWM Configuration ================
#define PWM_FREQ 5000   // PWM Frequency in Hz (e.g., 5000 or 20000)
#define PWM_RES 8       // 8-bit resolution (0-255)
#define CH_AIN1 0       // LEDC Channel for AIN1
#define CH_AIN2 1       // LEDC Channel for AIN2
#define CH_BIN1 2       // LEDC Channel for BIN1
#define CH_BIN2 3       // LEDC Channel for BIN2

// ================ Coefficients ================
float KP = 0.04;  // 0.04
float KI = 0;
float KD = 0.64;  // 0.64
int lastError = 0;
int integral = 0;

// ================ Speed Variables ================
int baseSpeed = 120;  // 250 // 140
int turnSpeed = 160;
int maxSpeed = 255;
int startTime = 0;

// ================ Sensor Variables ================
#define NUM_SENSORS 16
int sensorValues[NUM_SENSORS];
int lastPosition = 7500;

// MUX control pins
int controlPin[] = { S0, S1, S2, S3 };

// MUX channel mapping
int muxChannel[16][4] = {
  { 0, 0, 0, 0 },
  { 1, 0, 0, 0 },
  { 0, 1, 0, 0 },
  { 1, 1, 0, 0 },
  { 0, 0, 1, 0 },
  { 1, 0, 1, 0 },
  { 0, 1, 1, 0 },
  { 1, 1, 1, 0 },
  { 0, 0, 0, 1 },
  { 1, 0, 0, 1 },
  { 0, 1, 0, 1 },
  { 1, 1, 0, 1 },
  { 0, 0, 1, 1 },
  { 1, 0, 1, 1 },
  { 0, 1, 1, 1 },
  { 1, 1, 1, 1 }
};

int errorHistory[6] = { 7500, 7500, 7500, 7500, 7500, 7500 };  // Store the last 6 errors
int errorIndex = 0;                                            // Index for circular buffer

// ================ Other Variables ================
bool debug = false;
bool debugSensors = true;


// ================ Motor Control Functions ================
void setMotorA(int speed) {
  if (speed > 0) {
    ledcWrite(CH_AIN1, speed);
    ledcWrite(CH_AIN2, 0);
  } else {
    ledcWrite(CH_AIN1, 0);
    ledcWrite(CH_AIN2, abs(speed));
  }
}

void setMotorB(int speed) {
  if (speed > 0) {
    ledcWrite(CH_BIN1, speed);
    ledcWrite(CH_BIN2, 0);
  } else {
    ledcWrite(CH_BIN1, 0);
    ledcWrite(CH_BIN2, abs(speed));
  }
}

void stopAll() {
  setMotorA(0);
  setMotorB(0);
}

// ================ Sensor Function ================
void selectMuxChannel(byte channel) {
  for (int i = 0; i < 4; i++) {
    digitalWrite(controlPin[i], muxChannel[channel][i]);
  }
}

// ================ Sensor Function ================
int readSensors() {
  int position = 0;
  long weightedSum = 0;
  int total = 0;
  int sensorsOnLine = 0;

  for (int i = 0; i < NUM_SENSORS; i++) {
    selectMuxChannel(i);
    int value = analogRead(SENSOR_OUT);

    if (i == 1) {
      value = 0;
    }

    if (value < 700) value = 0;
    else sensorsOnLine = sensorsOnLine + 1;


    int pos = (i * 15000) / (NUM_SENSORS - 1);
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

  if (debugSensors) {
    Serial.print("Position: ");
    Serial.println(position);
    for (int i = 0; i < NUM_SENSORS; i++) {
      Serial.print(sensorValues[i]);
      Serial.print(" ");
    }
    Serial.println();
  }
  return position;
}

int calculateIntegral(int newError) {
  errorHistory[errorIndex] = newError;
  errorIndex = (errorIndex + 1) % 6;

  int integral = 0;
  for (int i = 0; i < 6; i++) {
    integral += errorHistory[i];
  }
  return integral;
}


// ================ Initialization Function ================
void initMotors() {
  // Configure PWM channels
  ledcSetup(CH_AIN1, PWM_FREQ, PWM_RES);
  ledcSetup(CH_AIN2, PWM_FREQ, PWM_RES);
  ledcSetup(CH_BIN1, PWM_FREQ, PWM_RES);
  ledcSetup(CH_BIN2, PWM_FREQ, PWM_RES);

  // Attach pins to channels
  ledcAttachPin(AIN1, CH_AIN1);
  ledcAttachPin(AIN2, CH_AIN2);
  ledcAttachPin(BIN1, CH_BIN1);
  ledcAttachPin(BIN2, CH_BIN2);

  pinMode(START_PIN, INPUT_PULLUP);
  pinMode(LED, OUTPUT);
  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);
  pinMode(RESET_PIN, OUTPUT);

  stopAll();
}

// ================ Main Setup ================
void setup() {
  if (debug || debugSensors) {
    Serial.begin(115200);
  }

  digitalWrite(LED, HIGH);
  initMotors();
}

// ================ Main Loop ================
void loop() {
  //if (digitalRead(START_PIN) == HIGH) {

    int position = readSensors();
    int error = 7500 - position;

    // PID Calculations
    integral = calculateIntegral(error);
    int derivative = error - lastError;
    lastError = error;

    int speedDifference = (KP * error) + (KI * integral) + (KD * derivative);

    int leftSpeed = baseSpeed - speedDifference;
    int rightSpeed = baseSpeed + speedDifference;

    leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
    rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

    int linecoeficient = abs(7500 - position);
    float totalcoef = linecoeficient / 15000;
    int absolutecoef = 1 - totalcoef;

    if (position <= 1000) {
      while (position <= 1000) {
        setMotorA(-turnSpeed);
        setMotorB(turnSpeed);
        position = readSensors();
        if (digitalRead(START_PIN) == LOW) {
          stopAll();
        }
      }
    } else if (position >= 14000) {
      while (position >= 14000) {
        setMotorA(turnSpeed);
        setMotorB(-turnSpeed);
        position = readSensors();
        if (digitalRead(START_PIN) == LOW) {
          stopAll();
        }
      }
    } else {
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
