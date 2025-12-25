#include <Arduino.h>

// Sensor pins
#define S1 1
#define S2 2
#define S3 3
#define S4 4
#define S5 5
#define S6 6
#define S7 7
#define S8 8

// Motor A pins
#define ENA 9
#define IN1 10
#define IN2 11

// Motor B pins
#define ENB 12
#define IN3 13
#define IN4 14

// Sensor read pins
const int sensorPins[] = {S1, S2, S3, S4, S5, S6, S7, S8};
const int numSensors = 8;

// Motor control pins
const int motorPins[] = {IN1, IN2, IN3, IN4, ENA, ENB};
const int numMotorPins = 6;

void setup() {
  // Batch init sensor pins
  for (int i = 0; i < numSensors; i++) {
    pinMode(sensorPins[i], INPUT);
  }

  // Batch init motor pins
  for (int i = 0; i < numMotorPins; i++) {
    pinMode(motorPins[i], OUTPUT);
  }

  // Set initial motor speed 
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void loop() {
}
