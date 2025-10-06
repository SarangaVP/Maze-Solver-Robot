#include <Arduino.h>
#include "../include/config.h"

// Motor pins (from main.cpp)
const uint8_t L_RPWM = 5;   // left forward
const uint8_t L_LPWM = 6;   // left reverse
const uint8_t R_RPWM = 9;   // right forward
const uint8_t R_LPWM = 10;  // right reverse
const uint8_t L_EN = 7;     // left enable
const uint8_t R_EN = 8;     // right enable

// Line following parameters
const int BASE_SPEED = 100;        // Base speed for line following
const float KP = 25.0;             // Proportional gain
const float KD = 15.0;             // Derivative gain
const int MAX_SPEED = 180;         // Maximum motor speed
const int MIN_SPEED = 50;          // Minimum motor speed

// Variables for PID control
int lastError = 0;
int lastPosition = 0;

// Motor control functions
void motorInit() {
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  pinMode(L_EN, OUTPUT);   pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH);
  digitalWrite(R_EN, HIGH);
}

void driveLeftMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) {
    analogWrite(L_RPWM, pwm);
    analogWrite(L_LPWM, 0);
  } else {
    analogWrite(L_RPWM, 0);
    analogWrite(L_LPWM, -pwm);
  }
}

void driveRightMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) {
    analogWrite(R_RPWM, pwm);
    analogWrite(R_LPWM, 0);
  } else {
    analogWrite(R_RPWM, 0);
    analogWrite(R_LPWM, -pwm);
  }
}

void motorDrive(int leftPWM, int rightPWM) {
  driveLeftMotor(leftPWM);
  driveRightMotor(rightPWM);
}

void motorStop() {
  motorDrive(0, 0);
}

// IR sensor functions
void irSensorInit() {
  // Initialize IR LED enable pin
  pinMode(IR_LED_ENABLE_PIN, OUTPUT);
  digitalWrite(IR_LED_ENABLE_PIN, HIGH); // Turn on IR LEDs
  
  // Initialize IR sensor pins as inputs
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    pinMode(IR_SENSOR_PINS[i], INPUT);
  }
}

// Read all IR sensors and return as bit pattern
uint8_t readIRSensors() {
  uint8_t sensorData = 0;
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    if (digitalRead(IR_SENSOR_PINS[i]) == HIGH) {
      sensorData |= (1 << i);
    }
  }
  return sensorData;
}

// Calculate line position from sensor readings
// Returns position from -35 to +35 (left to right)
// Returns 1000 if no line detected
int calculateLinePosition(uint8_t sensorData) {
  int weightedSum = 0;
  int totalWeight = 0;
  
  // Weighted position calculation
  // Sensor positions: -35, -25, -15, -5, 5, 15, 25, 35
  int sensorPositions[8] = {-35, -25, -15, -5, 5, 15, 25, 35};
  
  for (int i = 0; i < 8; i++) {
    if (sensorData & (1 << i)) {
      weightedSum += sensorPositions[i];
      totalWeight++;
    }
  }
  
  if (totalWeight == 0) {
    return 1000; // No line detected
  }
  
  return weightedSum / totalWeight;
}

// PD controller for line following
void lineFollowPD() {
  uint8_t sensorData = readIRSensors();
  int position = calculateLinePosition(sensorData);
  
  // Debug output
  Serial.print("Sensors: ");
  for (int i = 7; i >= 0; i--) {
    Serial.print((sensorData & (1 << i)) ? "1" : "0");
  }
  Serial.print(" Position: ");
  Serial.print(position);
  
  int error, derivative, powerDifference;
  
  if (position == 1000) {
    // No line detected - use last known position
    error = (lastPosition > 0) ? 35 : -35;
  } else {
    error = position;
    lastPosition = position;
  }
  
  // PD control
  derivative = error - lastError;
  powerDifference = (KP * error) + (KD * derivative);
  lastError = error;
  
  // Calculate motor speeds
  int leftSpeed = BASE_SPEED + powerDifference;
  int rightSpeed = BASE_SPEED - powerDifference;
  
  // Constrain speeds
  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);
  
  // Debug output
  Serial.print(" Error: ");
  Serial.print(error);
  Serial.print(" L: ");
  Serial.print(leftSpeed);
  Serial.print(" R: ");
  Serial.println(rightSpeed);
  
  motorDrive(leftSpeed, rightSpeed);
}

// Check for intersections or special line patterns
bool checkIntersection() {
  uint8_t sensorData = readIRSensors();
  
  // Count active sensors
  int activeSensors = 0;
  for (int i = 0; i < 8; i++) {
    if (sensorData & (1 << i)) {
      activeSensors++;
    }
  }
  
  // Intersection detected if 5 or more sensors see the line
  return (activeSensors >= 5);
}

// Check if end of line is reached
bool checkEndOfLine() {
  uint8_t sensorData = readIRSensors();
  return (sensorData == 0); // No sensors detect line
}

void setup() {
  Serial.begin(9600);
  Serial.println("Line Following Test Starting...");
  
  motorInit();
  irSensorInit();
  
  // LED indicator
  pinMode(LED_BUILTIN, OUTPUT);
  
  // Startup blink sequence
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(200);
    digitalWrite(LED_BUILTIN, LOW);
    delay(200);
  }
  
  delay(2000); // Give time to position robot on line
  Serial.println("Starting line following...");
}

void loop() {
  // Check for special conditions
  if (checkIntersection()) {
    Serial.println("Intersection detected!");
    digitalWrite(LED_BUILTIN, HIGH);
    motorStop();
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    // Continue following for now
  } else if (checkEndOfLine()) {
    Serial.println("End of line detected!");
    motorStop();
    delay(1000);
    // Search for line or handle end condition
  }
  
  // Normal line following
  lineFollowPD();
  delay(20); // Control loop delay
}
