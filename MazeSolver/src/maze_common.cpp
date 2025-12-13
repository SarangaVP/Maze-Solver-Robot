// src/maze_common.cpp
#include "../include/maze_common.h"
#include <Arduino.h>

// ==================== PIN DEFINITIONS ====================
const uint8_t L_RPWM = 5;
const uint8_t L_LPWM = 6;
const uint8_t R_RPWM = 9;
const uint8_t R_LPWM = 10;
const uint8_t L_EN = 7;
const uint8_t R_EN = 8;

// ==================== TUNING CONSTANTS ====================
const int   BASE_PWM         = 70;
const int   BASE_PWM_MIN     = 55;
const float KP_SIDE          = 2.0f;
const float KP_CENTER        = 6.0f;
const int   MAX_STEER_PWM    = 50;
const float TARGET_LEFT_CM   = 6.3f;
const float TARGET_RIGHT_CM  = 6.3f;
const float FRONT_STOP_CM    = 7.0f;
const float FRONT_SLOW_CM    = 25.0f;
const float WALL_PRESENT_CM  = 15.0f;
const int   BACKUP_PWM       = -70;
const uint16_t BACKUP_MS     = 960;
const int   PIVOT_PWM        = 80;
const uint16_t NUDGE_MS      = 80;
const long ENCODER_COUNTS_PER_90_DEG_LEFT = 265;
const long ENCODER_COUNTS_PER_90_DEG_RIGHT = 245;
const float WALL_FOLLOW_CM   = 25.0f;

// ==================== ENCODER VARIABLES ====================
volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;

void isr_left_encoder() { 
  leftEncoderCount++; 
}

void isr_right_encoder() { 
  rightEncoderCount++; 
}

void EncoderInit() {
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN), isr_left_encoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), isr_right_encoder, CHANGE);
}

long getLeftEncoderCount() { 
  return leftEncoderCount; 
}

long getRightEncoderCount() { 
  return rightEncoderCount; 
}

void resetEncoders() {
  noInterrupts();
  leftEncoderCount = 0;
  rightEncoderCount = 0;
  interrupts();
}

// ==================== MOTOR CONTROL ====================
void MotorInit() {
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  pinMode(L_EN, OUTPUT); pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH);
  digitalWrite(R_EN, HIGH);
}

void DriveLeftMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { 
    analogWrite(L_RPWM, pwm); 
    analogWrite(L_LPWM, 0); 
  } else { 
    analogWrite(L_RPWM, 0); 
    analogWrite(L_LPWM, -pwm); 
  }
}

void DriveRightMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { 
    analogWrite(R_RPWM, pwm); 
    analogWrite(R_LPWM, 0); 
  } else { 
    analogWrite(R_RPWM, 0); 
    analogWrite(R_LPWM, -pwm); 
  }
}

void MotorDrive(int leftPWM, int rightPWM) {
  DriveLeftMotor(leftPWM);
  DriveRightMotor(rightPWM);
}

void MotorStop() { 
  MotorDrive(0, 0); 
}

// ==================== ULTRASONIC SENSORS ====================
void UltrasonicInit() {
  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN, OUTPUT); pinMode(US_LEFT_ECHO_PIN, INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);
}

float usReadCM(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW); 
  delayMicroseconds(2);
  digitalWrite(trig, HIGH); 
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  
  unsigned long dur = pulseIn(echo, HIGH, 30000UL);
  if (dur == 0) return 400.0f;
  return dur / 58.2f;
}

SensorReadings getAveragedSensorReadings() {
  const int NUM_SAMPLES = 3;
  float sumF = 0, sumL = 0, sumR = 0;
  
  for (int i = 0; i < NUM_SAMPLES; i++) {
    sumF += usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
    sumL += usReadCM(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
    sumR += usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
    
    if (i < NUM_SAMPLES - 1) delay(10);
  }
  
  return {sumF / NUM_SAMPLES, sumL / NUM_SAMPLES, sumR / NUM_SAMPLES};
}

// ==================== IR SENSORS ====================
static bool irInitialized = false;

void irInitOnce() {
  if (irInitialized) return;
  irInitialized = true;
  
  pinMode(IR_LED_ENABLE_PIN, OUTPUT);
  digitalWrite(IR_LED_ENABLE_PIN, HIGH);
  
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    pinMode(IR_SENSOR_PINS[i], INPUT);
  }
}

uint8_t readIRSensors() {
  uint8_t s = 0;
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    if (digitalRead(IR_SENSOR_PINS[i]) == LOW) {
      s |= (1 << i);
    }
  }
  return s;
}

bool isWhiteTile() {
  uint8_t s = readIRSensors();
  
  uint8_t whiteCount = 0;
  for (int i = 0; i < 8; i++) {
    whiteCount += ((s >> i) & 0x01);
  }
  
  const uint8_t WHITE_THRESHOLD = 3;
  return (whiteCount >= WHITE_THRESHOLD);
}

bool isBridgeLine() {
  uint8_t s = readIRSensors();
  
  uint8_t whiteCount = 0;
  for (int i = 0; i < 8; i++) {
    whiteCount += ((s >> i) & 0x01);
  }
  
  // Bridge detection: some sensors see white (mixed reading)
  bool mixed = (whiteCount >= 1 && whiteCount <= 7);
  return mixed;
}

// ==================== MOVEMENT PRIMITIVES ====================
void Pivot90(bool pivotLeft) {
  resetEncoders();
  
  int lPWM = pivotLeft ? -PIVOT_PWM : PIVOT_PWM;
  int rPWM = pivotLeft ? PIVOT_PWM : -PIVOT_PWM;
  MotorDrive(lPWM, rPWM);
  
  long targetCounts = pivotLeft ? ENCODER_COUNTS_PER_90_DEG_LEFT : ENCODER_COUNTS_PER_90_DEG_RIGHT;
  
  while (true) {
    long cL = labs(getLeftEncoderCount());
    long cR = labs(getRightEncoderCount());
    long avg = (cL + cR) >> 1;
    
    if (avg >= targetCounts) break;
    delayMicroseconds(700);
  }
  
  MotorStop();
  delay(200);
  resetEncoders();
}

void moveForwardOneCell(long encoderCountsPerCell) {
  resetEncoders();
  
  unsigned long lastSensorRead = 0;
  const unsigned long CORRECT_INTERVAL = 2;
  
  while (true) {
    long cL = labs(getLeftEncoderCount());
    long cR = labs(getRightEncoderCount());
    long avg = (cL + cR) >> 1;
    
    if (avg >= encoderCountsPerCell) break;
    
    int steer = 0;
    if (millis() - lastSensorRead >= CORRECT_INTERVAL) {
      lastSensorRead = millis();
      
      float dL = usReadCM(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
      float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
      
      bool leftWall = (dL < WALL_PRESENT_CM);
      bool rightWall = (dR < WALL_PRESENT_CM);
      
      if (leftWall && rightWall) {
        float err = (dL - dR);
        steer = (int)(KP_CENTER * err);
      } else if (leftWall) {
        float err = (dL - TARGET_LEFT_CM);
        steer = (int)(KP_SIDE * err);
      } else if (rightWall) {
        float err = (dR - TARGET_RIGHT_CM);
        steer = -(int)(KP_SIDE * err);
      }
      
      steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
    }
    
    int leftPWM = BASE_PWM - steer;
    int rightPWM = BASE_PWM + steer;
    MotorDrive(leftPWM, rightPWM);
    
    delayMicroseconds(700);
  }
  
  MotorStop();
  delay(100);
  resetEncoders();
}

// ==================== WALL FOLLOWING MODE ====================
// enum FollowMode { MODE_CENTER, MODE_LEFT, MODE_RIGHT };

// FollowMode decideMode(float dL, float dR) {
//   bool leftPresent = dL < WALL_PRESENT_CM;
//   bool rightPresent = dR < WALL_PRESENT_CM;
//   bool leftFollow = dL < WALL_FOLLOW_CM;
//   bool rightFollow = dR < WALL_FOLLOW_CM;
  
//   if (leftPresent && rightPresent) return MODE_CENTER;
//   if (leftFollow) return MODE_LEFT;
//   if (rightFollow) return MODE_RIGHT;
//   return MODE_CENTER;
// }
// ==================== WALL FOLLOWING MODE ====================
FollowMode decideMode(float dL, float dR) {
  bool leftPresent = dL < WALL_PRESENT_CM;
  bool rightPresent = dR < WALL_PRESENT_CM;
  bool leftFollow = dL < WALL_FOLLOW_CM;
  bool rightFollow = dR < WALL_FOLLOW_CM;
  
  if (leftPresent && rightPresent) return FollowMode::MODE_CENTER;
  if (leftFollow) return FollowMode::MODE_LEFT;
  if (rightFollow) return FollowMode::MODE_RIGHT;
  return FollowMode::MODE_CENTER;
}