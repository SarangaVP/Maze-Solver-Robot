#include <Arduino.h>
#include "../include/config.h"

// ================= MOTOR SETUP ================= //
const uint8_t L_RPWM = 5;   // left forward
const uint8_t L_LPWM = 6;   // left reverse
const uint8_t R_RPWM = 9;   // right forward
const uint8_t R_LPWM = 10;  // right reverse
const uint8_t L_EN   = 7;   // left enable
const uint8_t R_EN   = 8;   // right enable

// ================= LINE FOLLOWING PARAMS ================= //
const int BASE_SPEED = 70;
const float KP = 5.5;
const float KD = 4.0;
const int MAX_SPEED = 50;
const int MIN_SPEED = 15;

int lastError = 0;
int lastPosition = 0;

// ================= ENCODER VARIABLES ================= //
volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;

// Last states for software edge detection
bool lastLeftA = LOW;
bool lastRightA = LOW;

// Timing for non-blocking print
unsigned long lastEncoderPrintTime = 0;

// ================= MOTOR CONTROL ================= //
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

void motorStop() { motorDrive(0, 0); }

// ================= IR SENSOR SETUP ================= //
void irSensorInit() {
  pinMode(IR_LED_ENABLE_PIN, OUTPUT);
  digitalWrite(IR_LED_ENABLE_PIN, HIGH);
  for (int i = 0; i < IR_SENSOR_COUNT; i++) pinMode(IR_SENSOR_PINS[i], INPUT);
}

uint8_t readIRSensors() {
  uint8_t sensorData = 0;
  for (int i = 0; i < IR_SENSOR_COUNT; i++)
    if (digitalRead(IR_SENSOR_PINS[i]) == HIGH)
      sensorData |= (1 << i);
  return sensorData;
}

int calculateLinePosition(uint8_t sensorData) {
  int weightedSum = 0, totalWeight = 0;
  int sensorPositions[8] = {-35, -25, -15, -5, 5, 15, 25, 35};

  for (int i = 0; i < 8; i++) {
    if (sensorData & (1 << i)) {
      weightedSum += sensorPositions[i];
      totalWeight++;
    }
  }

  if (totalWeight == 0) return 1000;
  return weightedSum / totalWeight;
}

// ================= LINE FOLLOWING ================= //
void lineFollowPD() {
  uint8_t sensorData = readIRSensors();
  int position = calculateLinePosition(sensorData);
  int error, derivative;

  if (position == 1000)
    error = (lastPosition > 0) ? 35 : -35;
  else {
    error = position;
    lastPosition = position;
  }

  derivative = error - lastError;
  float rawPowerDiff = (KP * error) + (KD * derivative);

  static float smoothedPowerDiff = 0;
  smoothedPowerDiff = smoothedPowerDiff * 0.6 + rawPowerDiff * 0.4;

  lastError = error;

  int leftSpeed = BASE_SPEED + (int)smoothedPowerDiff;
  int rightSpeed = BASE_SPEED - (int)smoothedPowerDiff;

  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  motorDrive(leftSpeed, rightSpeed);
}

// ================= ENCODER SETUP ================= //
void encoderInit() {
  pinMode(LEFT_ENC_A_PIN, INPUT_PULLUP);
  pinMode(LEFT_ENC_B_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B_PIN, INPUT_PULLUP);

  lastLeftA = digitalRead(LEFT_ENC_A_PIN);
  lastRightA = digitalRead(RIGHT_ENC_A_PIN);
}

// Software-based encoder tracking (no interrupts)
void updateEncoders() {
  bool leftA = digitalRead(LEFT_ENC_A_PIN);
  bool leftB = digitalRead(LEFT_ENC_B_PIN);
  bool rightA = digitalRead(RIGHT_ENC_A_PIN);
  bool rightB = digitalRead(RIGHT_ENC_B_PIN);

  // LEFT ENCODER
  if (leftA != lastLeftA) {
    if (leftA == leftB) leftEncoderCount++;
    else leftEncoderCount--;
  }
  lastLeftA = leftA;

  // RIGHT ENCODER
  if (rightA != lastRightA) {
    if (rightA == rightB) rightEncoderCount++;
    else rightEncoderCount--;
  }
  lastRightA = rightA;
}

// ================= NON-BLOCKING PRINT ================= //
void printEncoderData() {
  unsigned long currentTime = millis();
  if (currentTime - lastEncoderPrintTime >= 200) {
    lastEncoderPrintTime = currentTime;
    Serial.print("Enc L: ");
    Serial.print(leftEncoderCount);
    Serial.print(" | R: ");
    Serial.println(rightEncoderCount);
  }
}

// ================= MAIN SETUP ================= //
void setup() {
  Serial.begin(115200);
  Serial.println("Line Following with Encoder Data Starting...");

  motorInit();
  irSensorInit();
  encoderInit();

  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(200);
    digitalWrite(LED_BUILTIN, LOW);
    delay(200);
  }

  delay(2000);
  Serial.println("Starting line following...");
}

// ================= MAIN LOOP ================= //
void loop() {
  updateEncoders();      // <-- Non-blocking encoder update
  lineFollowPD();        // <-- Your main control loop
  printEncoderData();    // <-- Non-blocking encoder print
  delay(10);             // Control loop timing
}
