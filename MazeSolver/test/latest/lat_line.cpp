// #include <Arduino.h>
// #include "../include/config.h"
// #include "../include/modes.h"


// // Motor pins (from main.cpp)
// const uint8_t L_RPWM = 5;   // left forward
// const uint8_t L_LPWM = 6;   // left reverse
// const uint8_t R_RPWM = 9;   // right forward
// const uint8_t R_LPWM = 10;  // right reverse
// const uint8_t L_EN = 7;     // left enable
// const uint8_t R_EN = 8;     // right enable

// // Line following parameters - ULTRA SMOOTH TUNING
// const int BASE_SPEED = 55;         // Slower for more control
// const float KP = 4.5;              // Adjusted for higher speed (was 3.0)
// const float KD = 3.0;              // Adjusted for higher speed (was 2.0)
// const int MAX_SPEED = 70;          // Lower max speed for smoother motion
// const int MIN_SPEED = 15;          // Lower minimum motor speed
// // Variables for PID control
// int lastError = 0;
// int lastPosition = 0;

// // Motor control functions
// void motorInit() {
//   pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
//   pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
//   pinMode(L_EN, OUTPUT);   pinMode(R_EN, OUTPUT);
//   digitalWrite(L_EN, HIGH);
//   digitalWrite(R_EN, HIGH);
// }

// void driveLeftMotor(int pwm) {
//   pwm = constrain(pwm, -255, 255);
//   if (pwm >= 0) {
//     analogWrite(L_RPWM, pwm);
//     analogWrite(L_LPWM, 0);
//   } else {
//     analogWrite(L_RPWM, 0);
//     analogWrite(L_LPWM, -pwm);
//   }
// }

// void driveRightMotor(int pwm) {
//   pwm = constrain(pwm, -255, 255);
//   if (pwm >= 0) {
//     analogWrite(R_RPWM, pwm);
//     analogWrite(R_LPWM, 0);
//   } else {
//     analogWrite(R_RPWM, 0);
//     analogWrite(R_LPWM, -pwm);
//   }
// }

// void motorDrive(int leftPWM, int rightPWM) {
//   driveLeftMotor(leftPWM);
//   driveRightMotor(rightPWM);
// }

// void motorStop() {
//   motorDrive(0, 0);
// }

// // IR sensor functions
// void irSensorInit() {
//   // Initialize IR LED enable pin
//   pinMode(IR_LED_ENABLE_PIN, OUTPUT);
//   digitalWrite(IR_LED_ENABLE_PIN, HIGH); // Turn on IR LEDs
  
//   // Initialize IR sensor pins as inputs
//   for (int i = 0; i < IR_SENSOR_COUNT; i++) {
//     pinMode(IR_SENSOR_PINS[i], INPUT);
//   }
// }

// // Read all IR sensors and return as bit pattern
// uint8_t readIRSensors() {
//   uint8_t sensorData = 0;
//   for (int i = 0; i < IR_SENSOR_COUNT; i++) {
//     if (digitalRead(IR_SENSOR_PINS[i]) == HIGH) {
//       sensorData |= (1 << i);
//     }
//   }
//   return sensorData;
// }

// // Calculate line position from sensor readings
// // Returns position from -35 to +35 (left to right)
// // Returns 1000 if no line detected
// int calculateLinePosition(uint8_t sensorData) {
//   int weightedSum = 0;
//   int totalWeight = 0;
  
//   // Weighted position calculation
//   // Sensor positions: -35, -25, -15, -5, 5, 15, 25, 35
//   int sensorPositions[8] = {-35, -25, -15, -5, 5, 15, 25, 35};
  
//   for (int i = 0; i < 8; i++) {
//     if (sensorData & (1 << i)) {
//       weightedSum += sensorPositions[i];
//       totalWeight++;
//     }
//   }
  
//   if (totalWeight == 0) {
//     return 1000; // No line detected
//   }
  
//   return weightedSum / totalWeight;
// }

// // PD controller for line following
// void line_following_step() {
//   uint8_t sensorData = readIRSensors();
//   int position = calculateLinePosition(sensorData);
  
//   // Debug output
//   // Serial.print("Sensors: ");
//   for (int i = 7; i >= 0; i--) {
//     // Serial.print((sensorData & (1 << i)) ? "1" : "0");
//   }
//   // Serial.print(" Position: ");
//   // Serial.print(position);
  
//   int error, derivative, powerDifference;
  
//   if (position == 1000) {
//     // No line detected - use last known position
//     error = (lastPosition > 0) ? 35 : -35;
//   } else {
//     error = position;
//     lastPosition = position;
//   }
  
//   // PD control with smoothing
//   derivative = error - lastError;
//   float rawPowerDiff = (KP * error) + (KD * derivative);
  
//   // Simple smoothing filter to reduce oscillation
//   static float smoothedPowerDiff = 0;
//   smoothedPowerDiff = smoothedPowerDiff * 0.6 + rawPowerDiff * 0.4;
  
//   lastError = error;
  
//   // Calculate motor speeds with smoothed output
//   int leftSpeed = BASE_SPEED + (int)smoothedPowerDiff;
//   int rightSpeed = BASE_SPEED - (int)smoothedPowerDiff;
  
//   // Constrain speeds
//   leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
//   rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);
  
//   // Debug output
//   // Serial.print(" Error: ");
//   // Serial.print(error);
//   // Serial.print(" L: ");
//   // Serial.print(leftSpeed);
//   // Serial.print(" R: ");
//   // Serial.println(rightSpeed);
  
//   motorDrive(leftSpeed, rightSpeed);

//   // Auto handoff back to wall mode when line is truly gone 
//   // static uint8_t lostCnt=0;
//   // if (sensorData == 0) {                      // no sensors see line
//   //   if (lostCnt < 10) lostCnt++;              // ~10 frames debounce
//   // } else {
//   //   lostCnt = 0;
//   // }

//   // if (lostCnt >= 10) {
//   //   extern volatile bool g_requestWallMode;
//   //   g_requestWallMode = true;                 // ask main to switch to WALL
//   //   lostCnt = 0;                              // reset for next time
//   // }
// }

// // Check for intersections or special line patterns
// bool checkIntersection() {
//   uint8_t sensorData = readIRSensors();
  
//   // Count active sensors
//   int activeSensors = 0;
//   for (int i = 0; i < 8; i++) {
//     if (sensorData & (1 << i)) {
//       activeSensors++;
//     }
//   }
  
//   // More conservative intersection detection - need 6+ sensors AND outer sensors active
//   bool outerSensorsActive = (sensorData & 0x81); // Check bits 0 and 7 (D1 and D8)
//   return (activeSensors >= 6 && outerSensorsActive);
// }

// // Check if end of line is reached
// bool checkEndOfLine() {
//   static int noLineCount = 0;
//   uint8_t sensorData = readIRSensors();
  
//   if (sensorData == 0) {
//     noLineCount++;
//     // Only consider end of line after 10 consecutive readings with no line
//     return (noLineCount >= 10);
//   } else {
//     noLineCount = 0;  // Reset counter if any sensor detects line
//     return false;
//   }
// }

// void line_following_setup() {
//   Serial.begin(115200);  // Faster serial for better debugging
//   // Serial.println("Line Following Test Starting...");
  
//   motorInit();
//   irSensorInit();
  
//   // LED indicator
//   pinMode(LED_BUILTIN, OUTPUT);
  
//   // Startup blink sequence
//   for (int i = 0; i < 3; i++) {
//     digitalWrite(LED_BUILTIN, HIGH);
//     delay(200);
//     digitalWrite(LED_BUILTIN, LOW);
//     delay(200);
//   }
  
//   delay(2000); // Give time to position robot on line
//   // Serial.println("Starting line following...");
// }

// /*void loop() {
  
   
//     lineFollowPD();
  
  
//   delay(10); // Faster control loop for smoother response (was 100)
// }*/



#include <Arduino.h>
#include "../include/config.h"
#include "../include/modes.h"


// Motor pins (from main.cpp)
const uint8_t L_RPWM = 5;   // left forward
const uint8_t L_LPWM = 6;   // left reverse
const uint8_t R_RPWM = 9;   // right forward
const uint8_t R_LPWM = 10;  // right reverse
const uint8_t L_EN = 7;     // left enable
const uint8_t R_EN = 8;     // right enable

// Line following parameters - ULTRA SMOOTH TUNING
const int BASE_SPEED = 55;         // Slower for more control
const float KP = 4.5;              // Adjusted for higher speed (was 3.0)
const float KD = 3.0;              // Adjusted for higher speed (was 2.0)
const int MAX_SPEED = 70;          // Lower max speed for smoother motion
const int MIN_SPEED = 15;          // Lower minimum motor speed
// Variables for PID control
int lastError = 0;
int lastPosition = 0;

// switching to wall following after line lost
static unsigned long StartTime = 0;
const unsigned long LOSS_DETECTION_DELAY = 20000;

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
void line_following_step() {
  uint8_t sensorData = readIRSensors();
  int position = calculateLinePosition(sensorData);
  
  // Debug output
  // Serial.print("Sensors: ");
  for (int i = 7; i >= 0; i--) {
    // Serial.print((sensorData & (1 << i)) ? "1" : "0");
  }
  // Serial.print(" Position: ");
  // Serial.print(position);
  
  int error, derivative, powerDifference;
  
  if (position == 1000) {
    // No line detected - use last known position
    error = (lastPosition > 0) ? 35 : -35;
  } else {
    error = position;
    lastPosition = position;
  }
  
  // PD control with smoothing
  derivative = error - lastError;
  float rawPowerDiff = (KP * error) + (KD * derivative);
  
  // Simple smoothing filter to reduce oscillation
  static float smoothedPowerDiff = 0;
  smoothedPowerDiff = smoothedPowerDiff * 0.6 + rawPowerDiff * 0.4;
  
  lastError = error;
  
  // Calculate motor speeds with smoothed output
  int leftSpeed = BASE_SPEED + (int)smoothedPowerDiff;
  int rightSpeed = BASE_SPEED - (int)smoothedPowerDiff;
  
  // Constrain speeds
  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);
  
  // Debug output
  // Serial.print(" Error: ");
  // Serial.print(error);
  // Serial.print(" L: ");
  // Serial.print(leftSpeed);
  // Serial.print(" R: ");
  // Serial.println(rightSpeed);
  
  motorDrive(leftSpeed, rightSpeed);

  //Auto handoff back to wall mode when line is truly gone 
  static uint8_t lostCnt=0;
  if (millis() - StartTime > LOSS_DETECTION_DELAY) {
    if (sensorData == 0) {                      // no sensors see line
      if (lostCnt < 10) lostCnt++;              // ~10 frames debounce
  } else {
    lostCnt = 0;
  }

  if (lostCnt >= 10) {
    extern volatile bool g_requestWallMode;
    g_requestWallMode = true;                 // ask main to switch to WALL
    lostCnt = 0;                              // reset for next time
    motorStop();}
}}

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
  
  // More conservative intersection detection - need 6+ sensors AND outer sensors active
  bool outerSensorsActive = (sensorData & 0x81); // Check bits 0 and 7 (D1 and D8)
  return (activeSensors >= 6 && outerSensorsActive);
}

// Check if end of line is reached
bool checkEndOfLine() {
  static int noLineCount = 0;
  uint8_t sensorData = readIRSensors();
  
  if (sensorData == 0) {
    noLineCount++;
    // Only consider end of line after 10 consecutive readings with no line
    return (noLineCount >= 10);
  } else {
    noLineCount = 0;  // Reset counter if any sensor detects line
    return false;
  }
}

void line_following_setup() {
  Serial.begin(115200);  // Faster serial for better debugging
  // Serial.println("Line Following Test Starting...");
  
  motorInit();
  irSensorInit();
  
  // LED indicator
  pinMode(LED_BUILTIN, OUTPUT);
  StartTime = millis();
  // Startup blink sequence
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(200);
    digitalWrite(LED_BUILTIN, LOW);
    delay(200);
  }
  
  delay(2000); // Give time to position robot on line
  // Serial.println("Starting line following...");
}

/*void loop() {
  
   
    lineFollowPD();
  
  
  delay(10); // Faster control loop for smoother response (was 100)
}*/