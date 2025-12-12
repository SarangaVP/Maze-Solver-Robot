#include <Arduino.h>
#include <EEPROM.h>  // [NEW] Required for Memory
#include "../include/modes.h"
#include "../include/config.h"

// ==================================================================================
// 1. MOTOR DRIVER SETTINGS (Fallback if not in config.h)
// ==================================================================================
#define PIN_L_RPWM 5
#define PIN_L_LPWM 6
#define PIN_L_EN   7
#define PIN_R_RPWM 9
#define PIN_R_LPWM 10
#define PIN_R_EN   8

// ==================================================================================
// 2. TUNING & SPEED SETTINGS (CHANGE THESE TO ADJUST SPEED)
// ==================================================================================
// [SPEED CONTROL]
// Reduce BASE_PWM to 60 or 50 if the robot is too fast.
// Minimum practical speed is usually around 45-50.
const int BASE_PWM = 70; 

// [TURN CALIBRATION]
// If robot turns TOO FAR (>90 deg) -> DECREASE this number (e.g. 850)
// If robot turns TOO SHORT (<90 deg) -> INCREASE this number (e.g. 950)
const long ARC_TICKS_FOR_90 = 900;    
const long PIVOT_TICKS_FOR_90 = 450; 

const float TICKS_PER_CM = 30.0f;     
const unsigned long MOVE_TIMEOUT_MS = 3000; 

// PID Gains (Steering Sensitivity)
const float KP_CENTER = 6.0f;
const float KP_SIDE = 7.0f;
const float WALL_THRESHOLD = 20.0f; // Dist > 20cm means "Open"

// ==================================================================================
// 3. GLOBAL VARIABLES
// ==================================================================================
volatile long leftCount = 0;
volatile long rightCount = 0;

// Maze Memory
char path[100];        
int pathLength = 0;    
int playbackIndex = 0; 
bool learningMode = true; 
bool isFinished = false;  

// Turn-ignore timer to avoid back-to-back turns
unsigned long ignoreTurnUntil = 0;
const unsigned long TURN_IGNORE_MS = 300;

// ==================================================================================
// 4. MOTOR & INTERRUPT FUNCTIONS
// ==================================================================================
void isr_LeftA() { if (digitalRead(LEFT_ENC_A_PIN) == digitalRead(LEFT_ENC_B_PIN)) leftCount++; else leftCount--; }
void isr_LeftB() { if (digitalRead(LEFT_ENC_A_PIN) != digitalRead(LEFT_ENC_B_PIN)) leftCount++; else leftCount--; }
void isr_RightA() { if (digitalRead(RIGHT_ENC_A_PIN) == digitalRead(RIGHT_ENC_B_PIN)) rightCount++; else rightCount--; }
void isr_RightB() { if (digitalRead(RIGHT_ENC_A_PIN) != digitalRead(RIGHT_ENC_B_PIN)) rightCount++; else rightCount--; }

void MotorInit() {
  pinMode(PIN_L_RPWM, OUTPUT); pinMode(PIN_L_LPWM, OUTPUT);
  pinMode(PIN_R_RPWM, OUTPUT); pinMode(PIN_R_LPWM, OUTPUT);
  pinMode(PIN_L_EN, OUTPUT);   pinMode(PIN_R_EN, OUTPUT);
  digitalWrite(PIN_L_EN, HIGH); digitalWrite(PIN_R_EN, HIGH);
}

void MotorDrive(int leftPWM, int rightPWM) {
  leftPWM = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);
  
  if (leftPWM >= 0) { analogWrite(PIN_L_RPWM, leftPWM); analogWrite(PIN_L_LPWM, 0); }
  else { analogWrite(PIN_L_RPWM, 0); analogWrite(PIN_L_LPWM, -leftPWM); }
  
  if (rightPWM >= 0) { analogWrite(PIN_R_RPWM, rightPWM); analogWrite(PIN_R_LPWM, 0); }
  else { analogWrite(PIN_R_RPWM, 0); analogWrite(PIN_R_LPWM, -rightPWM); }
}

void MotorStop() { MotorDrive(0,0); }

float usReadCM(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 25000UL);
  if (dur == 0) return 100.0f;
  return dur / 58.2f;
}

// Minimal IR support
static uint8_t wf_readIRSensors() {
  uint8_t s = 0;
  for (int i = 0; i < IR_SENSOR_COUNT; i++) if (digitalRead(IR_SENSOR_PINS[i]) == LOW) s |= (1 << i);
  return s;
}

// ==================================================================================
// 5. EEPROM MEMORY FUNCTIONS (Save & Load)
// ==================================================================================
void savePathToMemory() {
  // Address 0 stores how many turns we made
  EEPROM.write(0, pathLength);
  
  // Store the path letters ('L', 'R', 'S') starting at address 1
  for (int i = 0; i < pathLength; i++) {
    EEPROM.write(i + 1, path[i]);
  }
  Serial.println("Path Saved to EEPROM!");
}

void loadPathFromMemory() {
  pathLength = EEPROM.read(0); // Read the length
  
  Serial.print("Loading Path: ");
  for (int i = 0; i < pathLength; i++) {
    path[i] = (char)EEPROM.read(i + 1);
    Serial.print(path[i]);
  }
  Serial.println(" [DONE]");
}

// ==================================================================================
// 6. PRECISE MOVEMENT
// ==================================================================================
void moveStraightEnc(float cm, int pwm) {
  long targetTicks = abs(cm * TICKS_PER_CM);
  noInterrupts(); leftCount = 0; rightCount = 0; interrupts();
  unsigned long tStart = millis();
  MotorDrive(pwm, pwm);
  while( (abs(leftCount) + abs(rightCount)) / 2 < targetTicks ) {
    if (millis() - tStart > MOVE_TIMEOUT_MS) break;
    delay(1); 
  }
  MotorStop();
}

void turnArcEnc(int angle, int outerSpeed, int innerSpeed) {
  long targetTicks = (ARC_TICKS_FOR_90 * abs(angle)) / 90;
  noInterrupts(); leftCount = 0; rightCount = 0; interrupts();
  unsigned long tStart = millis();
  
  if (angle > 0) { // Right
    MotorDrive(outerSpeed, innerSpeed); 
    while (abs(leftCount) < targetTicks) { 
        if (millis() - tStart > MOVE_TIMEOUT_MS) break; 
        delay(1);
    }
  } else { // Left
    MotorDrive(innerSpeed, outerSpeed);
    while (abs(rightCount) < targetTicks) { 
        if (millis() - tStart > MOVE_TIMEOUT_MS) break; 
        delay(1);
    }
  }
  MotorStop(); delay(50);
  // avoid immediate consecutive turns
  ignoreTurnUntil = millis() + TURN_IGNORE_MS;
}

void turnSpotEnc(int angle) {
  long targetTicks = (PIVOT_TICKS_FOR_90 * abs(angle)) / 90;
  noInterrupts(); leftCount = 0; rightCount = 0; interrupts();
  unsigned long tStart = millis();
  if (angle > 0) MotorDrive(80, -80); else MotorDrive(-80, 80);
  while (abs(leftCount) < targetTicks) {
    if (millis() - tStart > MOVE_TIMEOUT_MS) break; 
    delay(1);
  }
  MotorStop(); delay(100);
  // avoid immediate consecutive turns
  ignoreTurnUntil = millis() + TURN_IGNORE_MS;
}

// ==================================================================================
// 7. MAZE LOGIC
// ==================================================================================
void simplifyPath() {
  if (pathLength < 3 || path[pathLength - 2] != 'B') return;
  char root = path[pathLength - 3];
  char turn = path[pathLength - 1];
  char newMove = '?';

  if (root == 'L' && turn == 'L') newMove = 'S';
  else if (root == 'L' && turn == 'S') newMove = 'R';
  else if (root == 'R' && turn == 'L') newMove = 'B';
  else if (root == 'S' && turn == 'L') newMove = 'R';
  else if (root == 'S' && turn == 'S') newMove = 'B';
  else if (root == 'L' && turn == 'R') newMove = 'B';

  if (newMove != '?') {
    path[pathLength - 3] = newMove;
    pathLength -= 2; 
  }
}

// ==================================================================================
// 8. SETUP LOOP
// ==================================================================================
void wall_following_setup() {
  MotorInit();
  configurePins(); // From config.h
  
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN), isr_LeftA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B_PIN), isr_LeftB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), isr_RightA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B_PIN), isr_RightB, CHANGE);
  
  Serial.begin(9600);
  delay(100); 

  // --- CHECK MODE SWITCHES ---
  if (SW_MAP_PRESSED()) {
    learningMode = true;
    Serial.println("Mode: MAPPING (Left Hand Rule)");
    // Reset path just in case
    pathLength = 0; 
  } 
  else if (SW_FAST_PRESSED()) {
    learningMode = false;
    Serial.println("Mode: FAST RUN (Loading Memory...)");
    loadPathFromMemory(); // [NEW] Load path from EEPROM
  } 
  else {
    learningMode = true; // Default
  }

  // Blink Ready
  pinMode(LED_BUILTIN, OUTPUT);
  for(int i=0; i<3; i++) { digitalWrite(LED_BUILTIN, HIGH); delay(100); digitalWrite(LED_BUILTIN, LOW); delay(100); }
}

//Test setup
void test_setup() {
  // 1. Initialize the motors and pins
   MotorInit();
   
   // 2. Attach the Encoder Interrupts (IMPORTANT: The turn won't work without this!)
   attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN), isr_LeftA, CHANGE);
   attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B_PIN), isr_LeftB, CHANGE);
   attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), isr_RightA, CHANGE);
   attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B_PIN), isr_RightB, CHANGE);

   Serial.begin(9600);
   Serial.println("Starting Turn Test in 2 seconds...");
   
   // 3. Wait 2 seconds so you have time to put the robot on the floor
   delay(2000);

   // 4. TEST THE TURN
   // (-90 is Left, 90 is Right)
   turnArcEnc(-90, 100, 30);
}


// ==================================================================================
// 9. MAIN LOOP
// ==================================================================================
void wall_following_step() {
  if (isFinished) { MotorStop(); return; } 

  // Read Sensors
  float dL = usReadCM(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
  float dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

  bool leftOpen = (dL > WALL_THRESHOLD);
  bool rightOpen = (dR > WALL_THRESHOLD);
  bool frontOpen = (dF > WALL_THRESHOLD);

  // INTERSECTION CHECK
  if (leftOpen || rightOpen || (!leftOpen && !rightOpen && !frontOpen)) {
    
    // 1. Stop and Center (Approach the intersection)
    MotorStop(); delay(100);
    moveStraightEnc(4.0, 60); // Nudge into the middle of the junction
    MotorStop();
    
    // 2. Re-read for precision
    dL = usReadCM(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
    dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
    dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
    leftOpen = (dL > WALL_THRESHOLD);
    rightOpen = (dR > WALL_THRESHOLD);
    frontOpen = (dF > WALL_THRESHOLD);

    // 3. CHECK FINISH LINE
    if (leftOpen && rightOpen && frontOpen) { 
      isFinished = true; 
      MotorStop();
      if (learningMode) {
        savePathToMemory(); 
      }
      digitalWrite(LED_BUILTIN, HIGH); delay(1000); digitalWrite(LED_BUILTIN, LOW);
      return; 
    }

    // 4. DECIDE DIRECTION
    char dir = 'X';
    if (learningMode) {
      if (leftOpen)       dir = 'L';
      else if (frontOpen) dir = 'S';
      else if (rightOpen) dir = 'R';
      else                dir = 'B';
      
      path[pathLength] = dir; pathLength++;
      if (dir == 'B') simplifyPath();
    } else {
      dir = path[playbackIndex]; playbackIndex++;
    }

    // 5. EXECUTE TURN
    if (dir == 'L') {
      turnArcEnc(-90, 100, 30); 
    } 
    else if (dir == 'R') {
      turnArcEnc(90, 100, 30);  
    } 
    else if (dir == 'B') {
      turnSpotEnc(180);         
    } 
    // Note: If dir == 'S', we do nothing here, because we handle the move below.

    // 6. [NEW] CLEAR THE INTERSECTION
    // Regardless of whether we turned L, R, B, or went S,
    // we MUST drive forward a bit to get into the new corridor.
    // This prevents sensors from reading the empty intersection corner.
    moveStraightEnc(8.0, 60); // Move 10cm forward/8cm
    
  } else {
    // WALL FOLLOWING (PID)
    // Now that we have cleared the intersection, this code takes over
    // and keeps us centered in the new corridor.
    float error = 0;
    if (dL < 20 && dR < 20) {
      error = dL - dR; 
      MotorDrive(BASE_PWM - (error * KP_CENTER), BASE_PWM + (error * KP_CENTER));
    } else if (dL < 20) {
      error = dL - 6.3; 
      MotorDrive(BASE_PWM - (error * KP_SIDE), BASE_PWM + (error * KP_SIDE));
    } else if (dR < 20) {
      error = 6.3 - dR; 
      MotorDrive(BASE_PWM + (error * KP_SIDE), BASE_PWM - (error * KP_SIDE)); 
    } else {
      MotorDrive(BASE_PWM, BASE_PWM);
    }
  }
}

// ==================================================================================
//  CALIBRATION TEST FUNCTION (Added to bottom of wall_following.cpp)
// ==================================================================================
void run_calibration_turn() {
  // 1. Init Motors & Pins (Uses the function already in this file)
  MotorInit();
  
  // 2. Attach Interrupts (Uses the ISRs already in this file)
  // Ensure the Pin constants match your config.h
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN), isr_LeftA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B_PIN), isr_LeftB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), isr_RightA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B_PIN), isr_RightB, CHANGE);

  Serial.println("--- CALIBRATION MODE ---");
  Serial.println("Turning in 2 seconds...");
  
  delay(2000); // Wait for you to put the robot down

  // 3. TEST THE TURN
  // If it undershoots/overshoots, adjust ARC_TICKS_FOR_90 at the top of this file.
  turnArcEnc(-90, 100, 30);
  
  // 4. Stop forever
  while(1) {
    MotorStop();
    delay(100);
  }
}