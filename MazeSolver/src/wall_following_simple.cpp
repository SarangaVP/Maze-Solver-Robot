#include <Arduino.h>
#include "../include/modes.h"
#include "../include/config.h"

// ==================== ENCODER INFRASTRUCTURE ====================
static volatile long sm_leftEncoderCount = 0;
static volatile long sm_rightEncoderCount = 0;

static void sm_isr_left_encoder() { sm_leftEncoderCount++; }
static void sm_isr_right_encoder() { sm_rightEncoderCount++; }

static void sm_EncoderInit() {
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN), sm_isr_left_encoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), sm_isr_right_encoder, CHANGE);
}

static void sm_resetEncoders() {
  noInterrupts();
  sm_leftEncoderCount = 0;
  sm_rightEncoderCount = 0;
  interrupts();
}

// ==================== WHITE TILE DETECTION ====================
static void sm_irInitOnce() {
  static bool inited = false; 
  if (inited) return; 
  inited = true;
  pinMode(IR_LED_ENABLE_PIN, OUTPUT);
  digitalWrite(IR_LED_ENABLE_PIN, HIGH);   
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    pinMode(IR_SENSOR_PINS[i], INPUT);
  }
}

static uint8_t sm_readIRSensors() {
  uint8_t s = 0;
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    if (digitalRead(IR_SENSOR_PINS[i]) == LOW) s |= (1 << i);
  }
  return s;
}

static bool sm_isWhiteTile() {
  uint8_t s = sm_readIRSensors();
  uint8_t whiteCount = 0;
  
  for (int i = 0; i < 8; i++) {
    if (((s >> i) & 0x01) == 0) {  // Bit 0 = white
      whiteCount++;
    }
  }
  
  const uint8_t WHITE_THRESHOLD = 6;
  bool isWhite = (whiteCount >= WHITE_THRESHOLD);
  
  if (isWhite) {
    Serial.println("*** WHITE TILE DETECTED! ***");
    Serial.print("White sensors: "); Serial.print(whiteCount); Serial.println("/8");
  }
  
  return isWhite;
}

// ==================== MOTOR CONTROL ====================
static const uint8_t SM_L_RPWM = 5, SM_L_LPWM = 6, SM_R_RPWM = 9, SM_R_LPWM = 10;
static const uint8_t SM_L_EN = 7, SM_R_EN = 8;

static const int   SM_BASE_PWM         = 70;
static const int   SM_PIVOT_PWM        = 80;
static const float SM_KP_SIDE          = 2.0f;
static const float SM_KP_CENTER        = 6.0f;
static const int   SM_MAX_STEER_PWM    = 50;
static const float SM_TARGET_SIDE_CM   = 6.3f;
static const float SM_WALL_PRESENT_CM  = 15.0f;
static const long  SM_ENCODER_COUNTS_PER_90_DEG_LEFT = 265;
static const long  SM_ENCODER_COUNTS_PER_90_DEG_RIGHT = 245;

static void sm_MotorInit() {
  pinMode(SM_L_RPWM, OUTPUT); pinMode(SM_L_LPWM, OUTPUT);
  pinMode(SM_R_RPWM, OUTPUT); pinMode(SM_R_LPWM, OUTPUT);
  pinMode(SM_L_EN, OUTPUT); pinMode(SM_R_EN, OUTPUT);
  digitalWrite(SM_L_EN, HIGH); digitalWrite(SM_R_EN, HIGH);
}

static void sm_DriveLeftMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { analogWrite(SM_L_RPWM, pwm); analogWrite(SM_L_LPWM, 0); }
  else { analogWrite(SM_L_RPWM, 0); analogWrite(SM_L_LPWM, -pwm); }
}

static void sm_DriveRightMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { analogWrite(SM_R_RPWM, pwm); analogWrite(SM_R_LPWM, 0); }
  else { analogWrite(SM_R_RPWM, 0); analogWrite(SM_R_LPWM, -pwm); }
}

static void sm_MotorDrive(int leftPWM, int rightPWM) {
  sm_DriveLeftMotor(leftPWM);
  sm_DriveRightMotor(rightPWM);
}

static void sm_MotorStop() { sm_MotorDrive(0, 0); }

// ==================== ULTRASONIC SENSORS ====================
#define SM_US_FRONT_TRIG_PIN 46
#define SM_US_FRONT_ECHO_PIN 47
#define SM_US_LEFT_TRIG_PIN 42
#define SM_US_LEFT_ECHO_PIN 43
#define SM_US_RIGHT_TRIG_PIN 44
#define SM_US_RIGHT_ECHO_PIN 45
#define SM_WALL_DETECT_CM 15.0f

static float sm_usReadCM(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 30000UL);
  if (dur == 0) return 400.0f;
  return dur / 58.2f;
}

struct SmallMazeSensors {
  float dF, dL, dR;
};

static SmallMazeSensors sm_getAveragedSensorReadings() {
  const int NUM_SAMPLES = 3;
  float sumF = 0, sumL = 0, sumR = 0;
  
  for (int i = 0; i < NUM_SAMPLES; i++) {
    sumF += sm_usReadCM(SM_US_FRONT_TRIG_PIN, SM_US_FRONT_ECHO_PIN);
    sumL += sm_usReadCM(SM_US_LEFT_TRIG_PIN, SM_US_LEFT_ECHO_PIN);
    sumR += sm_usReadCM(SM_US_RIGHT_TRIG_PIN, SM_US_RIGHT_ECHO_PIN);
    if (i < NUM_SAMPLES - 1) delay(10);
  }
  return {sumF / NUM_SAMPLES, sumL / NUM_SAMPLES, sumR / NUM_SAMPLES};
}

// ==================== MOVEMENT PRIMITIVES ====================
static void sm_Pivot90(bool pivotLeft) {
  sm_resetEncoders();
  int lPWM = pivotLeft ? -SM_PIVOT_PWM : SM_PIVOT_PWM;
  int rPWM = pivotLeft ? SM_PIVOT_PWM : -SM_PIVOT_PWM;
  sm_MotorDrive(lPWM, rPWM);
  
  long targetCounts = pivotLeft ? SM_ENCODER_COUNTS_PER_90_DEG_LEFT : SM_ENCODER_COUNTS_PER_90_DEG_RIGHT;
  
  while (true) {
    long cL = labs(sm_leftEncoderCount);
    long cR = labs(sm_rightEncoderCount);
    long avg = (cL + cR) >> 1;
    if (avg >= targetCounts) break;
    delayMicroseconds(700);
  }
  
  sm_MotorStop();
  delay(200);
  sm_resetEncoders();
}

static void sm_turnLeft() {
  Serial.println("ACTION: Turn LEFT");
  sm_Pivot90(true);
}

static void sm_turnRight() {
  Serial.println("ACTION: Turn RIGHT");
  sm_Pivot90(false);
}

static void sm_turnAround() {
  Serial.println("ACTION: U-TURN");
  sm_turnRight();
  delay(100);
  sm_turnRight();
}

// ==================== LEFT→FRONT→RIGHT PRIORITY NAVIGATION ====================
enum SmallMazeDirection { 
  SM_LEFT = 0, 
  SM_FRONT = 1, 
  SM_RIGHT = 2, 
  SM_BACK = 3 
};

static SmallMazeDirection sm_chooseNextDirection(SmallMazeSensors sensors) {
  bool leftOpen = (sensors.dL >= SM_WALL_DETECT_CM);
  bool frontOpen = (sensors.dF >= SM_WALL_DETECT_CM);
  bool rightOpen = (sensors.dR >= SM_WALL_DETECT_CM);
  
  Serial.println("\n=== DIRECTION CHOICE (L→F→R Priority) ===");
  Serial.print("LEFT: "); Serial.print(leftOpen ? "OPEN" : "BLOCKED");
  Serial.print(" ("); Serial.print(sensors.dL, 1); Serial.println("cm)");
  Serial.print("FRONT: "); Serial.print(frontOpen ? "OPEN" : "BLOCKED");
  Serial.print(" ("); Serial.print(sensors.dF, 1); Serial.println("cm)");
  Serial.print("RIGHT: "); Serial.print(rightOpen ? "OPEN" : "BLOCKED");
  Serial.print(" ("); Serial.print(sensors.dR, 1); Serial.println("cm)");
  
  
  if (leftOpen) {
    Serial.println("→ CHOOSING: LEFT");
    return SM_LEFT;
  }
  
  if (rightOpen) {
    Serial.println("→ CHOOSING: RIGHT");
    return SM_RIGHT;
  }

  if (frontOpen) {
    Serial.println("→ CHOOSING: FRONT");
    return SM_FRONT;
  }
  
  Serial.println("→ CHOOSING: BACK (U-turn)");
  return SM_BACK;
}

static void sm_executeDirection(SmallMazeDirection dir) {
  switch (dir) {
    case SM_LEFT:
      sm_turnLeft();
      break;
    case SM_FRONT:
      // No turn needed
      break;
    case SM_RIGHT:
      sm_turnRight();
      break;
    case SM_BACK:
      sm_turnAround();
      break;
  }
}

// ==================== CONTINUOUS FORWARD MOVEMENT WITH WALL FOLLOWING ====================
static void sm_moveForwardWithWallFollowing() {
  // Quick sensor read for steering
  float dL = sm_usReadCM(SM_US_LEFT_TRIG_PIN, SM_US_LEFT_ECHO_PIN);
  float dR = sm_usReadCM(SM_US_RIGHT_TRIG_PIN, SM_US_RIGHT_ECHO_PIN);
  
  bool leftWall = (dL < SM_WALL_PRESENT_CM);
  bool rightWall = (dR < SM_WALL_PRESENT_CM);
  
  int steer = 0;
  
  if (leftWall && rightWall) {
    // CENTERING MODE: Both walls present
    float err = (dL - dR);  // Positive = closer to right
    steer = (int)(SM_KP_CENTER * err);
    
  } else if (leftWall) {
    // LEFT WALL FOLLOWING
    float err = (dL - SM_TARGET_SIDE_CM);
    steer = (int)(SM_KP_SIDE * err);
    
  } else if (rightWall) {
    // RIGHT WALL FOLLOWING
    float err = (dR - SM_TARGET_SIDE_CM);
    steer = -(int)(SM_KP_SIDE * err);
  }
  // else: NO WALLS - go straight (steer = 0)
  
  steer = constrain(steer, -SM_MAX_STEER_PWM, SM_MAX_STEER_PWM);
  
  int leftPWM = SM_BASE_PWM - steer;
  int rightPWM = SM_BASE_PWM + steer;
  leftPWM = constrain(leftPWM, 30, 120);
  rightPWM = constrain(rightPWM, 30, 120);
  
  sm_MotorDrive(leftPWM, rightPWM);
}

// ==================== MAIN NAVIGATION LOOP ====================
static uint8_t sm_whiteDetectionCount = 0;
static const uint8_t SM_WHITE_REQUIRED = 5;
static unsigned long sm_lastWhiteCheck = 0;
static const unsigned long SM_WHITE_CHECK_INTERVAL = 100;

void small_maze_step() {
  // 1. CHECK FOR WHITE GOAL
  if (millis() - sm_lastWhiteCheck >= SM_WHITE_CHECK_INTERVAL) {
    sm_lastWhiteCheck = millis();
    
    if (sm_isWhiteTile()) {
      sm_whiteDetectionCount++;
      Serial.print("★ White detection: ");
      Serial.print(sm_whiteDetectionCount);
      Serial.print("/"); Serial.println(SM_WHITE_REQUIRED);
      
      if (sm_whiteDetectionCount >= SM_WHITE_REQUIRED) {
        Serial.println("\n╔════════════════════════════════════╗");
        Serial.println("║   ★★★ WHITE EXIT FOUND! ★★★       ║");
        Serial.println("║   SWITCHING TO LINE FOLLOWING...   ║");
        Serial.println("╚════════════════════════════════════╝\n");
        
        sm_MotorStop();
        delay(1000);
        
        // Move forward to enter white cell
        sm_MotorDrive(70, 70);
        delay(1000);
        sm_MotorStop();
        delay(500);
        
        // Request switch to line following
        extern volatile bool g_requestLineMode;
        g_requestLineMode = true;
        
        sm_whiteDetectionCount = 0;
        return;
      }
    } else {
      if (sm_whiteDetectionCount > 0) sm_whiteDetectionCount--;
    }
  }
  
  // 2. READ FRONT SENSOR
  float dF = sm_usReadCM(SM_US_FRONT_TRIG_PIN, SM_US_FRONT_ECHO_PIN);
  
  // 3. CHECK IF DECISION POINT (FRONT BLOCKED)
  if (dF < SM_WALL_DETECT_CM) {
    Serial.println("\n⚠ Front blocked - making turn decision");
    sm_MotorStop();
    delay(100);
    
    // Get all sensor readings for decision
    SmallMazeSensors sensors = sm_getAveragedSensorReadings();
    
    // Choose direction with LEFT→FRONT→RIGHT priority
    SmallMazeDirection nextDir = sm_chooseNextDirection(sensors);
    
    // Execute turn
    sm_executeDirection(nextDir);
    delay(200);
    
  } else {
    // 4. FRONT OPEN - CONTINUOUS FORWARD WITH WALL FOLLOWING
    sm_moveForwardWithWallFollowing();
    delay(10);  // Fast control loop
  }
}

void small_maze_setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) { ; }
  
  Serial.println("\n╔════════════════════════════════════╗");
  Serial.println("║   SMALL MAZE NAVIGATION            ║");
  Serial.println("║   LEFT → FRONT → RIGHT Priority    ║");
  Serial.println("║   NO MAPPING - Wall Following PID  ║");
  Serial.println("╚════════════════════════════════════╝\n");
  
  sm_MotorInit();
  sm_EncoderInit();
  sm_irInitOnce();
  
  pinMode(SM_US_FRONT_TRIG_PIN, OUTPUT); pinMode(SM_US_FRONT_ECHO_PIN, INPUT);
  pinMode(SM_US_LEFT_TRIG_PIN, OUTPUT); pinMode(SM_US_LEFT_ECHO_PIN, INPUT);
  pinMode(SM_US_RIGHT_TRIG_PIN, OUTPUT); pinMode(SM_US_RIGHT_ECHO_PIN, INPUT);
  
  pinMode(LED_BUILTIN, OUTPUT);
  
  // Startup countdown
  for (int i = 3; i > 0; i--) {
    Serial.print(i); Serial.println("...");
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(500);
  }
  
  Serial.println("GO!\n");
}