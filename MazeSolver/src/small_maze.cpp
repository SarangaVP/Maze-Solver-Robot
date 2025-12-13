// src/small_maze.cpp - REFACTORED VERSION
#include <Arduino.h>
#include "../include/modes.h"
#include "../include/config.h"
#include "../include/maze_common.h"  // ← ADD THIS

// ==================== SMALL MAZE SPECIFIC CODE ====================
const float SM_OPEN_CHECK_CM = WALL_PRESENT_CM;
const bool SM_HAND_RULE_RIGHT = false;
const bool SM_HAND_RULE_LEFT = true;
const uint16_t SM_LOOP_DT_MS = 30;

static unsigned long sm_ignoreTurnUntil = 0;
const unsigned long SM_TURN_IGNORE_MS = 300;

static unsigned long sm_startTime = 0;
const unsigned long SM_STARTUP_FORWARD_TIME = 900;
static bool sm_startupComplete = false;

#define SM_DEBUG 0

// ==================== SMALL MAZE LOGIC ====================
void small_maze_step() {
  SensorReadings readings = getAveragedSensorReadings();  // ← Use common function
  float dF = readings.dF;
  float dL = readings.dL;
  float dR = readings.dR;

  // NEW: Initial startup phase - only go forward
  if (!sm_startupComplete) {
    if (millis() - sm_startTime < SM_STARTUP_FORWARD_TIME) {
      if (dF > FRONT_STOP_CM) {  // ← Use common constant
        MotorDrive(BASE_PWM, BASE_PWM);  // ← Use common function
        return;
      } else {
        sm_startupComplete = true;
      }
    } else {
      sm_startupComplete = true;
    }
  }

  // Bridge line detection
  {
    if (millis() - sm_startTime > 3000) {
      static uint8_t hit = 0;
      uint8_t s = readIRSensors();  // ← Use common function
      uint8_t totalwhite = 0;
      for (int i = 0; i < 8; i++) totalwhite += ((s >> i) & 0x01);
      bool mixed = (totalwhite >= 1 && totalwhite <= 8);
      const uint8_t REQUIRED = 3;
      if (mixed) { if (hit < REQUIRED) hit++; } else { hit = 0; }

      if (hit >= REQUIRED) {
        extern volatile bool g_requestLineMode;
        MotorStop();  // ← Use common function
        delay(2000);
        MotorDrive(80, 80);  // ← Use common function
        delay(1000);
        MotorStop();
        g_requestLineMode = true;
        hit = 0;
        return;
      }
    }
  }

  // Hand rule turning logic
  bool rightOpen = (dR >= SM_OPEN_CHECK_CM);
  bool leftOpen = (dL >= SM_OPEN_CHECK_CM);
  bool frontOpen = (dF >= SM_OPEN_CHECK_CM);

  if (millis() >= sm_ignoreTurnUntil && sm_startupComplete) {
    if (SM_HAND_RULE_LEFT) {
      if (leftOpen && frontOpen) {
        MotorDrive(60, 60);
        delay(800);
        Pivot90(true);  // ← Use common function
        MotorDrive(80, 80);
        delay(NUDGE_MS);  // ← Use common constant
        sm_ignoreTurnUntil = millis() + SM_TURN_IGNORE_MS;
        return;
      } else if (rightOpen && frontOpen && !leftOpen) {
        MotorDrive(60, 60);
        delay(800);
        Pivot90(false);  // ← Use common function
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        sm_ignoreTurnUntil = millis() + SM_TURN_IGNORE_MS;
        return;
      }
    } else if (SM_HAND_RULE_RIGHT) {
      if (rightOpen && frontOpen) {
        MotorDrive(60, 60);
        delay(800);
        Pivot90(false);
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        sm_ignoreTurnUntil = millis() + SM_TURN_IGNORE_MS;
        return;
      } else if (leftOpen && frontOpen && !rightOpen) {
        MotorDrive(60, 60);
        delay(800);
        Pivot90(true);
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        sm_ignoreTurnUntil = millis() + SM_TURN_IGNORE_MS;
        return;
      }
    }
  }

  // Front obstacle handling
  if (dF < FRONT_STOP_CM) {  // ← Use common constant
    if (!rightOpen && !leftOpen) {
      MotorDrive(BACKUP_PWM, BACKUP_PWM);  // ← Use common constant
      delay(220);
      MotorDrive(80, -80);
      delay(960);
      MotorDrive(80, 80);
      delay(40);
      return;
    }

    bool pivotLeft;
    if (SM_HAND_RULE_LEFT) {
      pivotLeft = leftOpen || !rightOpen;
    } else {
      pivotLeft = !rightOpen && leftOpen;
    }

    Pivot90(pivotLeft);  // ← Use common function
    MotorDrive(80, 80);
    delay(NUDGE_MS);
    sm_ignoreTurnUntil = millis() + SM_TURN_IGNORE_MS;
    return;
  }

  // Speed taper if approaching a front wall
  int base = BASE_PWM;  // ← Use common constant
  if (dF < FRONT_SLOW_CM) {  // ← Use common constant
    int reduce = (int)((FRONT_SLOW_CM - dF) * 3.0f);
    base = max(BASE_PWM_MIN, BASE_PWM - reduce);  // ← Use common constants
  }

  static FollowMode lastMode = FollowMode::MODE_CENTER;  // ← Use common enum
  FollowMode mode = decideMode(dL, dR);  // ← Use common function
  
  bool leftPresent = dL < WALL_PRESENT_CM;  // ← Use common constant
  bool rightPresent = dR < WALL_PRESENT_CM;
  bool leftFollow = dL < WALL_FOLLOW_CM;  // ← Use common constant
  bool rightFollow = dR < WALL_FOLLOW_CM;
  
  if (!leftFollow && !rightFollow && lastMode != FollowMode::MODE_CENTER) {
    mode = lastMode;
  }
  lastMode = mode;

  int steer = 0;
  bool shouldSteer = (millis() >= sm_ignoreTurnUntil);
  
  if (shouldSteer) {
    if (mode == FollowMode::MODE_CENTER && leftPresent && rightPresent) {
      float err = (dL - dR);
      steer = (int)(KP_CENTER * err);  // ← Use common constant
    } else if (mode == FollowMode::MODE_LEFT && leftFollow) {
      float err = (dL - TARGET_LEFT_CM);  // ← Use common constant
      steer = (int)(KP_SIDE * err);  // ← Use common constant
    } else if (mode == FollowMode::MODE_RIGHT && rightFollow) {
      float err = (dR - TARGET_RIGHT_CM);  // ← Use common constant
      steer = -(int)(KP_SIDE * err);  // ← Use common constant
    }
  } else {
    steer = 0;
  }

  steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);  // ← Use common constant
  int leftPWM = base - steer;
  int rightPWM = base + steer;

  #if SM_DEBUG
    static uint32_t t0 = 0;
    if (millis() - t0 > 150) {
      t0 = millis();
      Serial.print("dL="); Serial.print(dL, 1);
      Serial.print(" dF="); Serial.print(dF, 1);
      Serial.print(" dR="); Serial.print(dR, 1);
      Serial.print(" mode="); Serial.print((int)mode);
      Serial.print(" base="); Serial.print(base);
      Serial.print(" steer="); Serial.println(steer);
      delay(500);
    }
  #endif

  MotorDrive(leftPWM, rightPWM);  // ← Use common function
}

void small_maze_setup() {
  MotorInit();     // ← Use common function
  EncoderInit();   // ← Use common function
  UltrasonicInit(); // ← Use common function
  irInitOnce();    // ← Use common function
  
  Serial.println("Small Maze Mode: Initialized");

  sm_startTime = millis();
  sm_startupComplete = false;

  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 2; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(120);
    digitalWrite(LED_BUILTIN, LOW);
    delay(120);
  }

  #if SM_DEBUG
    Serial.begin(9600);
  #endif
}