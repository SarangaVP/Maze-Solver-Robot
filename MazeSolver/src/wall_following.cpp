#include <Arduino.h>
#include "modes.h"
#include "config.h"

// ==================================================================================
// [NEW] ENCODER SETTINGS (Arduino Mega 2560)
// ==================================================================================
// Using pins 18, 19, 20, 21 allows for 4x hardware interrupts (High Precision)
const int LEFT_ENC_A = 18;
const int LEFT_ENC_B = 19;
const int RIGHT_ENC_A = 20;
const int RIGHT_ENC_B = 21;

// Volatile is required because these change inside Interrupts
volatile long leftCount = 0;
volatile long rightCount = 0;

// [IMPORTANT] CALIBRATION REQUIRED
// You must test these numbers!
// 1. Mark a line on floor.
// 2. Drive manually for 1 meter. Check Serial monitor for count. Divide by 100.
const float TICKS_PER_CM = 30.0f;  // EXAMPLE VALUE (Replace after testing)

// 1. Mark an angle.
// 2. Make robot spin 360 degrees. Divide count by 4 to get 90 degrees.
const long TICKS_FOR_90_DEG = 450; // EXAMPLE VALUE (Replace after testing)
// ==================================================================================


// Minimal IR support for bridge detection (wall mode)
static void wf_irInitOnce() {
  static bool inited = false; if (inited) return; inited = true;
  pinMode(IR_LED_ENABLE_PIN, OUTPUT);
  digitalWrite(IR_LED_ENABLE_PIN, HIGH);
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    pinMode(IR_SENSOR_PINS[i], INPUT);
  }
}

static uint8_t wf_readIRSensors() {
  uint8_t s = 0;
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    if (digitalRead(IR_SENSOR_PINS[i]) == LOW) s |= (1 << i);
  }
  return s;
}

// Ultrasonic pins
#define US_FRONT_TRIG_PIN   46
#define US_FRONT_ECHO_PIN   47
#define US_LEFT_TRIG_PIN    42
#define US_LEFT_ECHO_PIN    43
#define US_RIGHT_TRIG_PIN   44
#define US_RIGHT_ECHO_PIN   45

// PWM pins
const uint8_t L_RPWM = 5;   // left forward
const uint8_t L_LPWM = 6;   // left reverse
const uint8_t R_RPWM = 9;   // right forward
const uint8_t R_LPWM = 10;  // right reverse

// Shared enable control
const uint8_t L_EN = 7;     // both boards' L_EN lines
const uint8_t R_EN = 8;     // both boards' R_EN lines

// Tuning
const int   BASE_PWM         = 70;   // nominal forward speed
const int   BASE_PWM_MIN     = 55;   // min speed when slowing
const float KP_SIDE          = 7.0f; // gain when following single wall
const float KP_CENTER        = 6.0f; // gain when centering (dR - dL)
const int   MAX_STEER_PWM    = 50;   // steering clamp
const float TARGET_LEFT_CM   = 6.3f; // desired gap when left-only
const float TARGET_RIGHT_CM  = 6.3f; // desired gap when right-only
const float FRONT_STOP_CM    = 7.0f; // pivot if closer than this
const float FRONT_SLOW_CM    = 25.0f; // start slowing before stop
const float WALL_PRESENT_CM  = 15.0f; // consider a wall "present" if < this
const int   BACKUP_PWM       = -70;  // reverse speed

// [CHANGED] Delays are replaced by Encoder Logic, but we keep Nudge for non-critical moves
const uint16_t NUDGE_MS       = 100;
const int   PIVOT_PWM         = 80;   // Speed during spot turns

const float WALL_FOLLOW_CM   = 25.0f;

const bool HAND_RULE_RIGHT = false;
const bool HAND_RULE_LEFT = true;
const float OPEN_CHECK_CM = WALL_PRESENT_CM;

const uint16_t LOOP_DT_MS    = 30;

static unsigned long ignoreTurnUntil = 0;
const unsigned long TURN_IGNORE_MS = 300;

static unsigned long startTime = 0;
const unsigned long STARTUP_FORWARD_TIME = 900;
static bool startupComplete = false;

#define DEBUG 1 // Set to 1 to see encoder counts in Serial Monitor

// Motor helpers
void MotorInit() {
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  pinMode(L_EN, OUTPUT);   pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH);
  digitalWrite(R_EN, HIGH);
}

inline void DriveLeftMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { analogWrite(L_RPWM, pwm); analogWrite(L_LPWM, 0); }
  else         { analogWrite(L_RPWM, 0);   analogWrite(L_LPWM, -pwm); }
}

inline void DriveRightMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { analogWrite(R_RPWM, pwm); analogWrite(R_LPWM, 0); }
  else         { analogWrite(R_RPWM, 0);   analogWrite(R_LPWM, -pwm); }
}

inline void MotorDrive(int leftPWM, int rightPWM) {
  DriveLeftMotor(leftPWM);
  DriveRightMotor(rightPWM);
}

inline void MotorStop() { MotorDrive(0, 0); }

// ==================================================================================
// [NEW] INTERRUPT SERVICE ROUTINES
// These run automatically in background whenever wheels move
// ==================================================================================
void isr_LeftA() {
  if (digitalRead(LEFT_ENC_A) == digitalRead(LEFT_ENC_B)) leftCount++; else leftCount--;
}
void isr_LeftB() {
  if (digitalRead(LEFT_ENC_A) != digitalRead(LEFT_ENC_B)) leftCount++; else leftCount--;
}
void isr_RightA() {
  if (digitalRead(RIGHT_ENC_A) == digitalRead(RIGHT_ENC_B)) rightCount++; else rightCount--;
}
void isr_RightB() {
  if (digitalRead(RIGHT_ENC_A) != digitalRead(RIGHT_ENC_B)) rightCount++; else rightCount--;
}

// ==================================================================================
// [NEW] PRECISE MOVEMENT FUNCTIONS
// These functions replace "delay()" with "wait for count"
// ==================================================================================

// 1. Move Straight a specific distance (cm)
//    Blocks execution until done.
void moveStraightEnc(float cm, int pwm) {
  long targetTicks = abs(cm * TICKS_PER_CM);
  
  // Reset Encoders
  noInterrupts(); leftCount = 0; rightCount = 0; interrupts();

  MotorDrive(pwm, pwm);

  // Wait until distance reached
  // (We use average of both wheels)
  while( (abs(leftCount) + abs(rightCount)) / 2 < targetTicks ) {
    // Optional: Add basic straight-line correction here if needed
    delay(1); 
  }

  MotorStop();
}

// 2. Turn in Place (Spot Turn)
//    angle: 90, -90, 180, etc.
void turnSpotEnc(int angle) {
//   // Calculate how many ticks needed. 
//   // abs(angle) allows us to pass negative numbers (though we usually handle direction manually)
//   long targetTicks = (TICKS_FOR_90_DEG * abs(angle)) / 90;

//   // Reset Encoders
//   noInterrupts(); leftCount = 0; rightCount = 0; interrupts();

//   // Determine direction
//   if (angle > 0) {
//     // Right Turn: Left Fwd, Right Rev
//     MotorDrive(PIVOT_PWM, -PIVOT_PWM);
//   } else {
//     // Left Turn: Left Rev, Right Fwd
//     MotorDrive(-PIVOT_PWM, PIVOT_PWM);
//   }

//   // Wait until we have spun enough
//   // We check ONE wheel or AVERAGE of both. Here checking Left wheel magnitude.
//   while (abs(leftCount) < targetTicks) {
//     delay(1);
//   }

//   MotorStop();
//   delay(100); // Short pause to let robot settle
// }

// [NEW] SMOOTH ARC TURN
// angle: Positive = Right Turn, Negative = Left Turn
// outerSpeed: Fast wheel speed (e.g., 100)
// innerSpeed: Slow wheel speed (e.g., 20 or 0). 
//             If 0, it does a "Swing Turn" (pivot on one wheel).
//             If >0, it does a Wide Arc.
void turnArcEnc(int angle, int outerSpeed, int innerSpeed) {
  
  // DIFFERENT CALIBRATION: An arc turn requires the outer wheel to travel further 
  // than a pivot turn. Usually about 2x the distance.
  // YOU MUST TUNE THIS VALUE!
  const long ARC_TICKS_FOR_90 = 900; // Start with double your PIVOT ticks
  
  long targetTicks = (ARC_TICKS_FOR_90 * abs(angle)) / 90;

  // Reset Encoders
  noInterrupts(); leftCount = 0; rightCount = 0; interrupts();

  // Determine Direction
  if (angle > 0) {
    // --- RIGHT TURN ---
    // Left wheel is OUTER (Fast), Right wheel is INNER (Slow)
    MotorDrive(outerSpeed, innerSpeed);
    
    // Monitor the OUTER wheel (Left) because it moves the most
    while (abs(leftCount) < targetTicks) {
      delay(1);
    }
  } else {
    // --- LEFT TURN ---
    // Right wheel is OUTER (Fast), Left wheel is INNER (Slow)
    MotorDrive(innerSpeed, outerSpeed);
    
    // Monitor the OUTER wheel (Right)
    while (abs(rightCount) < targetTicks) {
      delay(1);
    }
  }

  MotorStop();
  delay(50); // Small settle time
}
// ==================================================================================


// Ultrasonic helpers
float usPulseCM(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 30000UL);
  if (dur == 0) return 400.0f;
  return dur / 58.2f;
}

float usReadCM(uint8_t trig, uint8_t echo) {
  return usPulseCM(trig, echo);
}

// Behavior 
enum FollowMode { MODE_CENTER, MODE_LEFT, MODE_RIGHT };

FollowMode decideMode(float dL, float dR) {
  bool leftPresent  = dL < WALL_PRESENT_CM;
  bool rightPresent = dR < WALL_PRESENT_CM;
  bool leftFollow   = dL < WALL_FOLLOW_CM;
  bool rightFollow  = dR < WALL_FOLLOW_CM;

  if (leftPresent && rightPresent) return MODE_CENTER;
  if (leftFollow)  return MODE_LEFT;
  if (rightFollow) return MODE_RIGHT;
  return MODE_CENTER;
}


void wall_following_step() {
  float dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  float dL = usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
  float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
  // Serial.println(String(dL) + "," + String(dF) + "," + String(dR));

  if (!startupComplete) {
    if (millis() - startTime < STARTUP_FORWARD_TIME) {
      if (dF > FRONT_STOP_CM) {
        MotorDrive(BASE_PWM, BASE_PWM);
        return;
      } else {
        startupComplete = true;
      }
    } else {
      startupComplete = true;
    }
  }

  // Bridge line detection
  {
    if (millis() - startTime > 3000) {
      static uint8_t hit = 0;
      uint8_t s = wf_readIRSensors();
      uint8_t totalwhite = 0;
      for (int i = 0; i < 8; i++) totalwhite += ((s >> i) & 0x01);
      bool mixed = (totalwhite >= 1 && totalwhite <= 8);
      const uint8_t REQUIRED = 3;
      if (mixed) { if (hit < REQUIRED) hit++; } else { hit = 0; }

      if (hit >= REQUIRED) {
        extern volatile bool g_requestLineMode;
        MotorStop();
        delay(2000);
        
        // [CHANGED] Use encoder to "jump" the line precisely (e.g., 15cm)
        moveStraightEnc(15.0, 80); 
        
        MotorStop();
        g_requestLineMode = true;
        hit = 0;
        return;
      }
    }
  }

  // Hand rule turning logic
  bool rightOpen = (dR >= OPEN_CHECK_CM);
  bool leftOpen = (dL >= OPEN_CHECK_CM);
  bool frontOpen = (dF >= OPEN_CHECK_CM);

  // // [CHANGED] Turning Logic now uses turnSpotEnc()
  // if (millis() >= ignoreTurnUntil && startupComplete) {
  //   if (HAND_RULE_LEFT) {
  //     if (leftOpen && frontOpen) {
  //       // [CHANGED] Precise sequence: Nudge -> Turn 90 -> Nudge
  //       moveStraightEnc(10.0, 60); // Nudge forward 10cm to center in junction
  //       turnSpotEnc(-90);          // Turn Left 90 (Negative)
  //       moveStraightEnc(5.0, 60);  // Clear the turn
  //       ignoreTurnUntil = millis() + TURN_IGNORE_MS;
  //       return;
  //     } else if (rightOpen && frontOpen && !leftOpen) {
  //       // [CHANGED] Precise Right Turn
  //       moveStraightEnc(10.0, 60); 
  //       turnSpotEnc(90);           // Turn Right 90 (Positive)
  //       moveStraightEnc(5.0, 60);
  //       ignoreTurnUntil = millis() + TURN_IGNORE_MS;
  //       return;
  //     }
      
  //   } else if (HAND_RULE_RIGHT) {
  //     if (rightOpen && frontOpen) {
  //       moveStraightEnc(10.0, 60);
  //       turnSpotEnc(90);
  //       moveStraightEnc(5.0, 60);
  //       ignoreTurnUntil = millis() + TURN_IGNORE_MS;
  //       return;
  //     } else if (leftOpen && frontOpen && !rightOpen) {
  //       moveStraightEnc(10.0, 60);
  //       turnSpotEnc(-90);
  //       moveStraightEnc(5.0, 60);
  //       ignoreTurnUntil = millis() + TURN_IGNORE_MS;
  //       return;
  //     }
  //   }
  // }

  // Check if we just turned: ignore temporarily
  if (millis() >= ignoreTurnUntil && startupComplete) {
    
    // --- LEFT HAND RULE ---
    if (HAND_RULE_LEFT) {
      if (leftOpen && frontOpen) {
        // [CHANGED] Smooth Left Turn
        moveStraightEnc(4.0, 60);       // Smaller Nudge (was 10.0)
        turnArcEnc(-90, 100, 30);       // Smooth Arc (Left is inner/slow)
        moveStraightEnc(5.0, 60);       // Move clear of corner
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      } else if (rightOpen && frontOpen && !leftOpen) {
        // [CHANGED] Smooth Right Turn
        moveStraightEnc(4.0, 60);       // Smaller Nudge
        turnArcEnc(90, 100, 30);        // Smooth Arc (Right is inner/slow)
        moveStraightEnc(5.0, 60);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      }
    
    // --- RIGHT HAND RULE ---
    } else if (HAND_RULE_RIGHT) {
      if (rightOpen && frontOpen) {
        // Smooth Right
        moveStraightEnc(4.0, 60);
        turnArcEnc(90, 100, 30);
        moveStraightEnc(5.0, 60);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      } else if (leftOpen && frontOpen && !rightOpen) {
        // Smooth Left
        moveStraightEnc(4.0, 60);
        turnArcEnc(-90, 100, 30);
        moveStraightEnc(5.0, 60);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      }
    }
  }
  // Front obstacle handling (Dead End)
  if (dF < FRONT_STOP_CM) {
    if (!rightOpen && !leftOpen) {
      // [CHANGED] Dead End handling
      MotorStop();
      delay(200);
      
      // Backup 5cm
      moveStraightEnc(5.0, -60); // Negative PWM for reverse
      
      // Spin 180 degrees
      turnSpotEnc(180);
      
      ignoreTurnUntil = millis() + TURN_IGNORE_MS;
      return;
    }

    // Pivot logic for corners
    bool pivotLeft;
    if (HAND_RULE_LEFT) pivotLeft = leftOpen || !rightOpen;
    else pivotLeft = !rightOpen && leftOpen;

    // [CHANGED] Corner turning
    if (pivotLeft) turnSpotEnc(-90);
    else turnSpotEnc(90);

    moveStraightEnc(5.0, 60);
    ignoreTurnUntil = millis() + TURN_IGNORE_MS;
    return;
  }

  // Wall Following Logic (Same as before - P controller)
  int base = BASE_PWM;
  if (dF < FRONT_SLOW_CM) {
    int reduce = (int)((FRONT_SLOW_CM - dF) * 3.0f);
    base = max(BASE_PWM_MIN, BASE_PWM - reduce);
  }

  static FollowMode lastMode = MODE_CENTER;
  FollowMode mode = decideMode(dL, dR);

  bool leftPresent  = dL < WALL_PRESENT_CM;
  bool rightPresent = dR < WALL_PRESENT_CM;
  bool leftFollow   = dL < WALL_FOLLOW_CM;
  bool rightFollow  = dR < WALL_FOLLOW_CM;

  if (!leftFollow && !rightFollow && lastMode != MODE_CENTER) {
    mode = lastMode;
  }
  lastMode = mode;

  int steer = 0;

  if (mode == MODE_CENTER && leftPresent && rightPresent) {
    float err = (dL - dR);
    steer = (int)(KP_CENTER * err);
  } else if (mode == MODE_LEFT && leftFollow) {
    float err = (dL - TARGET_LEFT_CM);
    steer = -(int)(KP_SIDE * err);
  } else if (mode == MODE_RIGHT && rightFollow) {
    float err = (TARGET_RIGHT_CM - dR);
    steer = (int)(KP_SIDE * err);
  } else {
    steer = 0;
  }

  steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
  int leftPWM  = base - steer;
  int rightPWM = base + steer;

  #if DEBUG
    // [NEW] Debug encoders
    static uint32_t t0 = 0;
    if (millis() - t0 > 500) {
      t0 = millis();
      Serial.print("L_CNT: "); Serial.print(leftCount);
      Serial.print(" R_CNT: "); Serial.println(rightCount);
    }
  #endif

  MotorDrive(leftPWM, rightPWM);
}

void wall_following_setup() {
  MotorInit();

  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN,  OUTPUT); pinMode(US_LEFT_ECHO_PIN,  INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);

  // [NEW] Setup Encoders
  pinMode(LEFT_ENC_A, INPUT_PULLUP);
  pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B, INPUT_PULLUP);

  // Attach Interrupts (Mega 2560 specific syntax)
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), isr_LeftA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B), isr_LeftB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), isr_RightA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B), isr_RightB, CHANGE);

  wf_irInitOnce();

  startTime = millis();
  startupComplete = false;

  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 2; i++) {
    digitalWrite(LED_BUILTIN, HIGH); delay(120);
    digitalWrite(LED_BUILTIN, LOW);  delay(120);
  }

  Serial.begin(9600);
}