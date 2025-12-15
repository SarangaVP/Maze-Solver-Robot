#include <Arduino.h>
#include "../include/modes.h"
#include "../include/config.h"   

// --- ENCODER INFRASTRUCTURE (Required for encoder-based turning) ---
volatile long sm_leftEncoderCount = 0;
volatile long sm_rightEncoderCount = 0;

// ISRs (Interrupt Service Routines) to count encoder pulses on channel A
void sm_isr_left_encoder() {
  sm_leftEncoderCount++;
}

void sm_isr_right_encoder() {
  sm_rightEncoderCount++;
}

void sm_EncoderInit() {
  // Pins are configured in configurePins() from config.h, but we set up interrupts here
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN), sm_isr_left_encoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), sm_isr_right_encoder, CHANGE);
}

long sm_getLeftEncoderCount() {
  return sm_leftEncoderCount;
}

long sm_getRightEncoderCount() {
  return sm_rightEncoderCount;
}

void sm_resetEncoders() {
  noInterrupts();
  sm_leftEncoderCount = 0;
  sm_rightEncoderCount = 0;
  interrupts();
}
// ------------------------------------------------------------------

// Minimal IR support for bridge detection (wall mode)
static void sm_wf_irInitOnce() {
  static bool inited=false; if (inited) return; inited=true;
  pinMode(IR_LED_ENABLE_PIN, OUTPUT);
  digitalWrite(IR_LED_ENABLE_PIN, HIGH);   
  for (int i=0;i<IR_SENSOR_COUNT;i++) {
    pinMode(IR_SENSOR_PINS[i], INPUT);
  }
}

static uint8_t sm_wf_readIRSensors() {
  uint8_t s=0;
  for (int i=0;i<IR_SENSOR_COUNT;i++) {
    if (digitalRead(IR_SENSOR_PINS[i]) == LOW) s |= (1<<i);
  }
  return s;
}

// Ultrasonic pins (Redundant definition, but kept for completeness as per original code structure)
#define SM_US_FRONT_TRIG_PIN   46
#define SM_US_FRONT_ECHO_PIN   47
#define SM_US_LEFT_TRIG_PIN    42
#define SM_US_LEFT_ECHO_PIN    43
#define SM_US_RIGHT_TRIG_PIN   44
#define SM_US_RIGHT_ECHO_PIN   45

// PWM pins
const uint8_t SM_L_RPWM = 5;   // left forward
const uint8_t SM_L_LPWM = 6;   // left reverse
const uint8_t SM_R_RPWM = 9;   // right forward
const uint8_t SM_R_LPWM = 10;  // right reverse

// Shared enable control
const uint8_t SM_L_EN = 7;     // both boards' L_EN lines
const uint8_t SM_R_EN = 8;     // both boards' R_EN lines

// Tuning
const int   SM_BASE_PWM         = 60;   // nominal forward speed  //70
const int   SM_BASE_PWM_MIN     = 45;    // min speed when slowing //55
const float SM_KP_SIDE          = 0.75f;  // gain when following single wall (prev = 7.0)/2
const float SM_KP_CENTER        = 6.0f;  // gain when centering (dR - dL)
const int   SM_MAX_STEER_PWM    = 50;    // steering clamp
const float SM_TARGET_LEFT_CM   = 6.3f; // desired gap when left-only 6.3
const float SM_TARGET_RIGHT_CM  = 6.3f; // desired gap when right-onl
const float SM_FRONT_STOP_CM    = 7.0f; // pivot if closer than this  7.0
const float SM_FRONT_SLOW_CM    = 25.0f; // start slowing before stop
const float SM_WALL_PRESENT_CM  = 15.0f; // consider a wall "present" if < this
const int   SM_BACKUP_PWM        = -70;   // reverse speed
const uint16_t SM_BACKUP_MS      = 960;   // reverse time
const uint16_t SM_PIVOT_MS       = 480;   // spin time after backup (Original time-based value)
const uint16_t SM_NUDGE_MS       = 80;   // forward settle after pivot 100
const int   SM_PIVOT_PWM         = 80;    // pivot speed (±)

// --- NEW ENCODER CONSTANT ---
// *** REPLACE 300 WITH YOUR CALIBRATED VALUE ***
const long SM_ENCODER_COUNTS_PER_90_DEG_LEFT = 265;   // For left turns  270
const long SM_ENCODER_COUNTS_PER_90_DEG_RIGHT = 245;  // For right turns (adjust this value down) 250

const float SM_WALL_FOLLOW_CM   = 25.0f;

const bool SM_HAND_RULE_RIGHT = false; // Hand rule: set true for RIGHT-hand rule, false for LEFT-hand rule
const bool SM_HAND_RULE_LEFT = true;
const float SM_OPEN_CHECK_CM = SM_WALL_PRESENT_CM;

const uint16_t SM_LOOP_DT_MS    = 30;

static unsigned long sm_ignoreTurnUntil = 0;
const unsigned long SM_TURN_IGNORE_MS = 300;  // 300 ms after a turn


static unsigned long sm_startTime = 0;
const unsigned long SM_STARTUP_FORWARD_TIME = 900;  // Go forward for 2 seconds after startup
static bool sm_startupComplete = false;


// For debug printing (set to 1 to enable)
#define SM_DEBUG 0

// Motor helpers
void sm_MotorInit(){
  pinMode(SM_L_RPWM, OUTPUT); pinMode(SM_L_LPWM, OUTPUT);
  pinMode(SM_R_RPWM, OUTPUT); pinMode(SM_R_LPWM, OUTPUT);
  pinMode(SM_L_EN, OUTPUT);   pinMode(SM_R_EN, OUTPUT);
  digitalWrite(SM_L_EN, HIGH);  // enable drivers
  digitalWrite(SM_R_EN, HIGH);
}

inline void sm_DriveLeftMotor(int pwm){
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0){ analogWrite(SM_L_RPWM, pwm); analogWrite(SM_L_LPWM, 0); }
  else         { analogWrite(SM_L_RPWM, 0);   analogWrite(SM_L_LPWM, -pwm); }
}

inline void sm_DriveRightMotor(int pwm){
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0){ analogWrite(SM_R_RPWM, pwm); analogWrite(SM_R_LPWM, 0); }
  else         { analogWrite(SM_R_RPWM, 0);   analogWrite(SM_R_LPWM, -pwm); }
}

inline void sm_MotorDrive(int leftPWM, int rightPWM){
  sm_DriveLeftMotor(leftPWM);
  sm_DriveRightMotor(rightPWM);
}

inline void sm_MotorStop(){ sm_MotorDrive(0,0); }

// Ultrasonic helpers
float sm_usPulseCM(uint8_t trig, uint8_t echo){
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 15000UL);
  if (dur == 0) return 400.0f;
  return dur / 58.2f;
}

// Get ultrasonic readings
float sm_usReadCM(uint8_t trig, uint8_t echo){
  return sm_usPulseCM(trig, echo); 
}

// Behavior 
enum sm_FollowMode { SM_MODE_CENTER, SM_MODE_LEFT, SM_MODE_RIGHT };

sm_FollowMode sm_decideMode(float dL, float dR){
  bool leftPresent  = dL < SM_WALL_PRESENT_CM;   // 20.0cm
  bool rightPresent = dR < SM_WALL_PRESENT_CM;   // 20.0cm
  bool leftFollow   = dL < SM_WALL_FOLLOW_CM;    // 25.0cm - wider detection for following
  bool rightFollow  = dR < SM_WALL_FOLLOW_CM;    // 25.0cm - wider detection for following
  
  if (leftPresent && rightPresent) return SM_MODE_CENTER;  // Both walls close
  // if (leftFollow)  return SM_MODE_LEFT;   // Follow left wall (even if far)
  // if (rightFollow) return SM_MODE_RIGHT;  // Follow right wall (even if far)
  if (leftPresent && !rightPresent) return SM_MODE_LEFT;   // Follow left wall
  if (rightPresent && !leftPresent) return SM_MODE_RIGHT;  // Follow right wall999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999
  return SM_MODE_CENTER; // No walls - go straight
}


struct sm_SensorReadings {
  float dF, dL, dR;
};

sm_SensorReadings sm_getAveragedSensorReadings() {
  const int NUM_SAMPLES = 3;
  float sumF = 0, sumL = 0, sumR = 0;
  
  for (int i = 0; i < NUM_SAMPLES; i++) {
    sumF += sm_usReadCM(SM_US_FRONT_TRIG_PIN, SM_US_FRONT_ECHO_PIN);
    sumL += sm_usReadCM(SM_US_LEFT_TRIG_PIN,  SM_US_LEFT_ECHO_PIN);
    sumR += sm_usReadCM(SM_US_RIGHT_TRIG_PIN, SM_US_RIGHT_ECHO_PIN);
    
    if (i < NUM_SAMPLES - 1) delay(10); // Small delay between readings
  }
  
  return {sumF / NUM_SAMPLES, sumL / NUM_SAMPLES, sumR / NUM_SAMPLES};
}


// NEW ENCODER-BASED PIVOT FUNCTION 
void sm_Pivot90(bool pivotLeft) {
  // sm_MotorStop(); //added
  // delay(100); //added
  sm_resetEncoders();  // Start counting from zero

  // Set motor speeds and direction for pivot
  // Left pivot: Left reverse (-SM_PIVOT_PWM), Right forward (+SM_PIVOT_PWM)
  // Right pivot: Left forward (+SM_PIVOT_PWM), Right reverse (-SM_PIVOT_PWM)
  int lPWM = pivotLeft ? -SM_PIVOT_PWM : SM_PIVOT_PWM; 
  int rPWM = pivotLeft ? SM_PIVOT_PWM : -SM_PIVOT_PWM; 

  sm_MotorDrive(lPWM, rPWM);
  
  // Use different target counts for left vs right turns
  long targetCounts = pivotLeft ? SM_ENCODER_COUNTS_PER_90_DEG_LEFT : SM_ENCODER_COUNTS_PER_90_DEG_RIGHT;
  
  // Wait until the average encoder count meets the target
  while (true) {
    long cL = labs(sm_getLeftEncoderCount());
    long cR = labs(sm_getRightEncoderCount());
    long avg = (cL + cR) >> 1; // Average count

    if (avg >= targetCounts) break; 
    delayMicroseconds(700);  // Small delay to manage loop speed
  }
  
//   sm_MotorStop();
//   delay(200);  // Stop for 200ms after completing the turn  //check
  sm_resetEncoders(); // Reset after completion
}
// -----------------------------------------



void small_maze_step(){


  sm_SensorReadings readings = sm_getAveragedSensorReadings();
  float dF = readings.dF;
  float dL = readings.dL;
  float dR = readings.dR;
  
  // float dF = sm_usReadCM(SM_US_FRONT_TRIG_PIN, SM_US_FRONT_ECHO_PIN);
  // float dL = sm_usReadCM(SM_US_LEFT_TRIG_PIN,  SM_US_LEFT_ECHO_PIN);
  // float dR = sm_usReadCM(SM_US_RIGHT_TRIG_PIN, SM_US_RIGHT_ECHO_PIN);
  // Serial.println(String(dL) + "," + String(dF) + "," + String(dR));

  // NEW: Initial startup phase - only go forward
  if (!sm_startupComplete) {
    if (millis() - sm_startTime < SM_STARTUP_FORWARD_TIME) {
      // During startup period, only go forward (no turning)
      if (dF > SM_FRONT_STOP_CM) {
        sm_MotorDrive(SM_BASE_PWM, SM_BASE_PWM);  // Go straight forward
        return;  // Skip all turning logic
      } else {
        // If hit wall during startup, end startup phase early
        sm_startupComplete = true;
      }
    } else {
      // Startup time elapsed
      sm_startupComplete = true;
    }
  }

  // Bridge line detection
  {
    if (millis() - sm_startTime > 3000) {
      static uint8_t hit = 0;
      uint8_t s = sm_wf_readIRSensors();
      uint8_t totalwhite = 0;
      for (int i = 0; i < 8; i++) totalwhite += ((s >> i) & 0x01);
      bool mixed = (totalwhite >= 4 && totalwhite <= 8);
      const uint8_t REQUIRED = 3;
      if (mixed) { if (hit < REQUIRED) hit++; } else { hit = 0; }

      if (hit >= REQUIRED) {
        extern volatile bool g_requestLineMode;
        sm_MotorStop();
        delay(2000);
        sm_MotorDrive(80,80);
        delay(1000);
        sm_MotorStop(); 
        g_requestLineMode = true;
        hit = 0;
        return;         
      }
    }
  }

  // Hand rule turning logic - ONLY AFTER STARTUP
  bool rightOpen = (dR >= SM_OPEN_CHECK_CM);
  bool leftOpen = (dL >= SM_OPEN_CHECK_CM);
  bool frontOpen = (dF >= SM_OPEN_CHECK_CM);

  // Check if we just turned: ignore temporarily
  if (millis() >= sm_ignoreTurnUntil && sm_startupComplete) {  // NEW: Only turn after startup
    if (SM_HAND_RULE_LEFT) {
      // Left-hand rule: priority order is LEFT > RIGHT > FORWARD
      if (leftOpen && frontOpen) {
        // Both left and front open - choose LEFT (hand rule priority)
        sm_MotorDrive(60, 60);
        delay(800); //800
        sm_Pivot90(true); // *** ENCODER-BASED PIVOT LEFT ***
        sm_MotorDrive(80, 80);
        delay(SM_NUDGE_MS);
        sm_ignoreTurnUntil = millis() + SM_TURN_IGNORE_MS;
        return;
      } else if (rightOpen && frontOpen && !leftOpen) {
        // Right and front open, but left blocked - choose RIGHT (since can't go left)
        sm_MotorDrive(60, 60);
        delay(800); //800
        sm_Pivot90(false); // *** ENCODER-BASED PIVOT RIGHT ***
        sm_MotorDrive(80, 80);
        delay(SM_NUDGE_MS);
        sm_ignoreTurnUntil = millis() + SM_TURN_IGNORE_MS;
        return;
      }
      // If only front is open, continue straight (no turn needed)
      
    } else if (SM_HAND_RULE_RIGHT) {
      // Right-hand rule: priority order is RIGHT > LEFT > FORWARD
      if (rightOpen && frontOpen) {
        // Both right and front open - choose RIGHT (hand rule priority)
        sm_MotorDrive(60, 60);
        delay(800);
        sm_Pivot90(false); // *** ENCODER-BASED PIVOT RIGHT ***
        sm_MotorDrive(80, 80);
        delay(SM_NUDGE_MS);
        sm_ignoreTurnUntil = millis() + SM_TURN_IGNORE_MS;
        return;
      } else if (leftOpen && frontOpen && !rightOpen) {
        // Left and front open, but right blocked - choose LEFT (since can't go right)
        sm_MotorDrive(60, 60);
        delay(800);
        sm_Pivot90(true); // *** ENCODER-BASED PIVOT LEFT ***
        sm_MotorDrive(80, 80);
        delay(SM_NUDGE_MS);
        sm_ignoreTurnUntil = millis() + SM_TURN_IGNORE_MS;
        return;
      }
      // If only front is open, continue straight (no turn needed)
    }
  }

  // Front obstacle handling (when front is blocked)
  if (dF < SM_FRONT_STOP_CM){
    sm_MotorStop();  // ADD THIS: Stop first!
    delay(150);       // Brief settle time
    
    // Re-read sensors after stopping
    dL = sm_usReadCM(SM_US_LEFT_TRIG_PIN,  SM_US_LEFT_ECHO_PIN);
    dR = sm_usReadCM(SM_US_RIGHT_TRIG_PIN, SM_US_RIGHT_ECHO_PIN);
    // DEAD-END: nothing open → back up to create space
    if (!rightOpen && !leftOpen) {
      sm_MotorDrive(SM_BACKUP_PWM, SM_BACKUP_PWM);
      delay(220);
      //Time-based U-turn pivot (can be made encoder-based if needed)
      sm_MotorDrive(80, -80); 
      delay(960);
      sm_MotorDrive(80, 80);
      delay(40);
      // sm_Pivot90(false); // First 90° right turn
      // delay(50);         // Brief pause between turns
      // sm_Pivot90(false); // Second 90° right turn (total = 180°)
      return;
    }

    // Choose pivot direction based on hand rule
    bool pivotLeft;
    if (SM_HAND_RULE_LEFT) {
      // Left-hand rule: prefer LEFT if open, else RIGHT
      pivotLeft = leftOpen || !rightOpen;
    } else {
      // Right-hand rule: prefer RIGHT if open, else LEFT  
      pivotLeft = !rightOpen && leftOpen;
    }

    // Replace time-based pivot with encoder-based
    sm_Pivot90(pivotLeft); //

    sm_MotorDrive(80, 80);
    delay(SM_NUDGE_MS);
    sm_ignoreTurnUntil = millis() + SM_TURN_IGNORE_MS;
    return;
  }

  // Speed taper if approaching a front wall
  int base = SM_BASE_PWM;
  if (dF < SM_FRONT_SLOW_CM){
    int reduce = (int)((SM_FRONT_SLOW_CM - dF) * 3.0f);
    base = max(SM_BASE_PWM_MIN, SM_BASE_PWM - reduce);
  }

  static sm_FollowMode lastMode = SM_MODE_CENTER;
  sm_FollowMode mode = sm_decideMode(dL, dR);
  
  bool leftPresent  = dL < SM_WALL_PRESENT_CM;   // 20.0cm
  bool rightPresent = dR < SM_WALL_PRESENT_CM;   // 20.0cm
  bool leftFollow   = dL < SM_WALL_FOLLOW_CM;    // 25.0cm
  bool rightFollow  = dR < SM_WALL_FOLLOW_CM;    // 25.0cm
  
  // Hysteresis: keep following if we lose walls temporarily
  if (!leftFollow && !rightFollow && lastMode != SM_MODE_CENTER) {
    mode = lastMode;  // Keep last mode briefly
  }
  lastMode = mode;

  int steer = 0;
  // new
  // bool shouldSteer = (millis() >= sm_ignoreTurnUntil);
  
  // if (shouldSteer) {
  //   if (mode == SM_MODE_CENTER && leftPresent && rightPresent){
  //     float err = (dL - dR);  // Positive = closer to right, negative = closer to left
  //     steer = (int)(SM_KP_CENTER * err);
      
  //   } else if (mode == SM_MODE_LEFT && leftFollow){
  //     // float err = (dL - SM_TARGET_LEFT_CM);  // Positive = too far, negative = too close
  //     // steer = -(int)(SM_KP_SIDE * err);      // Negative steer = turn left toward wall
  //     float err = (dL - SM_TARGET_LEFT_CM);  // Positive = too far from left wall
  //     steer = (int)(SM_KP_SIDE * err);       // FIXED: Positive steer = turn right 
      
  //   } else if (mode == SM_MODE_RIGHT && rightFollow){ 
  //     // float err = (SM_TARGET_RIGHT_CM - dR); // Positive = too far, negative = too close
  //     // steer = (int)(SM_KP_SIDE * err);       // Positive steer = turn right toward wall  
  //     float err = (dR - SM_TARGET_RIGHT_CM);  // FIXED: Positive = too far from right wall
  //     steer = -(int)(SM_KP_SIDE * err);       // FIXED: Negative steer = turn left (away from right wall when too close)
  //   } 
  // } else {
  //   steer = 0; // During ignore period, do not steer
  // }

  if (mode == SM_MODE_CENTER && leftPresent && rightPresent){
      float err = (dL - dR);  // Positive = closer to right, negative = closer to left
      steer = (int)(SM_KP_CENTER * err);
      Serial.print("Center Mode. dL="); Serial.print(dL); Serial.print(" dR="); Serial.print(dR); Serial.print(" err="); Serial.print(err); Serial.print(" steer="); Serial.println(steer);
      
    } else if (mode == SM_MODE_LEFT && leftFollow){
      // float err = (dL - SM_TARGET_LEFT_CM);  // Positive = too far, negative = too close
      // steer = -(int)(SM_KP_SIDE * err);      // Negative steer = turn left toward wall
      float err = (dL - SM_TARGET_LEFT_CM);  // Positive = too far from left wall
      steer = (int)(SM_KP_SIDE * err);       // FIXED: Positive steer = turn right 
      Serial.print("Left Follow Mode. dL="); Serial.print(dL); Serial.print(" err="); Serial.print(err); Serial.print(" steer="); Serial.println(steer);
      
    } else if (mode == SM_MODE_RIGHT && rightFollow){ 
      // float err = (SM_TARGET_RIGHT_CM - dR); // Positive = too far, negative = too close
      // steer = (int)(SM_KP_SIDE * err);       // Positive steer = turn right toward wall  
      float err = (dR - SM_TARGET_RIGHT_CM);  // FIXED: Positive = too far from right wall
      steer = -(int)(SM_KP_SIDE * err);       // FIXED: Negative steer = turn left (away from right wall when too close)
      Serial.print("Right Follow Mode. dR="); Serial.print(dR); Serial.print(" err="); Serial.print(err); Serial.print(" steer="); Serial.println(steer);
    } 

  steer = constrain(steer, -SM_MAX_STEER_PWM, SM_MAX_STEER_PWM);
  int leftPWM  = base - steer;   // Negative steer reduces left motor (turns left)
  int rightPWM = base + steer;   // Positive steer increases right motor (turns right)


  #if SM_DEBUG
    static uint32_t t0=0;
    if (millis()-t0>150){
      t0=millis();
      Serial.print("dL=");Serial.print(dL,1);
      Serial.print(" dF=");Serial.print(dF,1);
      Serial.print(" dR=");Serial.print(dR,1);
      Serial.print(" mode=");Serial.print((int)mode);
      Serial.print(" base=");Serial.print(base);
      Serial.print(" steer=");Serial.println(steer);
      delay(500);
    }
  #endif

  sm_MotorDrive(leftPWM, rightPWM);
}

void small_maze_setup(){
  sm_MotorInit();
  sm_EncoderInit(); // *** Initialize encoders ***
  Serial.println("Small Maze Mode: Initialized");

  pinMode(SM_US_FRONT_TRIG_PIN, OUTPUT); pinMode(SM_US_FRONT_ECHO_PIN, INPUT);
  pinMode(SM_US_LEFT_TRIG_PIN,  OUTPUT); pinMode(SM_US_LEFT_ECHO_PIN,  INPUT);
  pinMode(SM_US_RIGHT_TRIG_PIN, OUTPUT); pinMode(SM_US_RIGHT_ECHO_PIN, INPUT);

  // init IR bar for bridge detection
  sm_wf_irInitOnce();

  // NEW: Initialize startup timing
  sm_startTime = millis();
  sm_startupComplete = false;

  pinMode(LED_BUILTIN, OUTPUT);
  for (int i=0;i<2;i++){ digitalWrite(LED_BUILTIN, HIGH); delay(120);
                         digitalWrite(LED_BUILTIN, LOW);  delay(120); }

  #if SM_DEBUG
    Serial.begin(9600);
  #endif
}