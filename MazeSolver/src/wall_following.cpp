// #include <Arduino.h>
// #include "../include/modes.h"
// #include "../include/config.h"   

// // --- ENCODER INFRASTRUCTURE (Required for encoder-based turning) ---
// volatile long leftEncoderCount = 0;
// volatile long rightEncoderCount = 0;

// // ISRs (Interrupt Service Routines) to count encoder pulses on channel A
// void isr_left_encoder() {
//   leftEncoderCount++;
// }

// void isr_right_encoder() {
//   rightEncoderCount++;
// }

// void EncoderInit() {
//   // Pins are configured in configurePins() from config.h, but we set up interrupts here
//   attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN), isr_left_encoder, CHANGE);
//   attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), isr_right_encoder, CHANGE);
// }

// long getLeftEncoderCount() {
//   return leftEncoderCount;
// }

// long getRightEncoderCount() {
//   return rightEncoderCount;
// }

// void resetEncoders() {
//   noInterrupts();
//   leftEncoderCount = 0;
//   rightEncoderCount = 0;
//   interrupts();
// }
// // ------------------------------------------------------------------

// // Minimal IR support for bridge detection (wall mode)
// static void wf_irInitOnce() {
//   static bool inited=false; if (inited) return; inited=true;
//   pinMode(IR_LED_ENABLE_PIN, OUTPUT);
//   digitalWrite(IR_LED_ENABLE_PIN, HIGH);   
//   for (int i=0;i<IR_SENSOR_COUNT;i++) {
//     pinMode(IR_SENSOR_PINS[i], INPUT);
//   }
// }

// static uint8_t wf_readIRSensors() {
//   uint8_t s=0;
//   for (int i=0;i<IR_SENSOR_COUNT;i++) {
//     if (digitalRead(IR_SENSOR_PINS[i]) == LOW) s |= (1<<i);
//   }
//   return s;
// }

// // Ultrasonic pins (Redundant definition, but kept for completeness as per original code structure)
// #define US_FRONT_TRIG_PIN   46
// #define US_FRONT_ECHO_PIN   47
// #define US_LEFT_TRIG_PIN    42
// #define US_LEFT_ECHO_PIN    43
// #define US_RIGHT_TRIG_PIN   44
// #define US_RIGHT_ECHO_PIN   45

// // PWM pins
// const uint8_t L_RPWM = 5;   // left forward
// const uint8_t L_LPWM = 6;   // left reverse
// const uint8_t R_RPWM = 9;   // right forward
// const uint8_t R_LPWM = 10;  // right reverse

// // Shared enable control
// const uint8_t L_EN = 7;     // both boards' L_EN lines
// const uint8_t R_EN = 8;     // both boards' R_EN lines

// // Tuning
// const int   BASE_PWM         = 70;   // nominal forward speed  //70
// const int   BASE_PWM_MIN     = 55;    // min speed when slowing //55
// const float KP_SIDE          = 2.0f;  // gain when following single wall (prev = 7.0)/2
// const float KP_CENTER        = 6.0f;  // gain when centering (dR - dL)
// const int   MAX_STEER_PWM    = 50;    // steering clamp
// const float TARGET_LEFT_CM   = 6.3f; // desired gap when left-only 6.3
// const float TARGET_RIGHT_CM  = 6.3f; // desired gap when right-onl
// const float FRONT_STOP_CM    = 7.0f; // pivot if closer than this  7.0
// const float FRONT_SLOW_CM    = 25.0f; // start slowing before stop
// const float WALL_PRESENT_CM  = 15.0f; // consider a wall "present" if < this
// const int   BACKUP_PWM        = -70;   // reverse speed
// const uint16_t BACKUP_MS      = 960;   // reverse time
// const uint16_t PIVOT_MS       = 480;   // spin time after backup (Original time-based value)
// const uint16_t NUDGE_MS       = 80;   // forward settle after pivot 100
// const int   PIVOT_PWM         = 80;    // pivot speed (±)

// // --- NEW ENCODER CONSTANT ---
// // *** REPLACE 300 WITH YOUR CALIBRATED VALUE ***
// const long ENCODER_COUNTS_PER_90_DEG_LEFT = 265;   // For left turns  270
// const long ENCODER_COUNTS_PER_90_DEG_RIGHT = 245;  // For right turns (adjust this value down) 250

// const float WALL_FOLLOW_CM   = 25.0f;

// const bool HAND_RULE_RIGHT = false; // Hand rule: set true for RIGHT-hand rule, false for LEFT-hand rule
// const bool HAND_RULE_LEFT = true;
// const float OPEN_CHECK_CM = WALL_PRESENT_CM;

// const uint16_t LOOP_DT_MS    = 30;

// static unsigned long ignoreTurnUntil = 0;
// const unsigned long TURN_IGNORE_MS = 300;  // 300 ms after a turn


// static unsigned long startTime = 0;
// const unsigned long STARTUP_FORWARD_TIME = 900;  // Go forward for 2 seconds after startup
// static bool startupComplete = false;


// // For debug printing (set to 1 to enable)
// #define DEBUG 0

// // Motor helpers
// void MotorInit(){
//   pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
//   pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
//   pinMode(L_EN, OUTPUT);   pinMode(R_EN, OUTPUT);
//   digitalWrite(L_EN, HIGH);  // enable drivers
//   digitalWrite(R_EN, HIGH);
// }

// inline void DriveLeftMotor(int pwm){
//   pwm = constrain(pwm, -255, 255);
//   if (pwm >= 0){ analogWrite(L_RPWM, pwm); analogWrite(L_LPWM, 0); }
//   else         { analogWrite(L_RPWM, 0);   analogWrite(L_LPWM, -pwm); }
// }

// inline void DriveRightMotor(int pwm){
//   pwm = constrain(pwm, -255, 255);
//   if (pwm >= 0){ analogWrite(R_RPWM, pwm); analogWrite(R_LPWM, 0); }
//   else         { analogWrite(R_RPWM, 0);   analogWrite(R_LPWM, -pwm); }
// }

// inline void MotorDrive(int leftPWM, int rightPWM){
//   DriveLeftMotor(leftPWM);
//   DriveRightMotor(rightPWM);
// }

// inline void MotorStop(){ MotorDrive(0,0); }

// // Ultrasonic helpers
// float usPulseCM(uint8_t trig, uint8_t echo){
//   digitalWrite(trig, LOW); delayMicroseconds(2);
//   digitalWrite(trig, HIGH); delayMicroseconds(10);
//   digitalWrite(trig, LOW);
//   unsigned long dur = pulseIn(echo, HIGH, 30000UL);
//   if (dur == 0) return 400.0f;
//   return dur / 58.2f;
// }

// // Get ultrasonic readings
// float usReadCM(uint8_t trig, uint8_t echo){
//   return usPulseCM(trig, echo); 
// }

// // Behavior 
// enum FollowMode { MODE_CENTER, MODE_LEFT, MODE_RIGHT };

// FollowMode decideMode(float dL, float dR){
//   bool leftPresent  = dL < WALL_PRESENT_CM;   // 20.0cm
//   bool rightPresent = dR < WALL_PRESENT_CM;   // 20.0cm
//   bool leftFollow   = dL < WALL_FOLLOW_CM;    // 25.0cm - wider detection for following
//   bool rightFollow  = dR < WALL_FOLLOW_CM;    // 25.0cm - wider detection for following
  
//   if (leftPresent && rightPresent) return MODE_CENTER;  // Both walls close
//   if (leftFollow)  return MODE_LEFT;   // Follow left wall (even if far)
//   if (rightFollow) return MODE_RIGHT;  // Follow right wall (even if far)
//   return MODE_CENTER; // No walls - go straight
// }


// struct SensorReadings {
//   float dF, dL, dR;
// };

// SensorReadings getAveragedSensorReadings() {
//   const int NUM_SAMPLES = 3;
//   float sumF = 0, sumL = 0, sumR = 0;
  
//   for (int i = 0; i < NUM_SAMPLES; i++) {
//     sumF += usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
//     sumL += usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
//     sumR += usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
    
//     if (i < NUM_SAMPLES - 1) delay(10); // Small delay between readings
//   }
  
//   return {sumF / NUM_SAMPLES, sumL / NUM_SAMPLES, sumR / NUM_SAMPLES};
// }


// // --- NEW ENCODER-BASED PIVOT FUNCTION ---
// void Pivot90(bool pivotLeft) {
//   // MotorStop(); //added
//   // delay(100); //added
//   resetEncoders();  // Start counting from zero

//   // Set motor speeds and direction for pivot
//   // Left pivot: Left reverse (-PIVOT_PWM), Right forward (+PIVOT_PWM)
//   // Right pivot: Left forward (+PIVOT_PWM), Right reverse (-PIVOT_PWM)
//   int lPWM = pivotLeft ? -PIVOT_PWM : PIVOT_PWM; 
//   int rPWM = pivotLeft ? PIVOT_PWM : -PIVOT_PWM; 

//   MotorDrive(lPWM, rPWM);
  
//   // Use different target counts for left vs right turns
//   long targetCounts = pivotLeft ? ENCODER_COUNTS_PER_90_DEG_LEFT : ENCODER_COUNTS_PER_90_DEG_RIGHT;
  
//   // Wait until the average encoder count meets the target
//   while (true) {
//     long cL = labs(getLeftEncoderCount());
//     long cR = labs(getRightEncoderCount());
//     long avg = (cL + cR) >> 1; // Average count

//     if (avg >= targetCounts) break; 
//     delayMicroseconds(700);  // Small delay to manage loop speed
//   }
  
// //   MotorStop();
// //   delay(200);  // Stop for 200ms after completing the turn  //check
//   resetEncoders(); // Reset after completion
// }
// // -----------------------------------------



// void wall_following_step(){


//   SensorReadings readings = getAveragedSensorReadings();
//   float dF = readings.dF;
//   float dL = readings.dL;
//   float dR = readings.dR;
  
//   // float dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
//   // float dL = usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
//   // float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
//   // Serial.println(String(dL) + "," + String(dF) + "," + String(dR));

//   // NEW: Initial startup phase - only go forward
//   if (!startupComplete) {
//     if (millis() - startTime < STARTUP_FORWARD_TIME) {
//       // During startup period, only go forward (no turning)
//       if (dF > FRONT_STOP_CM) {
//         MotorDrive(BASE_PWM, BASE_PWM);  // Go straight forward
//         return;  // Skip all turning logic
//       } else {
//         // If hit wall during startup, end startup phase early
//         startupComplete = true;
//       }
//     } else {
//       // Startup time elapsed
//       startupComplete = true;
//     }
//   }

//   // Bridge line detection
//   {
//     if (millis() - startTime > 3000) {
//       static uint8_t hit = 0;
//       uint8_t s = wf_readIRSensors();
//       uint8_t totalwhite = 0;
//       for (int i = 0; i < 8; i++) totalwhite += ((s >> i) & 0x01);
//       bool mixed = (totalwhite >= 1 && totalwhite <= 8);
//       const uint8_t REQUIRED = 3;
//       if (mixed) { if (hit < REQUIRED) hit++; } else { hit = 0; }

//       if (hit >= REQUIRED) {
//         extern volatile bool g_requestLineMode;
//         MotorStop();
//         delay(2000);
//         MotorDrive(80,80);
//         delay(1000);
//         MotorStop(); 
//         g_requestLineMode = true;
//         hit = 0;
//         return;         
//       }
//     }
//   }

//   // Hand rule turning logic - ONLY AFTER STARTUP
//   bool rightOpen = (dR >= OPEN_CHECK_CM);
//   bool leftOpen = (dL >= OPEN_CHECK_CM);
//   bool frontOpen = (dF >= OPEN_CHECK_CM);

//   // Check if we just turned: ignore temporarily
//   if (millis() >= ignoreTurnUntil && startupComplete) {  // NEW: Only turn after startup
//     if (HAND_RULE_LEFT) {
//       // Left-hand rule: priority order is LEFT > RIGHT > FORWARD
//       if (leftOpen && frontOpen) {
//         // Both left and front open - choose LEFT (hand rule priority)
//         MotorDrive(60, 60);
//         delay(800); //800
//         Pivot90(true); // *** ENCODER-BASED PIVOT LEFT ***
//         MotorDrive(80, 80);
//         delay(NUDGE_MS);
//         ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//         return;
//       } else if (rightOpen && frontOpen && !leftOpen) {
//         // Right and front open, but left blocked - choose RIGHT (since can't go left)
//         MotorDrive(60, 60);
//         delay(800); //800
//         Pivot90(false); // *** ENCODER-BASED PIVOT RIGHT ***
//         MotorDrive(80, 80);
//         delay(NUDGE_MS);
//         ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//         return;
//       }
//       // If only front is open, continue straight (no turn needed)
      
//     } else if (HAND_RULE_RIGHT) {
//       // Right-hand rule: priority order is RIGHT > LEFT > FORWARD
//       if (rightOpen && frontOpen) {
//         // Both right and front open - choose RIGHT (hand rule priority)
//         MotorDrive(60, 60);
//         delay(800);
//         Pivot90(false); // *** ENCODER-BASED PIVOT RIGHT ***
//         MotorDrive(80, 80);
//         delay(NUDGE_MS);
//         ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//         return;
//       } else if (leftOpen && frontOpen && !rightOpen) {
//         // Left and front open, but right blocked - choose LEFT (since can't go right)
//         MotorDrive(60, 60);
//         delay(800);
//         Pivot90(true); // *** ENCODER-BASED PIVOT LEFT ***
//         MotorDrive(80, 80);
//         delay(NUDGE_MS);
//         ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//         return;
//       }
//       // If only front is open, continue straight (no turn needed)
//     }
//   }

//   // Front obstacle handling (when front is blocked)
//   if (dF < FRONT_STOP_CM){
//     // DEAD-END: nothing open → back up to create space
//     if (!rightOpen && !leftOpen) {
//       MotorDrive(BACKUP_PWM, BACKUP_PWM);
//       delay(220);
//       // Time-based U-turn pivot (can be made encoder-based if needed)
//       MotorDrive(80, -80); 
//       delay(960);
//       MotorDrive(80, 80);
//       delay(40);
//       return;
//     }

//     // Choose pivot direction based on hand rule
//     bool pivotLeft;
//     if (HAND_RULE_LEFT) {
//       // Left-hand rule: prefer LEFT if open, else RIGHT
//       pivotLeft = leftOpen || !rightOpen;
//     } else {
//       // Right-hand rule: prefer RIGHT if open, else LEFT  
//       pivotLeft = !rightOpen && leftOpen;
//     }

//     // Replace time-based pivot with encoder-based
//     Pivot90(pivotLeft); // *** ENCODER-BASED PIVOT ***

//     MotorDrive(80, 80);
//     delay(NUDGE_MS);
//     ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//     return;
//   }

//   // Speed taper if approaching a front wall
//   int base = BASE_PWM;
//   if (dF < FRONT_SLOW_CM){
//     int reduce = (int)((FRONT_SLOW_CM - dF) * 3.0f);
//     base = max(BASE_PWM_MIN, BASE_PWM - reduce);
//   }

//   static FollowMode lastMode = MODE_CENTER;
//   FollowMode mode = decideMode(dL, dR);
  
//   bool leftPresent  = dL < WALL_PRESENT_CM;   // 20.0cm
//   bool rightPresent = dR < WALL_PRESENT_CM;   // 20.0cm
//   bool leftFollow   = dL < WALL_FOLLOW_CM;    // 25.0cm
//   bool rightFollow  = dR < WALL_FOLLOW_CM;    // 25.0cm
  
//   // Hysteresis: keep following if we lose walls temporarily
//   if (!leftFollow && !rightFollow && lastMode != MODE_CENTER) {
//     mode = lastMode;  // Keep last mode briefly
//   }
//   lastMode = mode;

//   int steer = 0;
//   // new
//   bool shouldSteer = (millis() >= ignoreTurnUntil);
  
//   if (shouldSteer) {
//     if (mode == MODE_CENTER && leftPresent && rightPresent){
//       // Both walls present - center between them
//       float err = (dL - dR);  // Positive = closer to right, negative = closer to left
//       steer = (int)(KP_CENTER * err);
      
//     } else if (mode == MODE_LEFT && leftFollow){
//       // Left wall following - maintain target distance
//       float err = (dL - TARGET_LEFT_CM);  // Positive = too far, negative = too close
//       steer = -(int)(KP_SIDE * err);      // Negative steer = turn left toward wall
      
//     } else if (mode == MODE_RIGHT && rightFollow){
//       // Right wall following - maintain target distance  
//       float err = (TARGET_RIGHT_CM - dR); // Positive = too far, negative = too close
//       steer = (int)(KP_SIDE * err);       // Positive steer = turn right toward wall  
//     } 
//   } else {
//     steer = 0; // During ignore period, do not steer
//   }
//   // if (mode == MODE_CENTER && leftPresent && rightPresent){
//   //   // Both walls present - center between them
//   //   float err = (dL - dR);  // Positive = closer to right, negative = closer to left
//   //   steer = (int)(KP_CENTER * err);
    
//   // } else if (mode == MODE_LEFT && leftFollow){
//   //   // Left wall following - maintain target distance
//   //   float err = (dL - TARGET_LEFT_CM);  // Positive = too far, negative = too close
//   //   steer = -(int)(KP_SIDE * err);      // Negative steer = turn left toward wall
    
//   // } else if (mode == MODE_RIGHT && rightFollow){
//   //   // Right wall following - maintain target distance  
//   //   float err = (TARGET_RIGHT_CM - dR); // Positive = too far, negative = too close
//   //   steer = (int)(KP_SIDE * err);       // Positive steer = turn right toward wall
    
//   // } else {
//   //   steer = 0; // No reliable wall - go straight
//   // }

//   steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
//   int leftPWM  = base - steer;   // Negative steer reduces left motor (turns left)
//   int rightPWM = base + steer;   // Positive steer increases right motor (turns right)


//   #if DEBUG
//     static uint32_t t0=0;
//     if (millis()-t0>150){
//       t0=millis();
//       Serial.print("dL=");Serial.print(dL,1);
//       Serial.print(" dF=");Serial.print(dF,1);
//       Serial.print(" dR=");Serial.print(dR,1);
//       Serial.print(" mode=");Serial.print((int)mode);
//       Serial.print(" base=");Serial.print(base);
//       Serial.print(" steer=");Serial.println(steer);
//       delay(500);
//     }
//   #endif

//   MotorDrive(leftPWM, rightPWM);
// }

// void wall_following_setup(){
//   MotorInit();
//   EncoderInit(); // *** Initialize encoders ***

//   pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
//   pinMode(US_LEFT_TRIG_PIN,  OUTPUT); pinMode(US_LEFT_ECHO_PIN,  INPUT);
//   pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);

//   // init IR bar for bridge detection
//   wf_irInitOnce();

//   // NEW: Initialize startup timing
//   startTime = millis();
//   startupComplete = false;

//   pinMode(LED_BUILTIN, OUTPUT);
//   for (int i=0;i<2;i++){ digitalWrite(LED_BUILTIN, HIGH); delay(120);
//                          digitalWrite(LED_BUILTIN, LOW);  delay(120); }

//   #if DEBUG
//     Serial.begin(9600);
//   #endif
// }



#include <Arduino.h>
#include <EEPROM.h>
#include "../include/modes.h"
#include "../include/config.h"
#include "../include/simple_maze_map.h"

// EEPROM Configuration
#define EEPROM_MAGIC_ADDR 0
#define EEPROM_MAGIC_VALUE 0xABCD
#define EEPROM_DATA_START 2

// --- ENCODER INFRASTRUCTURE ---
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

// --- IR SUPPORT ---
static void wf_irInitOnce() {
  static bool inited=false; 
  if (inited) return; 
  inited=true;
  pinMode(IR_LED_ENABLE_PIN, OUTPUT);
  digitalWrite(IR_LED_ENABLE_PIN, HIGH);   
  for (int i=0;i<IR_SENSOR_COUNT;i++) {
    pinMode(IR_SENSOR_PINS[i], INPUT);
  }
}

static uint8_t wf_readIRSensors() {
  uint8_t s=0;
  for (int i=0;i<IR_SENSOR_COUNT;i++) {
    if (digitalRead(IR_SENSOR_PINS[i]) == LOW) s |= (1<<i);
  }
  return s;
}

// --- PINS ---
#define US_FRONT_TRIG_PIN   46
#define US_FRONT_ECHO_PIN   47
#define US_LEFT_TRIG_PIN    42
#define US_LEFT_ECHO_PIN    43
#define US_RIGHT_TRIG_PIN   44
#define US_RIGHT_ECHO_PIN   45

const uint8_t L_RPWM = 5;
const uint8_t L_LPWM = 6;
const uint8_t R_RPWM = 9;
const uint8_t R_LPWM = 10;
const uint8_t L_EN = 7;
const uint8_t R_EN = 8;

// --- TUNING CONSTANTS ---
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
const uint16_t NUDGE_MS      = 80;
const int   PIVOT_PWM        = 80;

const long ENCODER_COUNTS_PER_90_DEG_LEFT = 265;
const long ENCODER_COUNTS_PER_90_DEG_RIGHT = 245;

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

#define DEBUG 1

// === MAPPING GLOBALS ===
static SimpleMazeMap mazeMap;

// Cell tracking
static float cellDistanceTraveled = 0;
static long lastCellLeftEncoder = 0;
static long lastCellRightEncoder = 0;
const float COUNTS_PER_CM = 12.0f;
const float CELL_SIZE_CM = 25.0f;

static unsigned long lastWallUpdateTime = 0;
const unsigned long WALL_UPDATE_INTERVAL = 500;

// --- MOTOR FUNCTIONS ---
void MotorInit(){
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  pinMode(L_EN, OUTPUT);   pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH);
  digitalWrite(R_EN, HIGH);
}

inline void DriveLeftMotor(int pwm){
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0){ analogWrite(L_RPWM, pwm); analogWrite(L_LPWM, 0); }
  else         { analogWrite(L_RPWM, 0);   analogWrite(L_LPWM, -pwm); }
}

inline void DriveRightMotor(int pwm){
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0){ analogWrite(R_RPWM, pwm); analogWrite(R_LPWM, 0); }
  else         { analogWrite(R_RPWM, 0);   analogWrite(R_LPWM, -pwm); }
}

inline void MotorDrive(int leftPWM, int rightPWM){
  DriveLeftMotor(leftPWM);
  DriveRightMotor(rightPWM);
}

inline void MotorStop(){ MotorDrive(0,0); }

// --- ULTRASONIC ---
float usPulseCM(uint8_t trig, uint8_t echo){
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 30000UL);
  if (dur == 0) return 400.0f;
  return dur / 58.2f;
}

float usReadCM(uint8_t trig, uint8_t echo){
  return usPulseCM(trig, echo); 
}

// --- BEHAVIOR ---
enum FollowMode { MODE_CENTER, MODE_LEFT, MODE_RIGHT };

FollowMode decideMode(float dL, float dR){
  bool leftPresent  = dL < WALL_PRESENT_CM;
  bool rightPresent = dR < WALL_PRESENT_CM;
  bool leftFollow   = dL < WALL_FOLLOW_CM;
  bool rightFollow  = dR < WALL_FOLLOW_CM;
  
  if (leftPresent && rightPresent) return MODE_CENTER;
  if (leftFollow)  return MODE_LEFT;
  if (rightFollow) return MODE_RIGHT;
  return MODE_CENTER;
}

struct SensorReadings {
  float dF, dL, dR;
};

SensorReadings getAveragedSensorReadings() {
  const int NUM_SAMPLES = 3;
  float sumF = 0, sumL = 0, sumR = 0;
  
  for (int i = 0; i < NUM_SAMPLES; i++) {
    sumF += usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
    sumL += usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
    sumR += usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
    
    if (i < NUM_SAMPLES - 1) delay(10);
  }
  
  return {sumF / NUM_SAMPLES, sumL / NUM_SAMPLES, sumR / NUM_SAMPLES};
}

// --- PIVOT FUNCTION ---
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
  
  resetEncoders();
}

// === MAPPING FUNCTIONS ===

// Track cell-by-cell movement
void updateCellTracking() {
  long currentLeft = getLeftEncoderCount();
  long currentRight = getRightEncoderCount();
  
  long deltaLeft = currentLeft - lastCellLeftEncoder;
  long deltaRight = currentRight - lastCellRightEncoder;
  
  lastCellLeftEncoder = currentLeft;
  lastCellRightEncoder = currentRight;
  
  float distMoved = ((deltaLeft + deltaRight) / 2.0f) / COUNTS_PER_CM;
  cellDistanceTraveled += distMoved;
  
  if (cellDistanceTraveled >= CELL_SIZE_CM) {
    mazeMap.moveForward();
    cellDistanceTraveled -= CELL_SIZE_CM;
    
    #if DEBUG
    Serial.print(F("[CELL] Entered ("));
    Serial.print(mazeMap.getX());
    Serial.print(F(","));
    Serial.print(mazeMap.getY());
    Serial.println(F(")"));
     mazeMap.printMap();
    #endif
  }
}

// Auto-save map to EEPROM every 10 seconds
void autoSaveMapToEEPROM() {
  static unsigned long lastSaveTime = 0;
  const unsigned long SAVE_INTERVAL = 10000;
  
  if (millis() - lastSaveTime < SAVE_INTERVAL) {
    return;
  }
  
  lastSaveTime = millis();
  
  int addr = EEPROM_MAGIC_ADDR;
  
  EEPROM.put(addr, (uint16_t)EEPROM_MAGIC_VALUE);
  addr += sizeof(uint16_t);
  
  EEPROM.write(addr++, (uint8_t)mazeMap.getX());
  EEPROM.write(addr++, (uint8_t)mazeMap.getY());
  EEPROM.write(addr++, mazeMap.getDir());
  
  for (uint8_t x = 0; x < MAP_SIZE; x++) {
    for (uint8_t y = 0; y < MAP_SIZE; y++) {
      EEPROM.write(addr++, mazeMap.getCellData(x, y));
    }
  }
  
  // Quick blink
  digitalWrite(LED_BUILTIN, HIGH);
  delay(10);
  digitalWrite(LED_BUILTIN, LOW);
}

// === MAIN WALL FOLLOWING STEP ===
void wall_following_step(){
  
  // Auto-save map periodically
  autoSaveMapToEEPROM();
  
  SensorReadings readings = getAveragedSensorReadings();
  float dF = readings.dF;
  float dL = readings.dL;
  float dR = readings.dR;
  
  // Update cell tracking
  updateCellTracking();
  
  // Update walls in map
  if (millis() - lastWallUpdateTime >= WALL_UPDATE_INTERVAL) {
    bool frontWall = (dF < 15.0f);
    bool leftWall = (dL < 15.0f);
    bool rightWall = (dR < 15.0f);
    
    mazeMap.addWalls(frontWall, leftWall, rightWall);
    lastWallUpdateTime = millis();
  }

  // Startup phase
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

  // Bridge detection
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
        MotorDrive(80,80);
        delay(1000);
        MotorStop(); 
        g_requestLineMode = true;
        hit = 0;
        return;         
      }
    }
  }

  // Hand rule turning
  bool rightOpen = (dR >= OPEN_CHECK_CM);
  bool leftOpen = (dL >= OPEN_CHECK_CM);
  bool frontOpen = (dF >= OPEN_CHECK_CM);

  if (millis() >= ignoreTurnUntil && startupComplete) {
    if (HAND_RULE_LEFT) {
      if (leftOpen && frontOpen) {
        MotorDrive(60, 60);
        delay(800);
        Pivot90(true);
        mazeMap.turnLeft();  // UPDATE MAP
        cellDistanceTraveled = 0;
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      } else if (rightOpen && frontOpen && !leftOpen) {
        MotorDrive(60, 60);
        delay(800);
        Pivot90(false);
        mazeMap.turnRight();  // UPDATE MAP
        cellDistanceTraveled = 0;
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      }
      
    } else if (HAND_RULE_RIGHT) {
      if (rightOpen && frontOpen) {
        MotorDrive(60, 60);
        delay(800);
        Pivot90(false);
        mazeMap.turnRight();  // UPDATE MAP
        cellDistanceTraveled = 0;
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      } else if (leftOpen && frontOpen && !rightOpen) {
        MotorDrive(60, 60);
        delay(800);
        Pivot90(true);
        mazeMap.turnLeft();  // UPDATE MAP
        cellDistanceTraveled = 0;
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      }
    }
  }

  // Front obstacle
  if (dF < FRONT_STOP_CM){
    if (!rightOpen && !leftOpen) {
      MotorDrive(BACKUP_PWM, BACKUP_PWM);
      delay(220);
      MotorDrive(80, -80); 
      delay(960);
      mazeMap.turnAround();  // UPDATE MAP
      cellDistanceTraveled = 0;
      MotorDrive(80, 80);
      delay(40);
      return;
    }

    bool pivotLeft;
    if (HAND_RULE_LEFT) {
      pivotLeft = leftOpen || !rightOpen;
    } else {
      pivotLeft = !rightOpen && leftOpen;
    }

    Pivot90(pivotLeft);
    
    if (pivotLeft) {
      mazeMap.turnLeft();  // UPDATE MAP
    } else {
      mazeMap.turnRight();  // UPDATE MAP
    }
    cellDistanceTraveled = 0;

    MotorDrive(80, 80);
    delay(NUDGE_MS);
    ignoreTurnUntil = millis() + TURN_IGNORE_MS;
    return;
  }

  // Speed control
  int base = BASE_PWM;
  if (dF < FRONT_SLOW_CM){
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
  bool shouldSteer = (millis() >= ignoreTurnUntil);
  
  if (shouldSteer) {
    if (mode == MODE_CENTER && leftPresent && rightPresent){
      float err = (dL - dR);
      steer = (int)(KP_CENTER * err);
      
    } else if (mode == MODE_LEFT && leftFollow){
      float err = (dL - TARGET_LEFT_CM);
      steer = -(int)(KP_SIDE * err);
      
    } else if (mode == MODE_RIGHT && rightFollow){
      float err = (TARGET_RIGHT_CM - dR);
      steer = (int)(KP_SIDE * err);
    } 
  } else {
    steer = 0;
  }

  steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
  int leftPWM  = base - steer;
  int rightPWM = base + steer;

  MotorDrive(leftPWM, rightPWM);
}

void wall_following_setup(){
  MotorInit();
  EncoderInit();

  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN,  OUTPUT); pinMode(US_LEFT_ECHO_PIN,  INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);

  wf_irInitOnce();

  startTime = millis();
  startupComplete = false;
  
  // === INITIALIZE MAPPING ===
  mazeMap.clear();
  mazeMap.setPosition(0, 0, 0);
  
  cellDistanceTraveled = 0;
  lastCellLeftEncoder = 0;
  lastCellRightEncoder = 0;
  lastWallUpdateTime = 0;

  pinMode(LED_BUILTIN, OUTPUT);
  for (int i=0;i<2;i++){ 
    digitalWrite(LED_BUILTIN, HIGH); delay(120);
    digitalWrite(LED_BUILTIN, LOW);  delay(120); 
  }

  #if DEBUG
    Serial.begin(9600);
    Serial.println(F("Wall following with mapping initialized"));
  #endif
}