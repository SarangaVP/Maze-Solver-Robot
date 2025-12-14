// #include <Arduino.h>
// #include "../include/modes.h"
// #include "../include/config.h"   

// //Minimal IR support for bridge detection (wall mode)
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

// // Ultrasonic pins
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
// const int   BASE_PWM         = 70;   // nominal forward speed
// const int   BASE_PWM_MIN     = 55;    // min speed when slowing
// const float KP_SIDE          = 2.0f;  // gain when following single wall
// const float KP_CENTER        = 4.0f;  // gain when centering (dR - dL)
// const int   MAX_STEER_PWM    = 50;    // steering clamp
// const float TARGET_LEFT_CM   = 6.3f; // desired gap when left-only
// const float TARGET_RIGHT_CM  = 6.3f; // desired gap when right-only
// const float FRONT_STOP_CM    = 7.0f; // pivot if closer than this
// const float FRONT_SLOW_CM    = 25.0f; // start slowing before stop
// const float WALL_PRESENT_CM  = 15.0f; // consider a wall "present" if < this
// const int   BACKUP_PWM        = -70;   // reverse speed
// // const uint16_t BACKUP_MS      = 400;   // reverse time
// const uint16_t BACKUP_MS      = 960;   // reverse time
// const uint16_t PIVOT_MS       = 480;   // spin time after backup (prev 480)
// const uint16_t NUDGE_MS       = 100;   // forward settle after pivot (prev 120)
// const int   PIVOT_PWM         = 80;    // pivot speed (±)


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

// // unsigned long startTime = millis();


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

// // FollowMode decideMode(float dL, float dR){
// //   bool leftPresent  = dL < WALL_PRESENT_CM;
// //   bool rightPresent = dR < WALL_PRESENT_CM;
// //   if (leftPresent && rightPresent) return MODE_CENTER;
// //   if (leftPresent)  return MODE_LEFT;
// //   if (rightPresent) return MODE_RIGHT;
// //   // no walls detected: keep last known mode
// //   return MODE_CENTER;
// // }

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


// void wall_following_step(){
//   float dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
//   float dL = usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
//   float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
//   Serial.println(String(dL) + "," + String(dF) + "," + String(dR));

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
//       // Left-hand rule: priority order is LEFT > FORWARD > RIGHT
//       if (leftOpen && frontOpen) {
//         // Both left and front open - choose LEFT (hand rule priority)
//         MotorDrive(60, 60);
//         delay(800);
//         MotorDrive(-PIVOT_PWM, +PIVOT_PWM); // pivot left
//         delay(500); 
//         MotorDrive(80, 80);
//         delay(NUDGE_MS);
//         ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//         return;
//       } else if (rightOpen && frontOpen && !leftOpen) {
//         // Right and front open, but left blocked - choose RIGHT (since can't go left)
//         MotorDrive(60, 60);
//         delay(800);
//         MotorDrive(+PIVOT_PWM, -PIVOT_PWM); // pivot right
//         delay(PIVOT_MS);
//         MotorDrive(80, 80);
//         delay(NUDGE_MS);
//         ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//         return;
//       }
//       // If only front is open, continue straight (no turn needed)
      
//     } else if (HAND_RULE_RIGHT) {
//       // Right-hand rule: priority order is RIGHT > FORWARD > LEFT
//       if (rightOpen && frontOpen) {
//         // Both right and front open - choose RIGHT (hand rule priority)
//         MotorDrive(60, 60);
//         delay(800);
//         MotorDrive(+PIVOT_PWM, -PIVOT_PWM); // pivot right
//         delay(PIVOT_MS);
//         MotorDrive(80, 80);
//         delay(NUDGE_MS);
//         ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//         return;
//       } else if (leftOpen && frontOpen && !rightOpen) {
//         // Left and front open, but right blocked - choose LEFT (since can't go right)
//         MotorDrive(60, 60);
//         delay(800);
//         MotorDrive(-PIVOT_PWM, +PIVOT_PWM); // pivot left
//         delay(500);  //PIVOT_MS-480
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
//       MotorDrive(80, -80); // pivot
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

//     int l = pivotLeft ? -PIVOT_PWM : PIVOT_PWM;
//     int r = pivotLeft ? PIVOT_PWM : -PIVOT_PWM;
//     MotorDrive(l, r);
//     delay(PIVOT_MS);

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

//   // Choose mode and compute steering
//   // static FollowMode lastMode = MODE_CENTER;
//   // FollowMode mode = decideMode(dL, dR);
//   // bool leftPresent  = dL < WALL_PRESENT_CM;
//   // bool rightPresent = dR < WALL_PRESENT_CM;
//   // if (!leftPresent && !rightPresent) mode = lastMode;  // hysteresis when both vanish
//   // lastMode = mode;

//   // int steer = 0;
//   // if (mode == MODE_CENTER && leftPresent && rightPresent){
//   //   float err = (dL - dR);
//   //   steer = (int)(KP_CENTER * err);
//   // } else if (mode == MODE_LEFT && leftPresent){
//   //   float err = (dL - TARGET_LEFT_CM);    // too far from left => steer left
//   //   steer = (int)(KP_SIDE * err);
//   // } else if (mode == MODE_RIGHT && rightPresent){
//   //   float err = (TARGET_RIGHT_CM - dR);    // too far from right => steer right
//   //   steer = (int)(KP_SIDE * err);
//   // } else {
//   //   steer = 0; // glide straight if nothing reliable
//   // }

//   // steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
//   // int leftPWM  = base - steer;
//   // int rightPWM = base + steer;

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
  
//   if (mode == MODE_CENTER && leftPresent && rightPresent){
//     // Both walls present - center between them
//     float err = (dL - dR);  // Positive = closer to right, negative = closer to left
//     steer = (int)(KP_CENTER * err);
    
//   } else if (mode == MODE_LEFT && leftFollow){
//     // Left wall following - maintain target distance
//     float err = (dL - TARGET_LEFT_CM);  // Positive = too far, negative = too close
//     steer = -(int)(KP_SIDE * err);      // Negative steer = turn left toward wall
    
//   } else if (mode == MODE_RIGHT && rightFollow){
//     // Right wall following - maintain target distance  
//     float err = (TARGET_RIGHT_CM - dR); // Positive = too far, negative = too close
//     steer = (int)(KP_SIDE * err);       // Positive steer = turn right toward wall
    
//   } else {
//     steer = 0; // No reliable wall - go straight
//   }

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

// /*void loop(){
//   wallFollowStep();
//   delay(LOOP_DT_MS);
// }*/

#include <Arduino.h>
#include "../include/modes.h"
#include "../include/config.h"   

// --- ENCODER INFRASTRUCTURE (Required for encoder-based turning) ---
volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;

// ISRs (Interrupt Service Routines) to count encoder pulses on channel A
void isr_left_encoder() {
  leftEncoderCount++;
}

void isr_right_encoder() {
  rightEncoderCount++;
}

void EncoderInit() {
  // Pins are configured in configurePins() from config.h, but we set up interrupts here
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
// ------------------------------------------------------------------

// Minimal IR support for bridge detection (wall mode)
static void wf_irInitOnce() {
  static bool inited=false; if (inited) return; inited=true;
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

// Ultrasonic pins (Redundant definition, but kept for completeness as per original code structure)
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
const int   BASE_PWM         = 70;   // nominal forward speed  //70
const int   BASE_PWM_MIN     = 55;    // min speed when slowing //55
const float KP_SIDE          = 2.0f;  // gain when following single wall (prev = 7.0)/2
const float KP_CENTER        = 6.0f;  // gain when centering (dR - dL)
const int   MAX_STEER_PWM    = 50;    // steering clamp
const float TARGET_LEFT_CM   = 6.3f; // desired gap when left-only 6.3
const float TARGET_RIGHT_CM  = 6.3f; // desired gap when right-onl
const float FRONT_STOP_CM    = 7.0f; // pivot if closer than this  7.0
const float FRONT_SLOW_CM    = 25.0f; // start slowing before stop
const float WALL_PRESENT_CM  = 15.0f; // consider a wall "present" if < this
const int   BACKUP_PWM        = -70;   // reverse speed
const uint16_t BACKUP_MS      = 960;   // reverse time
const uint16_t PIVOT_MS       = 480;   // spin time after backup (Original time-based value)
const uint16_t NUDGE_MS       = 80;   // forward settle after pivot 100
const int   PIVOT_PWM         = 80;    // pivot speed (±)

static float sm_lastSideErr = 0;
const float SM_KD_SIDE = 1.2f;   // start 0.6 to 2.0

// --- NEW ENCODER CONSTANT ---
// *** REPLACE 300 WITH YOUR CALIBRATED VALUE ***
const long ENCODER_COUNTS_PER_90_DEG_LEFT = 265;   // For left turns  270
const long ENCODER_COUNTS_PER_90_DEG_RIGHT = 245;  // For right turns (adjust this value down) 250

const float WALL_FOLLOW_CM   = 25.0f;

const bool HAND_RULE_RIGHT = false; // Hand rule: set true for RIGHT-hand rule, false for LEFT-hand rule
const bool HAND_RULE_LEFT = true;
const float OPEN_CHECK_CM = WALL_PRESENT_CM;

const uint16_t LOOP_DT_MS    = 30;

static unsigned long ignoreTurnUntil = 0;
const unsigned long TURN_IGNORE_MS = 100;  // 300 ms after a turn


static unsigned long startTime = 0;
const unsigned long STARTUP_FORWARD_TIME = 900;  // Go forward for 2 seconds after startup
static bool startupComplete = false;


// For debug printing (set to 1 to enable)
#define DEBUG 0

// Motor helpers
void MotorInit(){
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  pinMode(L_EN, OUTPUT);   pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH);  // enable drivers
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

// Ultrasonic helpers
float usPulseCM(uint8_t trig, uint8_t echo){
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 10000UL);
  if (dur == 0) return 400.0f;
  return dur / 58.2f;
}

// Get ultrasonic readings
float usReadCM(uint8_t trig, uint8_t echo){
  return usPulseCM(trig, echo); 
}

// Behavior 
enum FollowMode { MODE_CENTER, MODE_LEFT, MODE_RIGHT };

FollowMode decideMode(float dL, float dR){
  bool leftPresent  = dL < WALL_PRESENT_CM;   // 20.0cm
  bool rightPresent = dR < WALL_PRESENT_CM;   // 20.0cm
  bool leftFollow   = dL < WALL_FOLLOW_CM;    // 25.0cm - wider detection for following
  bool rightFollow  = dR < WALL_FOLLOW_CM;    // 25.0cm - wider detection for following
  
  if (leftPresent && rightPresent) return MODE_CENTER;  // Both walls close
  if (leftFollow)  return MODE_LEFT;   // Follow left wall (even if far)
  if (rightFollow) return MODE_RIGHT;  // Follow right wall (even if far)
  return MODE_CENTER; // No walls - go straight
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
    
    if (i < NUM_SAMPLES - 1) delay(10); // Small delay between readings
  }
  
  return {sumF / NUM_SAMPLES, sumL / NUM_SAMPLES, sumR / NUM_SAMPLES};
}


// --- NEW ENCODER-BASED PIVOT FUNCTION ---
void Pivot90(bool pivotLeft) {
  // MotorStop(); //added
  // delay(100); //added
  resetEncoders();  // Start counting from zero

  // Set motor speeds and direction for pivot
  // Left pivot: Left reverse (-PIVOT_PWM), Right forward (+PIVOT_PWM)
  // Right pivot: Left forward (+PIVOT_PWM), Right reverse (-PIVOT_PWM)
  int lPWM = pivotLeft ? -PIVOT_PWM : PIVOT_PWM; 
  int rPWM = pivotLeft ? PIVOT_PWM : -PIVOT_PWM; 

  MotorDrive(lPWM, rPWM);
  
  // Use different target counts for left vs right turns
  long targetCounts = pivotLeft ? ENCODER_COUNTS_PER_90_DEG_LEFT : ENCODER_COUNTS_PER_90_DEG_RIGHT;
  
  // Wait until the average encoder count meets the target
  while (true) {
    long cL = labs(getLeftEncoderCount());
    long cR = labs(getRightEncoderCount());
    long avg = (cL + cR) >> 1; // Average count

    if (avg >= targetCounts) break; 
    delayMicroseconds(700);  // Small delay to manage loop speed
  }
  
//   MotorStop();
//   delay(200);  // Stop for 200ms after completing the turn  //check
  resetEncoders(); // Reset after completion
}
// -----------------------------------------



void small_wall_following_step(){


  SensorReadings readings = getAveragedSensorReadings();
  float dF = readings.dF;
  float dL = readings.dL;
  float dR = readings.dR;
  
  // float dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  // float dL = usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
  // float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
  // Serial.println(String(dL) + "," + String(dF) + "," + String(dR));

  // NEW: Initial startup phase - only go forward
  if (!startupComplete) {
    if (millis() - startTime < STARTUP_FORWARD_TIME) {
      // During startup period, only go forward (no turning)
      if (dF > FRONT_STOP_CM) {
        MotorDrive(BASE_PWM, BASE_PWM);  // Go straight forward
        return;  // Skip all turning logic
      } else {
        // If hit wall during startup, end startup phase early
        startupComplete = true;
      }
    } else {
      // Startup time elapsed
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
      bool mixed = (totalwhite >= 4 && totalwhite <= 8);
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

  // Hand rule turning logic - ONLY AFTER STARTUP
  bool rightOpen = (dR >= OPEN_CHECK_CM);
  bool leftOpen = (dL >= OPEN_CHECK_CM);
  bool frontOpen = (dF >= OPEN_CHECK_CM);

  // Check if we just turned: ignore temporarily
  if (millis() >= ignoreTurnUntil && startupComplete) {  // NEW: Only turn after startup
    if (HAND_RULE_LEFT) {
      // Left-hand rule: priority order is LEFT > RIGHT > FORWARD
      if (leftOpen && frontOpen) {
        // Both left and front open - choose LEFT (hand rule priority)
        MotorDrive(60, 60);
        delay(800); //800
        Pivot90(true); // *** ENCODER-BASED PIVOT LEFT ***
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      } else if (rightOpen && frontOpen && !leftOpen) {
        // Right and front open, but left blocked - choose RIGHT (since can't go left)
        MotorDrive(60, 60);
        delay(800); //800
        Pivot90(false); // *** ENCODER-BASED PIVOT RIGHT ***
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      }
      // If only front is open, continue straight (no turn needed)
      
    } else if (HAND_RULE_RIGHT) {
      // Right-hand rule: priority order is RIGHT > LEFT > FORWARD
      if (rightOpen && frontOpen) {
        // Both right and front open - choose RIGHT (hand rule priority)
        MotorDrive(60, 60);
        delay(800);
        Pivot90(false); // *** ENCODER-BASED PIVOT RIGHT ***
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      } else if (leftOpen && frontOpen && !rightOpen) {
        // Left and front open, but right blocked - choose LEFT (since can't go right)
        MotorDrive(60, 60);
        delay(800);
        Pivot90(true); // *** ENCODER-BASED PIVOT LEFT ***
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      }
      // If only front is open, continue straight (no turn needed)
    }
  }

  // Front obstacle handling (when front is blocked)
  if (dF < FRONT_STOP_CM){
    // DEAD-END: nothing open → back up to create space
    if (!rightOpen && !leftOpen) {
      MotorDrive(BACKUP_PWM, BACKUP_PWM);
      delay(220);
      // Time-based U-turn pivot (can be made encoder-based if needed)
      MotorDrive(80, -80); 
      delay(960);
      MotorDrive(80, 80);
      delay(40);
      return;
    }

    // Choose pivot direction based on hand rule
    bool pivotLeft;
    if (HAND_RULE_LEFT) {
      // Left-hand rule: prefer LEFT if open, else RIGHT
      pivotLeft = leftOpen || !rightOpen;
    } else {
      // Right-hand rule: prefer RIGHT if open, else LEFT  
      pivotLeft = !rightOpen && leftOpen;
    }

    // Replace time-based pivot with encoder-based
    Pivot90(pivotLeft); // *** ENCODER-BASED PIVOT ***

    MotorDrive(80, 80);
    delay(NUDGE_MS);
    ignoreTurnUntil = millis() + TURN_IGNORE_MS;
    return;
  }

  // Speed taper if approaching a front wall
  int base = BASE_PWM;
  if (dF < FRONT_SLOW_CM){
    int reduce = (int)((FRONT_SLOW_CM - dF) * 3.0f);
    base = max(BASE_PWM_MIN, BASE_PWM - reduce);
  }

  static FollowMode lastMode = MODE_CENTER;
  FollowMode mode = decideMode(dL, dR);
  
  bool leftPresent  = dL < WALL_PRESENT_CM;   // 20.0cm
  bool rightPresent = dR < WALL_PRESENT_CM;   // 20.0cm
  bool leftFollow   = dL < WALL_FOLLOW_CM;    // 25.0cm
  bool rightFollow  = dR < WALL_FOLLOW_CM;    // 25.0cm
  
  // Hysteresis: keep following if we lose walls temporarily
  if (!leftFollow && !rightFollow && lastMode != MODE_CENTER) {
    mode = lastMode;  // Keep last mode briefly
  }
  lastMode = mode;

  int steer = 0;
  // new
  bool shouldSteer = (millis() >= ignoreTurnUntil);
  
  if (shouldSteer) {
    if (mode == MODE_CENTER && leftPresent && rightPresent){
      // Both walls present - center between them
      float err = (dL - dR);  // Positive = closer to right, negative = closer to left
      steer = (int)(KP_CENTER * err);
      
    } else if (mode == MODE_LEFT && leftFollow){
      // Left wall following - maintain target distance
      float err = (dL - TARGET_LEFT_CM);
      float derr = err - sm_lastSideErr;
      sm_lastSideErr = err;

      steer = (int)(KP_SIDE*err + SM_KD_SIDE*derr);

      
    } else if (mode == MODE_RIGHT && rightFollow){
      // Right wall following - maintain target distance  
      float err = (dR - TARGET_RIGHT_CM);
      float derr = err - sm_lastSideErr;
      sm_lastSideErr = err;

      steer = -(int)(KP_SIDE*err + SM_KD_SIDE*derr);

  } else {
    steer = 0; // During ignore period, do not steer
  }
  // if (mode == MODE_CENTER && leftPresent && rightPresent){
  //   // Both walls present - center between them
  //   float err = (dL - dR);  // Positive = closer to right, negative = closer to left
  //   steer = (int)(KP_CENTER * err);
    
  // } else if (mode == MODE_LEFT && leftFollow){
  //   // Left wall following - maintain target distance
  //   float err = (dL - TARGET_LEFT_CM);  // Positive = too far, negative = too close
  //   steer = -(int)(KP_SIDE * err);      // Negative steer = turn left toward wall
    
  // } else if (mode == MODE_RIGHT && rightFollow){
  //   // Right wall following - maintain target distance  
  //   float err = (TARGET_RIGHT_CM - dR); // Positive = too far, negative = too close
  //   steer = (int)(KP_SIDE * err);       // Positive steer = turn right toward wall
    
  // } else {
  //   steer = 0; // No reliable wall - go straight
  // }

  steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
  int leftPWM  = base - steer;   // Negative steer reduces left motor (turns left)
  int rightPWM = base + steer;   // Positive steer increases right motor (turns right)


  #if DEBUG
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

  MotorDrive(leftPWM, rightPWM);
  }}

void small_wall_following_setup(){
  MotorInit();
  EncoderInit(); // *** Initialize encoders ***

  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN,  OUTPUT); pinMode(US_LEFT_ECHO_PIN,  INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);

  // init IR bar for bridge detection
  wf_irInitOnce();

  // NEW: Initialize startup timing
  startTime = millis();
  startupComplete = false;

  pinMode(LED_BUILTIN, OUTPUT);
  for (int i=0;i<2;i++){ digitalWrite(LED_BUILTIN, HIGH); delay(120);
                         digitalWrite(LED_BUILTIN, LOW);  delay(120); }

  #if DEBUG
    Serial.begin(9600);
  #endif
}