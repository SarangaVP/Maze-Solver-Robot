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
// const float KP_SIDE          = 7.0f;  // gain when following single wall
// const float KP_CENTER        = 6.0f;  // gain when centering (dR - dL)
// const int   MAX_STEER_PWM    = 50;    // steering clamp
// const float TARGET_LEFT_CM   = 6.3f; // desired gap when left-only
// const float TARGET_RIGHT_CM  = 6.3f; // desired gap when right-only
// const float FRONT_STOP_CM    = 7.0f; // pivot if closer than this
// const float FRONT_SLOW_CM    = 25.0f; // start slowing before stop
// const float WALL_PRESENT_CM  = 12.0f; // consider a wall "present" if < this
// const int   BACKUP_PWM        = -70;   // reverse speed
// const uint16_t BACKUP_MS      = 960;   // reverse time 220
// const uint16_t PIVOT_MS       = 480;   // spin time after backup
// const uint16_t NUDGE_MS       = 120;   // forward settle after pivot
// const int   PIVOT_PWM         = 80;    // pivot speed (±)

// const bool HAND_RULE_RIGHT = false; // Hand rule: set true for RIGHT-hand rule, false for LEFT-hand rule
// const bool HAND_RULE_LEFT =true;
// const float OPEN_CHECK_CM = WALL_PRESENT_CM;

// const uint16_t LOOP_DT_MS    = 30;

// static unsigned long ignoreTurnUntil = 0;
// const unsigned long TURN_IGNORE_MS = 300;  // 300 ms after a turn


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
//   bool leftPresent  = dL < WALL_PRESENT_CM;
//   bool rightPresent = dR < WALL_PRESENT_CM;
//   if (leftPresent && rightPresent) return MODE_CENTER;
//   if (leftPresent)  return MODE_LEFT;
//   if (rightPresent) return MODE_RIGHT;
//   // no walls detected: keep last known mode
//   return MODE_CENTER;
// }

// void wall_following_step(){
//   float dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
//   float dL = usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
//   float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
//   Serial.println(String(dL) + "," + String(dF) + "," + String(dR));

//     // Bridge line detection (CENTER 6 sensors solid)
//   {
//     static uint8_t hit=0;
//     uint8_t s = wf_readIRSensors();
//     // Middle 6 sensors = bits 1..6
//     uint8_t mid = (s >> 1) & 0b00111111;
//     int cnt=0; for(int i=0;i<6;i++) if (mid & (1<<i)) cnt++;

//     if (cnt >= 4) { if (hit < 3) hit++; } else { hit = 0; }
//     if (hit >= 3) {                 // 3 consecutive frames
//       extern volatile bool g_requestLineMode;

//       MotorStop();                  // Stop the motors
//       delay(3000);
//       MotorDrive(80,80);
//       delay(1000);
//       MotorStop(); 
//       g_requestLineMode = true;     // ask main to switch to LINE
//       return;                       // stop this wall step now
//     }
//   }

//   // new bridge line detection //Above one works, Use it if this one not working
//   // --- Approach/bridge detection by ANY MIX of black & white over ALL 8 sensors ---
//   // {
//   //   static uint8_t hit = 0;
//   //   uint8_t s = wf_readIRSensors();   // bit i = 1 → sensor i sees BLACK (your code is active-low)

//   //   // Count how many sensors currently see BLACK
//   //   uint8_t totalBlack = 0;
//   //   for (int i = 0; i < 8; i++) totalBlack += ((s >> i) & 0x01);

//   //   // MIX condition: not all white (0) and not all black (8)
//   //   bool mixed = (totalBlack >= 1 && totalBlack <= 7);

//   //   // Debounce: require N consecutive frames of "mixed"
//   //   const uint8_t REQUIRED = 3;         // tune 2–4 depending on loop rate
//   //   if (mixed) { if (hit < REQUIRED) hit++; } else { hit = 0; }

//   //   if (hit >= REQUIRED) {
//   //     extern volatile bool g_requestLineMode;
//   //     MotorStop();                  // Stop the motors
//   //     delay(3000);
//   //     MotorDrive(80,80);
//   //     delay(1000);
//   //     MotorStop(); 
//   //     g_requestLineMode = true;     // ask main to switch to LINE
//   //     hit = 0;                   // reset debounce
//   //     return;         
//   //   }
//   // }




//   // Front avoidance: pivot toward freer side
//   // if (dF < FRONT_STOP_CM){
//   //   bool turnLeft = (dL > dR);
//   //   if (turnLeft) MotorDrive(-80, 80); else MotorDrive(80, -80);
//   //   delay(480);
//   //   MotorDrive(80, 80);
//   //   delay(100);
//   //   return;
//   // }

//   // if (dF < FRONT_STOP_CM){
//   //   bool leftPresent  = (dL < WALL_PRESENT_CM);
//   //   bool rightPresent = (dR < WALL_PRESENT_CM);

//   //   if (leftPresent && rightPresent) {
//   //     // DEAD-END: back up to create space
//   //     MotorDrive(BACKUP_PWM, BACKUP_PWM);
//   //     delay(BACKUP_MS);
//   //   }

//   //   // Now pivot toward the freer side (larger distance)
//   //   bool turnLeft = (dL > dR); // if right side more open, this will be false -> pivot right
//   //   int l = turnLeft ? -PIVOT_PWM :  PIVOT_PWM;
//   //   int r = turnLeft ?  PIVOT_PWM : -PIVOT_PWM;
//   //   MotorDrive(l, r);
//   //   delay(PIVOT_MS);

//   //   // Small forward nudge to “lock” into the corridor
//   //   MotorDrive(80, 80);
//   //   delay(NUDGE_MS);
//   //   return;
//   // }

//   // --- Prefer Right Turn when Junction Detected (Right-hand rule) ---  //COMMENT THIS IF DIDNT WORK
//   // if (HAND_RULE_RIGHT) {
//   //   bool rightOpen = (dR >= OPEN_CHECK_CM);
//   //   bool frontOpen = (dF >= OPEN_CHECK_CM);

//   //   // If both right and front are open -> prefer turning right
//   //   if (rightOpen && frontOpen) {
//   //     MotorDrive(60, 60);
//   //     delay(800);
//   //     MotorDrive(PIVOT_PWM, -PIVOT_PWM); // pivot right
//   //     delay(PIVOT_MS);
//   //     MotorDrive(80, 80);
//   //     delay(NUDGE_MS);
//   //     return; // stop here after turning
//   //   }
//   // }

//   // nwest comment
// //   if (HAND_RULE_RIGHT) {
// //     bool rightOpen = (dR >= OPEN_CHECK_CM);
// //     bool frontOpen = (dF >= OPEN_CHECK_CM);

// //     // Check if we just turned: ignore temporarily
// //     if (millis() >= ignoreTurnUntil) {
// //         if (rightOpen && frontOpen) {
// //             MotorDrive(60, 60);
// //             delay(800);
// //             MotorDrive(PIVOT_PWM, -PIVOT_PWM); // pivot right
// //             delay(PIVOT_MS);
// //             MotorDrive(80, 80);
// //             delay(NUDGE_MS);

// //             ignoreTurnUntil = millis() + TURN_IGNORE_MS;  // set ignore window
// //             return;
// //         }
// //     }
// // }

// // nwest comment
// //   if (HAND_RULE_LEFT) {
// //     bool rightOpen = (dR >= OPEN_CHECK_CM);
// //     bool leftOpen = (dL >= OPEN_CHECK_CM);
// //     bool frontOpen = (dF >= OPEN_CHECK_CM);

// //     // Check if we just turned: ignore temporarily
// //     if (millis() >= ignoreTurnUntil) {
// //         if (leftOpen && frontOpen) {
// //             MotorDrive(60, 60);
// //             delay(800);
// //             MotorDrive(-PIVOT_PWM, PIVOT_PWM); // pivot leftt
// //             delay(PIVOT_MS);
// //             MotorDrive(80, 80);
// //             delay(NUDGE_MS);

// //             ignoreTurnUntil = millis() + TURN_IGNORE_MS;  // set ignore window
// //             return;
// //         }
// //     }
// // }


// // use this always
// //   if (dF < FRONT_STOP_CM){
// //     // Decide turn purely by hand rule & openings (no arcs)
// //     bool rightOpen = (dR >= OPEN_CHECK_CM);
// //     bool leftOpen  = (dL >= OPEN_CHECK_CM);

// //     // DEAD-END: nothing open → back up to create space (you already had this)
// //     if (!rightOpen && !leftOpen) {
// //       MotorDrive(BACKUP_PWM, BACKUP_PWM);
// //       delay(BACKUP_MS);
// //       // After backup, still use the hand rule for the pivot direction.
// //     }

// //     // Choose pivot direction deterministically:
// //     bool pivotLeft;
// //     if (HAND_RULE_RIGHT) {
// //       // Right-hand rule: prefer RIGHT if open, else LEFT
// //       pivotLeft = !rightOpen && leftOpen;   // turn left only if left is the only option
// //     } else {
// //       // Left-hand rule: prefer LEFT if open, else RIGHT
// //       pivotLeft = leftOpen || !rightOpen;   // turn left unless only right is open
// //     }

// //     // If both sides were open (T-junction), the above picks the rule side consistently.
// //     // If both sides were blocked (true dead-end), we pick the rule side after backup.

// //     int l =  pivotLeft ? -PIVOT_PWM :  PIVOT_PWM;
// //     int r =  pivotLeft ?  PIVOT_PWM : -PIVOT_PWM;
// //     MotorDrive(l, r);
// //     delay(PIVOT_MS);

// //     // Small forward nudge to settle into the new corridor
// //     MotorDrive(80, 80);
// //     delay(NUDGE_MS);
// //     return;
// //   }


// // --- Junction priority LEFT -> RIGHT -> FRONT ---
//   if (dF >= FRONT_STOP_CM) {   // only if front is not too close
//       bool leftOpen  = (dL >= OPEN_CHECK_CM);
//       bool rightOpen = (dR >= OPEN_CHECK_CM);
//       bool frontOpen = (dF >= OPEN_CHECK_CM);

//       // Debugging sensor readings and open checks
//       Serial.print("dL: "); Serial.print(dL); Serial.print(" cm, ");
//       Serial.print("dR: "); Serial.print(dR); Serial.print(" cm, ");
//       Serial.print("dF: "); Serial.print(dF); Serial.println(" cm");

//       Serial.print("leftOpen: "); Serial.print(leftOpen ? "true" : "false");
//       Serial.print(", rightOpen: "); Serial.print(rightOpen ? "true" : "false");
//       Serial.print(", frontOpen: "); Serial.println(frontOpen ? "true" : "false");

//       // Ignore if we just turned
//       if (millis() >= ignoreTurnUntil) {
//           if (leftOpen) {
//               // Priority 1: LEFT
//               Serial.println("Turning LEFT");
//               MotorDrive(60, 60);
//               delay(750);
//               MotorDrive(-PIVOT_PWM, PIVOT_PWM); // pivot left
//               delay(PIVOT_MS);
//               MotorDrive(80, 80);
//               delay(NUDGE_MS);
//               ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//               return;
//           } 
//           else if (rightOpen) {
//               // Priority 2: RIGHT
//               Serial.println("Turning RIGHT");
//               MotorDrive(60, 60);
//               delay(750);
//               MotorDrive(PIVOT_PWM, -PIVOT_PWM); // pivot right
//               delay(PIVOT_MS);
//               MotorDrive(80, 80);
//               delay(NUDGE_MS);
//               ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//               return;
//           }
//           // Priority 3: FRONT → do nothing, just continue straight
//       }
//   }


//   if (dF < FRONT_STOP_CM){
//       bool rightOpen = (dR >= OPEN_CHECK_CM);
//       bool leftOpen  = (dL >= OPEN_CHECK_CM);

//       // DEAD-END: nothing open → back up to create space
//       if (!rightOpen && !leftOpen) {
//         // MotorDrive(BACKUP_PWM, BACKUP_PWM);
//         // delay(BACKUP_MS);
//         MotorDrive(BACKUP_PWM, BACKUP_PWM);
//         delay(220);
//         MotorDrive(80,-80);
//         delay(960);
//         MotorDrive(80,80);
//         delay(400);
//         // still use hand-rule after backup
//       }

//       // Choose pivot side deterministically (LEFT priority)
//       bool pivotLeft = leftOpen || !rightOpen;

//       int l =  pivotLeft ? -PIVOT_PWM :  PIVOT_PWM;
//       int r =  pivotLeft ?  PIVOT_PWM : -PIVOT_PWM;
//       MotorDrive(l, r);
//       delay(PIVOT_MS);

//       // Small forward nudge
//       MotorDrive(80, 80);
//       delay(NUDGE_MS);
//       return;
//   }


//   // Speed taper if approaching a front wall
//   int base = BASE_PWM;
//   if (dF < FRONT_SLOW_CM){
//     int reduce = (int)((FRONT_SLOW_CM - dF) * 3.0f);
//     base = max(BASE_PWM_MIN, BASE_PWM - reduce);
//   }

//   // Choose mode and compute steering
//   static FollowMode lastMode = MODE_CENTER;
//   FollowMode mode = decideMode(dL, dR);
//   bool leftPresent  = dL < WALL_PRESENT_CM;
//   bool rightPresent = dR < WALL_PRESENT_CM;
//   if (!leftPresent && !rightPresent) mode = lastMode;  // hysteresis when both vanish
//   lastMode = mode;

//   int steer = 0;
//   if (mode == MODE_CENTER && leftPresent && rightPresent){
//     float err = (dL - dR);
//     steer = (int)(KP_CENTER * err);
//   } else if (mode == MODE_LEFT && leftPresent){
//     float err = (dL - TARGET_LEFT_CM);    // too far from left => steer left
//     steer = (int)(KP_SIDE * err);
//   } else if (mode == MODE_RIGHT && rightPresent){
//     float err = (TARGET_RIGHT_CM - dR);    // too far from right => steer right
//     steer = (int)(KP_SIDE * err);
//   } else {
//     steer = 0; // glide straight if nothing reliable
//   }

//   steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
//   int leftPWM  = base - steer;
//   int rightPWM = base + steer;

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


//   pinMode(LED_BUILTIN, OUTPUT);
//   for (int i=0;i<2;i++){ digitalWrite(LED_BUILTIN, HIGH); delay(120);
//                          digitalWrite(LED_BUILTIN, LOW);  delay(120); }

//   // === 🔹 Pre-orientation forward motion ===
//   // MotorDrive(80, 80);      // go straight
//   // delay(700);              // about 0.7 s (tune depending on your robot)
//   // MotorStop();
//   // delay(200);              // short pause to stabilize

//   #if DEBUG
//     Serial.begin(9600);
//   #endif
// }

// /*void loop(){
//   wallFollowStep();
//   delay(LOOP_DT_MS);
// }*/








// *************************************************************




#include <Arduino.h>
#include "../include/modes.h"
#include "../include/config.h"   

//Minimal IR support for bridge detection (wall mode)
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
const int   BASE_PWM_MIN     = 55;    // min speed when slowing
const float KP_SIDE          = 7.0f;  // gain when following single wall
const float KP_CENTER        = 6.0f;  // gain when centering (dR - dL)
const int   MAX_STEER_PWM    = 50;    // steering clamp
const float TARGET_LEFT_CM   = 6.3f; // desired gap when left-only
const float TARGET_RIGHT_CM  = 6.3f; // desired gap when right-only
const float FRONT_STOP_CM    = 7.0f; // pivot if closer than this
const float FRONT_SLOW_CM    = 25.0f; // start slowing before stop
const float WALL_PRESENT_CM  = 15.0f; // consider a wall "present" if < this
const int   BACKUP_PWM        = -70;   // reverse speed
// const uint16_t BACKUP_MS      = 400;   // reverse time
const uint16_t BACKUP_MS      = 960;   // reverse time
const uint16_t PIVOT_MS       = 480;   // spin time after backup (prev 480)
const uint16_t NUDGE_MS       = 100;   // forward settle after pivot (prev 120)
const int   PIVOT_PWM         = 80;    // pivot speed (±)


const float WALL_FOLLOW_CM   = 25.0f;

const bool HAND_RULE_RIGHT = false; // Hand rule: set true for RIGHT-hand rule, false for LEFT-hand rule
const bool HAND_RULE_LEFT = true;
const float OPEN_CHECK_CM = WALL_PRESENT_CM;

const uint16_t LOOP_DT_MS    = 30;

static unsigned long ignoreTurnUntil = 0;
const unsigned long TURN_IGNORE_MS = 300;  // 300 ms after a turn


static unsigned long startTime = 0;
const unsigned long STARTUP_FORWARD_TIME = 1000;  // Go forward for 2 seconds after startup
static bool startupComplete = false;

// unsigned long startTime = millis();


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
  unsigned long dur = pulseIn(echo, HIGH, 30000UL);
  if (dur == 0) return 400.0f;
  return dur / 58.2f;
}

// Get ultrasonic readings
float usReadCM(uint8_t trig, uint8_t echo){
  return usPulseCM(trig, echo); 
}

// Behavior 
enum FollowMode { MODE_CENTER, MODE_LEFT, MODE_RIGHT };

// FollowMode decideMode(float dL, float dR){
//   bool leftPresent  = dL < WALL_PRESENT_CM;
//   bool rightPresent = dR < WALL_PRESENT_CM;
//   if (leftPresent && rightPresent) return MODE_CENTER;
//   if (leftPresent)  return MODE_LEFT;
//   if (rightPresent) return MODE_RIGHT;
//   // no walls detected: keep last known mode
//   return MODE_CENTER;
// }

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


void wall_following_step(){
  float dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  float dL = usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
  float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
  Serial.println(String(dL) + "," + String(dF) + "," + String(dR));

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
    if (millis() - startTime > 5000) {
      static uint8_t hit = 0;
      uint8_t s = wf_readIRSensors();
      uint8_t totalBlack = 0;
      for (int i = 0; i < 8; i++) totalBlack += ((s >> i) & 0x01);
      bool mixed = (totalBlack >= 1 && totalBlack <= 7);
      const uint8_t REQUIRED = 3;
      if (mixed) { if (hit < REQUIRED) hit++; } else { hit = 0; }

      if (hit >= REQUIRED) {
        extern volatile bool g_requestLineMode;
        MotorStop();
        delay(3000);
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
      // Left-hand rule: priority order is LEFT > FORWARD > RIGHT
      if (leftOpen && frontOpen) {
        // Both left and front open - choose LEFT (hand rule priority)
        MotorDrive(60, 60);
        delay(800);
        MotorDrive(-PIVOT_PWM, +PIVOT_PWM); // pivot left
        delay(520); 
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      } else if (rightOpen && frontOpen && !leftOpen) {
        // Right and front open, but left blocked - choose RIGHT (since can't go left)
        MotorDrive(60, 60);
        delay(800);
        MotorDrive(+PIVOT_PWM, -PIVOT_PWM); // pivot right
        delay(PIVOT_MS);
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      }
      // If only front is open, continue straight (no turn needed)
      
    } else if (HAND_RULE_RIGHT) {
      // Right-hand rule: priority order is RIGHT > FORWARD > LEFT
      if (rightOpen && frontOpen) {
        // Both right and front open - choose RIGHT (hand rule priority)
        MotorDrive(60, 60);
        delay(800);
        MotorDrive(+PIVOT_PWM, -PIVOT_PWM); // pivot right
        delay(PIVOT_MS);
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      } else if (leftOpen && frontOpen && !rightOpen) {
        // Left and front open, but right blocked - choose LEFT (since can't go right)
        MotorDrive(60, 60);
        delay(800);
        MotorDrive(-PIVOT_PWM, +PIVOT_PWM); // pivot left
        delay(520);  //PIVOT_MS-480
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
      MotorDrive(80, -80); // pivot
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

    int l = pivotLeft ? -PIVOT_PWM : PIVOT_PWM;
    int r = pivotLeft ? PIVOT_PWM : -PIVOT_PWM;
    MotorDrive(l, r);
    delay(PIVOT_MS);

    MotorDrive(80, 80);
    delay(NUDGE_MS);
    ignoreTurnUntil = millis() + TURN_IGNORE_MS;
    return;
  }



  
  // =======================
  // --- TURNING LOGIC END
  // =======================



  // Speed taper if approaching a front wall
  int base = BASE_PWM;
  if (dF < FRONT_SLOW_CM){
    int reduce = (int)((FRONT_SLOW_CM - dF) * 3.0f);
    base = max(BASE_PWM_MIN, BASE_PWM - reduce);
  }

  // Choose mode and compute steering
  // static FollowMode lastMode = MODE_CENTER;
  // FollowMode mode = decideMode(dL, dR);
  // bool leftPresent  = dL < WALL_PRESENT_CM;
  // bool rightPresent = dR < WALL_PRESENT_CM;
  // if (!leftPresent && !rightPresent) mode = lastMode;  // hysteresis when both vanish
  // lastMode = mode;

  // int steer = 0;
  // if (mode == MODE_CENTER && leftPresent && rightPresent){
  //   float err = (dL - dR);
  //   steer = (int)(KP_CENTER * err);
  // } else if (mode == MODE_LEFT && leftPresent){
  //   float err = (dL - TARGET_LEFT_CM);    // too far from left => steer left
  //   steer = (int)(KP_SIDE * err);
  // } else if (mode == MODE_RIGHT && rightPresent){
  //   float err = (TARGET_RIGHT_CM - dR);    // too far from right => steer right
  //   steer = (int)(KP_SIDE * err);
  // } else {
  //   steer = 0; // glide straight if nothing reliable
  // }

  // steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
  // int leftPWM  = base - steer;
  // int rightPWM = base + steer;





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
  
  if (mode == MODE_CENTER && leftPresent && rightPresent){
    // Both walls present - center between them
    float err = (dL - dR);  // Positive = closer to right, negative = closer to left
    steer = (int)(KP_CENTER * err);
    
  } else if (mode == MODE_LEFT && leftFollow){
    // Left wall following - maintain target distance
    float err = (dL - TARGET_LEFT_CM);  // Positive = too far, negative = too close
    steer = -(int)(KP_SIDE * err);      // Negative steer = turn left toward wall
    
  } else if (mode == MODE_RIGHT && rightFollow){
    // Right wall following - maintain target distance  
    float err = (TARGET_RIGHT_CM - dR); // Positive = too far, negative = too close
    steer = (int)(KP_SIDE * err);       // Positive steer = turn right toward wall
    
  } else {
    steer = 0; // No reliable wall - go straight
  }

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
}

void wall_following_setup(){
  MotorInit();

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

/*void loop(){
  wallFollowStep();
  delay(LOOP_DT_MS);
}*/