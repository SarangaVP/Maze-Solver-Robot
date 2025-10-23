// #include <Arduino.h>
// #include "../include/modes.h"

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
// const uint16_t LOOP_DT_MS    = 30;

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

//   // Front avoidance: pivot toward freer side
//   if (dF < FRONT_STOP_CM){
//     bool turnLeft = (dL > dR);
//     if (turnLeft) MotorDrive(-80, 80); else MotorDrive(80, -80);
//     delay(480);
//     MotorDrive(80, 80);
//     delay(100);
//     return;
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


#define INITIAL_MODE   MODE_WALL_FOLLOW

// --- NEW: Mode Switching ---
#define MODE_BUTTON_PIN 2 // Connect a pushbutton between Pin 2 and GND

RobotMode currentMode = INITIAL_MODE; // Start in wall-following mode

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
const float JUNCTION_OPEN_CM          = 20.0f; // Min distance to consider a path "open"
const int   FORWARD_INTO_JUNCTION_MS  = 150;   // Milliseconds to drive forward before turning
//
const int   BASE_PWM         = 70;   // nominal forward speed
const int   BASE_PWM_MIN     = 55;   // min speed when slowing
const float KP_SIDE          = 7.0f; // gain when following single wall
const float KP_CENTER        = 6.0f; // gain when centering (dR - dL)
const int   MAX_STEER_PWM    = 50;   // steering clamp
const float TARGET_LEFT_CM   = 6.3f; // desired gap when left-only
const float TARGET_RIGHT_CM  = 6.3f; // desired gap when right-only
const float FRONT_STOP_CM    = 7.0f; // pivot if closer than this
const float FRONT_SLOW_CM    = 25.0f; // start slowing before stop
const float WALL_PRESENT_CM  = 12.0f; // consider a wall "present" if < this
const uint16_t LOOP_DT_MS    = 30;

// For debug printing (set to 1 to enable)
#define DEBUG 1 // Enabled to see mode switching messages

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

FollowMode decideMode(float dL, float dR){
  bool leftPresent  = dL < WALL_PRESENT_CM;
  bool rightPresent = dR < WALL_PRESENT_CM;
  if (leftPresent && rightPresent) return MODE_CENTER;
  if (leftPresent)  return MODE_LEFT;
  if (rightPresent) return MODE_RIGHT;
  return MODE_CENTER; // Default if no walls detected
}

void wall_following_step(){
  float dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  float dL = usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
  float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

  // Front avoidance: pivot toward freer side
  if (dF < FRONT_STOP_CM){
    bool turnLeft = (dL > dR);
    if (turnLeft) MotorDrive(-80, 80); else MotorDrive(80, -80);
    delay(480);
    MotorDrive(80, 80);
    delay(100);
    return;
  }

  // Speed taper if approaching a front wall
  int base = BASE_PWM;
  if (dF < FRONT_SLOW_CM){
    int reduce = (int)((FRONT_SLOW_CM - dF) * 3.0f);
    base = max(BASE_PWM_MIN, BASE_PWM - reduce);
  }

  // Choose mode and compute steering
  static FollowMode lastMode = MODE_CENTER;
  FollowMode mode = decideMode(dL, dR);
  bool leftPresent  = dL < WALL_PRESENT_CM;
  bool rightPresent = dR < WALL_PRESENT_CM;
  if (!leftPresent && !rightPresent) mode = lastMode;
  lastMode = mode;

  int steer = 0;
  if (mode == MODE_CENTER && leftPresent && rightPresent){
    float err = (dL - dR);
    steer = (int)(KP_CENTER * err);
  } else if (mode == MODE_LEFT && leftPresent){
    float err = (dL - TARGET_LEFT_CM);
    steer = (int)(KP_SIDE * err);
  } else if (mode == MODE_RIGHT && rightPresent){
    float err = (TARGET_RIGHT_CM - dR);
    steer = (int)(KP_SIDE * err);
  } else {
    steer = 0;
  }

  steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
  int leftPWM  = base - steer;
  int rightPWM = base + steer;

  MotorDrive(leftPWM, rightPWM);
}

// void wall_following_setup(){
//   MotorInit();

//   pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
//   pinMode(US_LEFT_TRIG_PIN,  OUTPUT); pinMode(US_LEFT_ECHO_PIN,  INPUT);
//   pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);

//   pinMode(LED_BUILTIN, OUTPUT);
//   for (int i=0;i<2;i++){ digitalWrite(LED_BUILTIN, HIGH); delay(120);
//                          digitalWrite(LED_BUILTIN, LOW);  delay(120); }

//   #if DEBUG
//     Serial.begin(9600);
//   #endif
// }


// ===================================================================
//               --- MAZE SOLVING LOGIC GOES HERE ---
// ===================================================================

  /*
   * This function is called repeatedly when the robot is in MAZE_SOLVE mode.
   *
   * ALGORITHM SUGGESTION: LEFT-HAND RULE
   * 1. Check for an opening on your LEFT.
   *    - If YES: Drive forward slightly, then execute a 90-degree left turn.
   *
   * 2. If NO left turn, check if you can go FORWARD.
   *    - If YES: Continue driving forward (you can use wall-following logic to stay centered).
   *
   * 3. If NO left and NO forward, check for an opening on your RIGHT.
   *    - If YES: Execute a 90-degree right turn.
   *
   * 4. If NO path is available, you are in a DEAD END.
   *    - Execute a 180-degree turn.
   *
   * You can reuse helper functions like usReadCM() and MotorDrive().
  */

  // Example: Print sensor data to help with development.
void maze_solving_step() {
  // 1. Get the latest sensor readings
  float dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  float dL = usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
  float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

  // --- Left-Hand Rule Priority Logic ---

  // PRIORITY 1: Is there an opening to the left?
  if (dL > JUNCTION_OPEN_CM) {
    #if DEBUG
      Serial.println("ACTION: Found Left Opening. Turning Left.");
    #endif
    // Drive forward a bit to align with the junction center
    MotorDrive(BASE_PWM, BASE_PWM);
    delay(FORWARD_INTO_JUNCTION_MS);

    // *** REUSE existing left turn logic ***
    MotorDrive(-80, 80);
    delay(480);
    MotorDrive(80, 80);
    delay(100);
    return; // Done for this cycle
  }
  // PRIORITY 2: If not, is the path forward clear?
  else if (dF > FRONT_STOP_CM) {
    #if DEBUG
      Serial.println("ACTION: Going Straight (Following Right Wall)");
    #endif
    // To follow the Left-Hand Rule, we "go straight" by following the RIGHT wall.
    // This keeps our left side open to find the next junction.
    float err = (TARGET_RIGHT_CM - dR);
    int steer = (int)(KP_SIDE * err);
    steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);

    // Reuse the speed tapering logic for smooth approach
    int base = BASE_PWM;
    if (dF < FRONT_SLOW_CM){
      int reduce = (int)((FRONT_SLOW_CM - dF) * 3.0f);
      base = max(BASE_PWM_MIN, BASE_PWM - reduce);
    }
    
    MotorDrive(base - steer, base + steer);
  }
  // PRIORITY 3: If left and front are blocked, we must turn right.
  else {
    #if DEBUG
      Serial.println("ACTION: Forced Right Turn / Dead End");
    #endif
    // *** REUSE existing right turn logic ***
    MotorDrive(80, -80);
    delay(480);
    MotorDrive(80, 80);
    delay(100);
  }

// ===================================================================


  MotorStop();

}

// ===================================================================


void wall_following_setup(){
  MotorInit();

  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN,  OUTPUT); pinMode(US_LEFT_ECHO_PIN,  INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);

  // Setup mode-switching button and LED
  pinMode(MODE_BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW); // Start with LED off (Wall Following Mode)

  #if DEBUG
    Serial.begin(9600);
    Serial.println("Robot Initialized. Starting in WALL FOLLOWING mode.");
  #endif

  // Startup blink
  for (int i=0;i<3;i++){
    digitalWrite(LED_BUILTIN, HIGH); delay(100);
    digitalWrite(LED_BUILTIN, LOW);  delay(100);
  }
}

// void loop(){
//   // --- Check for a mode switch request ---
//   if (digitalRead(MODE_BUTTON_PIN) == LOW) {
//     delay(50); // Simple debounce

//     // Toggle the current mode
//     if (currentMode == MODE_WALL_FOLLOW) {
//       currentMode = MODE_MAZE_SOLVE;
//       digitalWrite(LED_BUILTIN, HIGH); // Turn LED ON for Maze Solving
//       #if DEBUG
//         Serial.println("\n---> Switched to MAZE SOLVING mode <---");
//       #endif
//     } else {
//       currentMode = MODE_WALL_FOLLOW;
//       digitalWrite(LED_BUILTIN, LOW); // Turn LED OFF for Wall Following
//       #if DEBUG
//         Serial.println("\n---> Switched to WALL FOLLOWING mode <---");
//       #endif
//     }
//     MotorStop(); // Stop motors during mode transition
//     delay(1000); // Pause to prevent rapid switching and allow user to release
//   }

//   // --- Execute the logic for the current mode ---
//   if (currentMode == MODE_WALL_FOLLOW) {
//     wall_following_step();
//   } else { // currentMode == MODE_MAZE_SOLVE
//     maze_solving_step();
//   }

//   delay(LOOP_DT_MS); // Maintain a consistent loop rate
// }

