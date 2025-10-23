// This is wall following code and line following code is unber src/line_following.cpp
/*
#include <Arduino.h>
#include "../include/modes.h"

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
const float WALL_PRESENT_CM  = 12.0f; // consider a wall "present" if < this
const uint16_t LOOP_DT_MS    = 30;

// For debug printing (set to 1 to enable)
#define DEBUG 0

// Motor helpers
void motorInit(){
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  pinMode(L_EN, OUTPUT);   pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH);  // enable drivers
  digitalWrite(R_EN, HIGH);
}

inline void driveLeftMotor(int pwm){
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0){ analogWrite(L_RPWM, pwm); analogWrite(L_LPWM, 0); }
  else         { analogWrite(L_RPWM, 0);   analogWrite(L_LPWM, -pwm); }
}

inline void driveRightMotor(int pwm){
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0){ analogWrite(R_RPWM, pwm); analogWrite(R_LPWM, 0); }
  else         { analogWrite(R_RPWM, 0);   analogWrite(R_LPWM, -pwm); }
}

inline void motorDrive(int leftPWM, int rightPWM){
  driveLeftMotor(leftPWM);
  driveRightMotor(rightPWM);
}

inline void motorStop(){ motorDrive(0,0); }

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
  // no walls detected: keep last known mode
  return MODE_CENTER;
}

void wallFollowStep(){
  float dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  float dL = usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
  float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
  Serial.println(String(dL) + "," + String(dF) + "," + String(dR));

  // Front avoidance: pivot toward freer side
  if (dF < FRONT_STOP_CM){
    bool turnLeft = (dL > dR);
    if (turnLeft) motorDrive(-80, 80); else motorDrive(80, -80);
    delay(480);
    motorDrive(80, 80);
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
  if (!leftPresent && !rightPresent) mode = lastMode;  // hysteresis when both vanish
  lastMode = mode;

  int steer = 0;
  if (mode == MODE_CENTER && leftPresent && rightPresent){
    float err = (dL - dR);
    steer = (int)(KP_CENTER * err);
  } else if (mode == MODE_LEFT && leftPresent){
    float err = (dL - TARGET_LEFT_CM);    // too far from left => steer left
    steer = (int)(KP_SIDE * err);
  } else if (mode == MODE_RIGHT && rightPresent){
    float err = (TARGET_RIGHT_CM - dR);    // too far from right => steer right
    steer = (int)(KP_SIDE * err);
  } else {
    steer = 0; // glide straight if nothing reliable
  }

  steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
  int leftPWM  = base - steer;
  int rightPWM = base + steer;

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

  motorDrive(leftPWM, rightPWM);
}

void setup(){
  motorInit();

  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN,  OUTPUT); pinMode(US_LEFT_ECHO_PIN,  INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);

  pinMode(LED_BUILTIN, OUTPUT);
  for (int i=0;i<2;i++){ digitalWrite(LED_BUILTIN, HIGH); delay(120);
                         digitalWrite(LED_BUILTIN, LOW);  delay(120); }

  #if DEBUG
    Serial.begin(9600);
  #endif
}

void loop(){
  wallFollowStep();
  delay(LOOP_DT_MS);
}*/

// #include <Arduino.h>
// #include "../include/config.h"
// #include "../include/modes.h"

// // Mode select pin
// constexpr uint8_t MODE_PIN = 31;   // HIGH -> line follow, LOW -> wall follow

// enum class Mode { LINE, WALL };
// Mode currentMode;
// Mode lastMode;

// unsigned long lastCheck = 0;
// const unsigned long debounceMs = 50;

// Mode readModePin() {
//   int s = digitalRead(MODE_PIN);
//   return (s == HIGH) ? Mode::LINE : Mode::WALL;
// }

// void switchTo(Mode m) {
//   if (m == Mode::LINE) {
//     line_following_setup();
//     Serial.println(F("[MODE] Line Following"));
//   } else {
//     wall_following_setup();
//     Serial.println(F("[MODE] Wall Following"));
//   }
//   currentMode = m;
// }

// void setup() {
//   Serial.begin(115200);

//   pinMode(MODE_PIN, INPUT_PULLUP); // or INPUT depending on your wiring

//   // optional: motor enable pins common to both modules
//   // pinMode(L_EN, OUTPUT); pinMode(R_EN, OUTPUT); digitalWrite(L_EN, HIGH); digitalWrite(R_EN, HIGH);

//   currentMode = readModePin();
//   lastMode    = currentMode;
//   switchTo(currentMode);
// }

// void loop() {
//   // live mode switch with debounce
//   if (millis() - lastCheck > debounceMs) {
//     lastCheck = millis();
//     Mode m = readModePin();
//     if (m != lastMode) {
//       switchTo(m);
//       lastMode = m;
//     }
//   }

//   // run one step of the active controller
//   if (currentMode == Mode::LINE) {
//     line_following_step();
//   } else {
//     wall_following_step();
//   }
// }



#include <Arduino.h>
#include "../include/config.h"
#include "../include/modes.h"

// --- Function prototypes for functions defined in other files ---
void wall_following_setup();
void wall_following_step();
void maze_solving_step();
// void line_following_setup(); // line following is now commented out
// void line_following_step();  // line following is now commented out


// Mode select pin
// HIGH -> Maze Solving Mode, LOW -> Wall Following Mode
constexpr uint8_t MODE_PIN = 31;

// --- OLD MODE DEFINITION (Now handled by modes.h) ---
// enum class Mode { LINE, WALL };
// Mode currentMode;
// Mode lastMode;

// --- NEW STATE VARIABLE for debouncing ---
// 'currentMode' is now a global variable defined elsewhere.
// 'lastMode' is needed here to detect a change on the pin.
RobotMode lastMode;


unsigned long lastCheck = 0;
const unsigned long debounceMs = 50;

// This function now returns the correct RobotMode type
RobotMode readModePin() {
  int s = digitalRead(MODE_PIN);
  // Returns MODE_MAZE_SOLVE for HIGH, and MODE_WALL_FOLLOW for LOW
  return (s == HIGH) ? MODE_MAZE_SOLVE : MODE_WALL_FOLLOW;
}

// This function now accepts the correct RobotMode type
void switchTo(RobotMode m) {
  // Check which mode to switch to
  if (m == MODE_MAZE_SOLVE) {
    // --- The line following part is commented out ---
    // line_following_setup();
    // Serial.println(F("[MODE] Line Following"));

    // --- Maze Solving part is added ---
    // The maze solver uses the same hardware, so wall_following_setup() is sufficient
    // to initialize motors and sensors.
    wall_following_setup();
    Serial.println(F("[MODE] Switched to MAZE SOLVING"));

  } else { // m == MODE_WALL_FOLLOW
    wall_following_setup();
    Serial.println(F("[MODE] Switched to WALL FOLLOWING"));
  }
  
  // Set the global current mode
  currentMode = m;
}

void setup() {
  Serial.begin(115200);

  pinMode(MODE_PIN, INPUT_PULLUP); // Use INPUT_PULLUP, pin will be LOW when grounded.

  // The global 'currentMode' is now initialized here, based on the switch
  currentMode = readModePin();
  lastMode    = currentMode; // Sync lastMode with the initial state
  switchTo(currentMode);   // Call the setup function for the initial mode
}

void loop() {
  // live mode switch with debounce
  if (millis() - lastCheck > debounceMs) {
    lastCheck = millis();
    RobotMode m = readModePin();
    
    // Check if the switch position has changed
    if (m != lastMode) {
      switchTo(m);  // Switch to the new mode
      lastMode = m; // Update lastMode to the new state
    }
  }

  // run one step of the active controller
  if (currentMode == MODE_MAZE_SOLVE) {
    // --- The line following part is commented out ---
    // line_following_step();

    // --- Maze Solving part is added ---
    maze_solving_step();

  } else { // currentMode == MODE_WALL_FOLLOW
    wall_following_step();
  }
}