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



//mc

// #include <Arduino.h>
// // Assuming these headers provide necessary pin definitions and external variables
// #include "../include/modes.h" 
// #include "../include/config.h"  

// // --- 1. MAZE AND ROBOT CONSTANTS & STATE ---

// // Maze Geometry 944
// #define GRID_SIZE 5
// #define TARGET_X  2 // Center cell in a 9x9 maze
// #define TARGET_Y  2 

// // Direction Enums (Clockwise)
// enum CardinalDirection {
//     N = 0,
//     E = 1,
//     S = 2,
//     W = 3
// };

// // Wall Bitmasks (Flags used to store which walls are present)
// #define WALL_N (1 << N)
// #define WALL_E (1 << E)
// #define WALL_S (1 << S)
// #define WALL_W (1 << W)

// // --- MOVEMENT TUNING CONSTANTS (Your Calibrated Values) ---
// const int   BASE_PWM         = 70;
// const int   BASE_PWM_MIN     = 55;
// const float KP_SIDE          = 2.0f;
// const float KP_CENTER        = 6.0f;
// const int   MAX_STEER_PWM    = 50;
// const float TARGET_LEFT_CM   = 6.3f;
// const float TARGET_RIGHT_CM  = 6.3f;
// const float FRONT_STOP_CM    = 7.0f;
// const float FRONT_SLOW_CM    = 25.0f;
// const float WALL_PRESENT_CM  = 15.0f;
// const float WALL_FOLLOW_CM   = 25.0f;
// const uint16_t LOOP_DT_MS    = 30;
// const int   PIVOT_PWM         = 80;
// const uint16_t NUDGE_MS       = 80;
// const unsigned long TURN_IGNORE_MS = 300; 

// // Encoder Calibration (MUST BE TUNED for 9x9 maze and cell size!)
// const long ENCODER_COUNTS_PER_CELL = 525L;  // <--- TUNE THIS!
// const long ENCODER_COUNTS_PER_90_DEG_LEFT = 265L;
// const long ENCODER_COUNTS_PER_90_DEG_RIGHT = 245L;

// // Ultrasonic pins
// #define US_FRONT_TRIG_PIN   46
// #define US_FRONT_ECHO_PIN   47
// #define US_LEFT_TRIG_PIN    42
// #define US_LEFT_ECHO_PIN    43
// #define US_RIGHT_TRIG_PIN   44
// #define US_RIGHT_ECHO_PIN   45

// // PWM pins
// const uint8_t L_RPWM = 5;  
// const uint8_t L_LPWM = 6;  
// const uint8_t R_RPWM = 9;  
// const uint8_t R_LPWM = 10;  
// const uint8_t L_EN = 7;    
// const uint8_t R_EN = 8;    


// // --- GLOBAL ROBOT AND MAP STATE ---
// int robotX = 0;
// int robotY = 0;
// CardinalDirection currentDirection = N;

// byte gridWalls[GRID_SIZE][GRID_SIZE]; // Map of known walls
// int  cellDist[GRID_SIZE][GRID_SIZE];  // Map of shortest distances

// CardinalDirection finalPath[GRID_SIZE * GRID_SIZE]; // Storage for the final, fast path
// int pathLength = 0;
// int pathStepIndex = 0;

// bool explorationComplete = false; // Flag to switch to final run


// // --- 2. ENCODER AND MOTOR PRIMITIVES (Your existing helpers) ---

// // Encoder Infrastructure (Assumes LEFT_ENC_A_PIN and RIGHT_ENC_A_PIN are defined in config.h)
// volatile long leftEncoderCount = 0;
// volatile long rightEncoderCount = 0;

// void isr_left_encoder() { leftEncoderCount++; }
// void isr_right_encoder() { rightEncoderCount++; }

// void EncoderInit() {
//   attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN), isr_left_encoder, CHANGE);
//   attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), isr_right_encoder, CHANGE);
// }

// long getLeftEncoderCount() { return leftEncoderCount; }
// long getRightEncoderCount() { return rightEncoderCount; }

// void resetEncoders() {
//   noInterrupts();
//   leftEncoderCount = 0;
//   rightEncoderCount = 0;
//   interrupts();
// }

// // Motor Helpers
// void MotorInit(){
//   pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
//   pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
//   pinMode(L_EN, OUTPUT);   pinMode(R_EN, OUTPUT);
//   digitalWrite(L_EN, HIGH);  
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

// float usReadCM(uint8_t trig, uint8_t echo){
//   return usPulseCM(trig, echo); 
// }

// struct SensorReadings { float dF, dL, dR; };

// SensorReadings getAveragedSensorReadings() {
//   const int NUM_SAMPLES = 3;
//   float sumF = 0, sumL = 0, sumR = 0;
  
//   for (int i = 0; i < NUM_SAMPLES; i++) {
//     sumF += usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
//     sumL += usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
//     sumR += usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
//     if (i < NUM_SAMPLES - 1) delay(5);
//   }
  
//   return {sumF / NUM_SAMPLES, sumL / NUM_SAMPLES, sumR / NUM_SAMPLES};
// }

// // Direction Determination Helper
// enum FollowMode { MODE_CENTER, MODE_LEFT, MODE_RIGHT, MODE_NONE };

// FollowMode decideMode(float dL, float dR){
//   bool leftPresent  = dL < WALL_PRESENT_CM;   
//   bool rightPresent = dR < WALL_PRESENT_CM;   
//   bool leftFollow   = dL < WALL_FOLLOW_CM;    
//   bool rightFollow  = dR < WALL_FOLLOW_CM;    
  
//   if (leftPresent && rightPresent) return MODE_CENTER;
//   if (leftFollow)  return MODE_LEFT;
//   if (rightFollow) return MODE_RIGHT;
//   return MODE_NONE;
// }

// // Encoder-based 90-degree pivot
// void Pivot90(bool pivotLeft) {
//   MotorStop();
//   resetEncoders();

//   int lPWM = pivotLeft ? -PIVOT_PWM : PIVOT_PWM; 
//   int rPWM = pivotLeft ? PIVOT_PWM : -PIVOT_PWM; 

//   MotorDrive(lPWM, rPWM);
  
//   long targetCounts = pivotLeft ? ENCODER_COUNTS_PER_90_DEG_LEFT : ENCODER_COUNTS_PER_90_DEG_RIGHT;
  
//   while (true) {
//     long cL = labs(getLeftEncoderCount());
//     long cR = labs(getRightEncoderCount());
//     long avg = (cL + cR) >> 1;

//     if (avg >= targetCounts) break; 
//     delayMicroseconds(700);
//   }
//   MotorStop();
//   delay(NUDGE_MS);
//   resetEncoders();
// }

// /**
//  * @brief Moves the robot forward exactly one cell while wall-following.
//  * This is the replacement for the Hand-Rule's time-based forward movement.
//  */
// void moveOneCell() {
//     resetEncoders();
//     static FollowMode lastMode = MODE_NONE;

//     while (true) {
//         long avgCounts = (labs(getLeftEncoderCount()) + labs(getRightEncoderCount())) / 2;
//         if (avgCounts >= ENCODER_COUNTS_PER_CELL) {
//             break; // Finished one cell!
//         }

//         SensorReadings readings = getAveragedSensorReadings();
//         float dF = readings.dF;
//         float dL = readings.dL;
//         float dR = readings.dR;

//         // Safety Stop
//         if (dF < FRONT_STOP_CM) break; 

//         // Speed Taper
//         int base = BASE_PWM;
//         if (dF < FRONT_SLOW_CM){
//             int reduce = (int)((FRONT_SLOW_CM - dF) * 3.0f);
//             base = max(BASE_PWM_MIN, BASE_PWM - reduce);
//         }

//         // PID Steering Logic
//         FollowMode mode = decideMode(dL, dR);
//         bool leftFollow   = dL < WALL_FOLLOW_CM;
//         bool rightFollow  = dR < WALL_FOLLOW_CM;
//         if (mode == MODE_NONE && lastMode != MODE_NONE) mode = lastMode;
//         if(mode != MODE_NONE) lastMode = mode;

//         int steer = 0;
//         if (mode == MODE_CENTER && leftFollow && rightFollow){
//             float err = (dL - dR);
//             steer = (int)(KP_CENTER * err);
//         } else if (mode == MODE_LEFT && leftFollow){
//             float err = (dL - TARGET_LEFT_CM);
//             steer = -(int)(KP_SIDE * err);
//         } else if (mode == MODE_RIGHT && rightFollow){
//             float err = (TARGET_RIGHT_CM - dR);
//             steer = (int)(KP_SIDE * err);
//         }

//         steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
//         int leftPWM  = base - steer;
//         int rightPWM = base + steer;

//         MotorDrive(leftPWM, rightPWM);
//         delay(LOOP_DT_MS);
//     }
//     MotorStop();
// }


// // --- 3. MAPPING AND PATHFINDING FUNCTIONS ---

// /**
//  * @brief Updates the internal wall map based on current sensor readings.
//  */
// void updateMap(float dF, float dL, float dR) {
//     bool wallFront = (dF > 0 && dF < WALL_PRESENT_CM);
//     bool wallLeft  = (dL > 0 && dL < WALL_PRESENT_CM);
//     bool wallRight = (dR > 0 && dR < WALL_PRESENT_CM);
    
//     // Map Relative to Absolute at (robotX, robotY)
//     if (wallFront) {
//         if (currentDirection == N) gridWalls[robotX][robotY] |= WALL_N;
//         else if (currentDirection == E) gridWalls[robotX][robotY] |= WALL_E;
//         else if (currentDirection == S) gridWalls[robotX][robotY] |= WALL_S;
//         else if (currentDirection == W) gridWalls[robotX][robotY] |= WALL_W;
//     }
//     if (wallRight) {
//         if (currentDirection == N) gridWalls[robotX][robotY] |= WALL_E;
//         else if (currentDirection == E) gridWalls[robotX][robotY] |= WALL_S;
//         else if (currentDirection == S) gridWalls[robotX][robotY] |= WALL_W;
//         else if (currentDirection == W) gridWalls[robotX][robotY] |= WALL_N;
//     }
//     if (wallLeft) {
//         if (currentDirection == N) gridWalls[robotX][robotY] |= WALL_W;
//         else if (currentDirection == E) gridWalls[robotX][robotY] |= WALL_N;
//         else if (currentDirection == S) gridWalls[robotX][robotY] |= WALL_E;
//         else if (currentDirection == W) gridWalls[robotX][robotY] |= WALL_S;
//     }

//     // Sync neighbors 
//     if ((gridWalls[robotX][robotY] & WALL_N) && robotY < GRID_SIZE - 1)
//         gridWalls[robotX][robotY + 1] |= WALL_S;
//     if ((gridWalls[robotX][robotY] & WALL_E) && robotX < GRID_SIZE - 1)
//         gridWalls[robotX + 1][robotY] |= WALL_W;
//     if ((gridWalls[robotX][robotY] & WALL_S) && robotY > 0)
//         gridWalls[robotX][robotY - 1] |= WALL_N;
//     if ((gridWalls[robotX][robotY] & WALL_W) && robotX > 0)
//         gridWalls[robotX - 1][robotY] |= WALL_E;
// }

// // Structure for BFS queue
// struct Point { int x, y; };

// /**
//  * @brief Recalculates the distance map using Breadth-First Search (Flood Fill).
//  * 
//  */
// void floodFill() {
//     for (int x = 0; x < GRID_SIZE; x++) {
//         for (int y = 0; y < GRID_SIZE; y++) {
//             cellDist[x][y] = 255;
//         }
//     }

//     static Point queue[GRID_SIZE * GRID_SIZE];
//     int head = 0, tail = 0;

//     cellDist[TARGET_X][TARGET_Y] = 0;
//     queue[tail++] = {TARGET_X, TARGET_Y}; 

//     const int dx[] = {0, 1, 0, -1};
//     const int dy[] = {1, 0, -1, 0};
//     const byte wallMasks[] = {WALL_N, WALL_E, WALL_S, WALL_W};

//     while (head != tail) {
//         Point p = queue[head++];
//         int d = cellDist[p.x][p.y];

//         for (int i = 0; i < 4; i++) {
//             int nextX = p.x + dx[i];
//             int nextY = p.y + dy[i];

//             if (nextX >= 0 && nextX < GRID_SIZE && nextY >= 0 && nextY < GRID_SIZE) {
//                 if (!(gridWalls[p.x][p.y] & wallMasks[i])) { // Check for wall
//                     if (cellDist[nextX][nextY] == 255) { // Check if unvisited
//                         cellDist[nextX][nextY] = d + 1;
//                         queue[tail++] = {nextX, nextY};
//                     }
//                 }
//             }
//         }
//     }
// }

// /**
//  * @brief Determines the best next direction based on the Flood Fill distance map.
//  * This is used for both Exploration and Shortest Path phases.
//  */
// CardinalDirection getNextDirection() {
//     int currentMinDist = 255;
//     CardinalDirection bestDir = currentDirection; 

//     const int dx[] = {0, 1, 0, -1};
//     const int dy[] = {1, 0, -1, 0};
//     const byte wallMasks[] = {WALL_N, WALL_E, WALL_S, WALL_W};

//     for (int i = 0; i < 4; i++) {
//         int nextX = robotX + dx[i];
//         int nextY = robotY + dy[i];
        
//         // Check bounds and wall
//         if (nextX >= 0 && nextX < GRID_SIZE && nextY >= 0 && nextY < GRID_SIZE) {
//             if (!(gridWalls[robotX][robotY] & wallMasks[i])) {
//                 int neighborDist = cellDist[nextX][nextY];
                
//                 if (neighborDist < currentMinDist) {
//                     currentMinDist = neighborDist;
//                     bestDir = (CardinalDirection)i;
//                 }
//             }
//         }
//     }
//     return bestDir;
// }

// /**
//  * @brief Turns the robot to face the target direction, using the shortest path.
//  */
// void turnTo(CardinalDirection targetDir) {
//     int diff = (targetDir - currentDirection);

//     if (diff == 1 || diff == -3) {
//         Pivot90(false); // Right turn
//     } else if (diff == -1 || diff == 3) {
//         Pivot90(true);  // Left turn
//     } else if (diff == 2 || diff == -2) {
//         Pivot90(true); // U-Turn
//         Pivot90(true);
//     }
    
//     currentDirection = targetDir;
// }

// // --- 4. FINAL PATH EXECUTION HELPERS ---

// // Helper function to get the best direction at a specific map coordinate
// CardinalDirection getBestDirectionAt(int x, int y) {
//     // This is identical to getNextDirection but uses passed (x, y) instead of global robotX, robotY
//     int currentMinDist = 255;
//     CardinalDirection bestDir = N; // Default

//     const int dx[] = {0, 1, 0, -1};
//     const int dy[] = {1, 0, -1, 0};
//     const byte wallMasks[] = {WALL_N, WALL_E, WALL_S, WALL_W};

//     for (int i = 0; i < 4; i++) {
//         int nextX = x + dx[i];
//         int nextY = y + dy[i];
        
//         if (nextX >= 0 && nextX < GRID_SIZE && nextY >= 0 && nextY < GRID_SIZE) {
//             if (!(gridWalls[x][y] & wallMasks[i])) {
//                 int neighborDist = cellDist[nextX][nextY];
                
//                 if (neighborDist < currentMinDist) {
//                     currentMinDist = neighborDist;
//                     bestDir = (CardinalDirection)i;
//                 }
//             }
//         }
//     }
//     return bestDir;
// }

// /**
//  * @brief Computes and stores the shortest path sequence once the target is found.
//  */
// void computeFinalPath() {
//     floodFill(); // Ensure distance map is up to date

//     int x = 0, y = 0;
//     pathLength = 0;
//     pathStepIndex = 0;

//     // Build path by tracing lowest distance from start (0,0) to target
//     while (!(x == TARGET_X && y == TARGET_Y) && pathLength < GRID_SIZE * GRID_SIZE) {
//         CardinalDirection d = getBestDirectionAt(x, y);
//         finalPath[pathLength++] = d;
        
//         // Advance virtual position
//         if (d == N) y++;
//         else if (d == E) x++;
//         else if (d == S) y--;
//         else if (d == W) x--;
//     }
    
//     // Reset robot for the speed run start
//     robotX = 0;
//     robotY = 0;
//     currentDirection = N;
// }

// /**
//  * @brief Executes one step of the pre-calculated final path.
//  */
// void followFinalPathStep() {
//     if (pathStepIndex >= pathLength) {
//         MotorStop();
//         return; // Finished shortest path run
//     }
    
//     CardinalDirection nextDir = finalPath[pathStepIndex];
//     turnTo(nextDir);
    
//     // NOTE: For a speed run, you might use a faster BASE_PWM here
//     moveOneCell(); 

//     // Update coordinates (Dead Reckoning for tracking)
//     if (currentDirection == N) robotY++;
//     else if (currentDirection == E) robotX++;
//     else if (currentDirection == S) robotY--;
//     else if (currentDirection == W) robotX--;

//     pathStepIndex++;
// }

// // --- 5. SETUP AND MAIN LOOP FUNCTIONS ---

// void wall_following_setup(){
//   MotorInit();
//   EncoderInit(); 

//   // Sensor Pin Setup
//   pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
//   pinMode(US_LEFT_TRIG_PIN,  OUTPUT); pinMode(US_LEFT_ECHO_PIN,  INPUT);
//   pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);

//   // Reset the Maze State
//     for (int x = 0; x < GRID_SIZE; x++) {
//         for (int y = 0; y < GRID_SIZE; y++) {
//             gridWalls[x][y] = 0;
//             cellDist[x][y] = 255;
//         }
//     }
//     // Startup sequence (lights/delay) removed for brevity but can be added back.
// }

// /**
//  * @brief The main function called repeatedly in the Arduino loop.
//  */
// void wall_following_step(){
//     // PHASE 1: EXPLORATION (Move, Map, Flood Fill, Decide)
//     if (!explorationComplete) {
//         // 1. Read Sensors
//         SensorReadings readings = getAveragedSensorReadings();
//         float dF = readings.dF;
//         float dL = readings.dL;
//         float dR = readings.dR;

//         // 2. Update Walls at current cell
//         updateMap(dF, dL, dR);

//         // 3. Check for target reached
//         if (robotX == TARGET_X && robotY == TARGET_Y) {
//             MotorStop();
//             computeFinalPath(); // Calculate the sequence of moves for the speed run
//             explorationComplete = true;
//             return;
//         }

//         // 4. Recalculate Distances (Flood Fill)
//         floodFill();

//         // 5. Decide Best Move (Lowest distance value in map)
//         CardinalDirection nextDir = getNextDirection();

//         // Optional: If current cell is unreachable (shouldn't happen unless completely trapped)
//         if (cellDist[robotX][robotY] == 255 && (robotX != 0 || robotY != 0)) {
//             nextDir = (CardinalDirection)((currentDirection + 2) % 4); // U-turn
//         }

//         // 6. Execute Move
//         turnTo(nextDir);
//         moveOneCell();
//         delay(100); // Pause to settle

//         // 7. Update Virtual Coordinates
//         if (currentDirection == N) robotY++;
//         else if (currentDirection == E) robotX++;
//         else if (currentDirection == S) robotY--;
//         else if (currentDirection == W) robotX--;
        
//     } 
//     // PHASE 2: SHORTEST PATH RUN
//     else {
//         followFinalPathStep();
//     }
// }




// cld
#include <Arduino.h>
#include "../include/modes.h"
#include "../include/config.h"
#include <EEPROM.h>


// EEPROM Configuration
#define EEPROM_START_ADDR 0
#define EEPROM_MAGIC 0xABCD  // Magic number to verify valid data

// ==================== MAZE CONFIGURATION ====================
#define MAZE_SIZE 9
#define CELL_SIZE_CM 25.0f
#define ENCODER_COUNTS_PER_CELL 525  // Encoder counts for 25cm / 530

// Goal can be center (4,4) or custom position
#define GOAL_X 2
#define GOAL_Y 2

// ==================== ENCODER INFRASTRUCTURE ====================
volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;

void isr_left_encoder() { leftEncoderCount++; }
void isr_right_encoder() { rightEncoderCount++; }

void EncoderInit() {
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN), isr_left_encoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), isr_right_encoder, CHANGE);
}

long getLeftEncoderCount() { return leftEncoderCount; }
long getRightEncoderCount() { return rightEncoderCount; }

void resetEncoders() {
  noInterrupts();
  leftEncoderCount = 0;
  rightEncoderCount = 0;
  interrupts();
}

// ==================== MOTOR CONTROL ====================
const uint8_t L_RPWM = 5, L_LPWM = 6, R_RPWM = 9, R_LPWM = 10;
const uint8_t L_EN = 7, R_EN = 8;
// All tuning constants from original code
const int   BASE_PWM         = 70;   // nominal forward speed
const int   BASE_PWM_MIN     = 55;   // min speed when slowing
const float KP_SIDE          = 2.0f; // gain when following single wall 2
const float KP_CENTER        = 6.0f; // gain when centering (dR - dL)
const int   MAX_STEER_PWM    = 50;   // steering clamp
const float TARGET_LEFT_CM   = 6.3f; // desired gap when left-only
const float TARGET_RIGHT_CM  = 6.3f; // desired gap when right-only
const float FRONT_STOP_CM    = 7.0f; // pivot if closer than this
const float FRONT_SLOW_CM    = 25.0f; // start slowing before stop
const float WALL_PRESENT_CM  = 15.0f; // consider a wall "present" if < this
const int   BACKUP_PWM       = -70;  // reverse speed
const uint16_t BACKUP_MS     = 960;  // reverse time
const int   PIVOT_PWM        = 80;   // pivot speed (±)
const uint16_t NUDGE_MS      = 80;   // forward settle after pivot
const long ENCODER_COUNTS_PER_90_DEG_LEFT = 265;   // For left turns/265
const long ENCODER_COUNTS_PER_90_DEG_RIGHT = 245;  // For right turns //245

void MotorInit() {
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  pinMode(L_EN, OUTPUT); pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH); digitalWrite(R_EN, HIGH);
}

void DriveLeftMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { analogWrite(L_RPWM, pwm); analogWrite(L_LPWM, 0); }
  else { analogWrite(L_RPWM, 0); analogWrite(L_LPWM, -pwm); }
}

void DriveRightMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { analogWrite(R_RPWM, pwm); analogWrite(R_LPWM, 0); }
  else { analogWrite(R_RPWM, 0); analogWrite(R_LPWM, -pwm); }
}

void MotorDrive(int leftPWM, int rightPWM) {
  DriveLeftMotor(leftPWM);
  DriveRightMotor(rightPWM);
}

void MotorStop() { MotorDrive(0, 0); }

// ==================== ULTRASONIC SENSORS ====================
#define US_FRONT_TRIG_PIN 46
#define US_FRONT_ECHO_PIN 47
#define US_LEFT_TRIG_PIN 42
#define US_LEFT_ECHO_PIN 43
#define US_RIGHT_TRIG_PIN 44
#define US_RIGHT_ECHO_PIN 45
#define WALL_DETECT_CM 15.0f  // Wall detection threshold (using WALL_PRESENT_CM)

float usReadCM(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 30000UL);
  // if (dur == 0) return 400.0f;
  if (dur == 0) return 1.0f;
  return dur / 58.2f;
}

struct SensorReadings {
  float dF, dL, dR;
};

SensorReadings getAveragedSensorReadings() {
  const int NUM_SAMPLES = 3;
  float sumF = 0, sumL = 0, sumR = 0;
  delay(80);  // <--- ADD THIS
  for (int i = 0; i < NUM_SAMPLES; i++) {
    sumF += usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
    sumL += usReadCM(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
    sumR += usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
    if (i < NUM_SAMPLES - 1) delay(10);
  }
  return {sumF / NUM_SAMPLES, sumL / NUM_SAMPLES, sumR / NUM_SAMPLES};
}

// ==================== DIRECTION & POSITION ====================
enum Direction { NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3 };

struct Position {
  int x, y;
  Direction dir;
};

Position currentPos = {0, 0, NORTH};  // Start at (0,0) facing NORTH

const char* directionToString(Direction d) {
  switch(d) {
    case NORTH: return "NORTH";
    case EAST: return "EAST";
    case SOUTH: return "SOUTH";
    case WEST: return "WEST";
    default: return "UNKNOWN";
  }
}

// ==================== MAZE DATA STRUCTURES ====================
// Walls: bit 0=N, 1=E, 2=S, 3=W, bit 7=visited
uint8_t maze[MAZE_SIZE][MAZE_SIZE];
uint8_t floodFillValues[MAZE_SIZE][MAZE_SIZE];

#define WALL_N 0x01
#define WALL_E 0x02
#define WALL_S 0x04
#define WALL_W 0x08
#define VISITED 0x80

bool hasWall(int x, int y, Direction dir) {
  if (x < 0 || x >= MAZE_SIZE || y < 0 || y >= MAZE_SIZE) return true;
  return maze[x][y] & (1 << dir);
}

void setWall(int x, int y, Direction dir) {
  if (x < 0 || x >= MAZE_SIZE || y < 0 || y >= MAZE_SIZE) return;
  maze[x][y] |= (1 << dir);
}

void setVisited(int x, int y) {
  if (x >= 0 && x < MAZE_SIZE && y >= 0 && y < MAZE_SIZE) {
    maze[x][y] |= VISITED;
  }
}

bool isVisited(int x, int y) {
  if (x < 0 || x >= MAZE_SIZE || y < 0 || y >= MAZE_SIZE) return true;
  return maze[x][y] & VISITED;
}

// ==================== MOVEMENT PRIMITIVES ====================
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
  
  MotorStop();
  delay(200);
  resetEncoders();
}

void turnLeft() {
  Serial.println("ACTION: Turning LEFT");
  Pivot90(true);
  currentPos.dir = (Direction)((currentPos.dir + 3) % 4);  // -1 mod 4
  Serial.print("New direction: "); Serial.println(directionToString(currentPos.dir));
}

void turnRight() {
  Serial.println("ACTION: Turning RIGHT");
  Pivot90(false);
  currentPos.dir = (Direction)((currentPos.dir + 1) % 4);
  Serial.print("New direction: "); Serial.println(directionToString(currentPos.dir));
}

void turnAround() {
  Serial.println("ACTION: Turning AROUND (180)");
  turnRight();
  delay(100);
  turnRight();
}

void moveForwardOneCell() {
  Serial.println("ACTION: Moving forward one cell");
  resetEncoders();
  
  unsigned long lastSensorRead = 0;
  const unsigned long SENSOR_INTERVAL = 1; // Read sensors every 50ms
  const unsigned long CORRECT_INTERVAL = 2; // Correct steer every 50ms
  
  while (true) {
    long cL = labs(getLeftEncoderCount());
    long cR = labs(getRightEncoderCount());
    long avg = (cL + cR) >> 1;
    
    // Check if reached target distance
    if (avg >= ENCODER_COUNTS_PER_CELL) break;
    
    // Read sensors periodically for steering correction
    int steer = 0;
    // Sensor reading interval
    if (millis() - lastSensorRead >= CORRECT_INTERVAL) {
      lastSensorRead = millis();
      
      // Quick sensor read (single sample for speed)
      float dL = usReadCM(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
      float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
      
      bool leftWall = (dL < WALL_PRESENT_CM);
      bool rightWall = (dR < WALL_PRESENT_CM);
      
      if (leftWall && rightWall) {
        Serial.println("Both walls detected");
        // Both walls present - center between them
        float err = (dL - dR);  // Positive = closer to right wall
        steer = (int)(KP_CENTER * err);
      } else if (leftWall) {
        Serial.println("Left wall following");
        // Only left wall - maintain target distance
        // float err = (dL - TARGET_LEFT_CM);  // Positive = too far from wall
        // steer = -(int)(KP_SIDE * err);      // Negative = turn left toward wall
        float err = (dL - TARGET_LEFT_CM);  // Positive = too far from left wall
        steer = (int)(KP_SIDE * err);       // ✅ FIXED: Positive steer = turn right (away from left wall when too close)
      } else if (rightWall) {
        Serial.println("Right wall following");
        // Only right wall - maintain target distance
        // float err = (TARGET_RIGHT_CM - dR);  // Positive = too far from wall
        // steer = (int)(KP_SIDE * err);        // Positive = turn right toward wall
        float err = (dR - TARGET_RIGHT_CM);  // ✅ FIXED: Positive = too far from right wall
        steer = -(int)(KP_SIDE * err);       // ✅ FIXED: Negative steer = turn left (away from right wall when too close)
      }
      // else: no walls detected, go straight (steer = 0)
      
      steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
    }
    
    // Apply steering correction
    int leftPWM = BASE_PWM - steer;
    int rightPWM = BASE_PWM + steer;
    MotorDrive(leftPWM, rightPWM);
    
    delayMicroseconds(700);
  }
  
  MotorStop();
  delay(100);
  
  // Update position based on direction
  switch(currentPos.dir) {
    case NORTH: currentPos.y++; break;
    case EAST: currentPos.x++; break;
    case SOUTH: currentPos.y--; break;
    case WEST: currentPos.x--; break;
  }
  
  Serial.print("New position: ("); 
  Serial.print(currentPos.x); Serial.print(", "); 
  Serial.print(currentPos.y); Serial.println(")");
  
  resetEncoders();
}

// ==================== WALL DETECTION & MAPPING ====================
void scanAndMapWalls() {
  Serial.println("\n=== SCANNING WALLS ===");
  SensorReadings sensors = getAveragedSensorReadings();
  
  int x = currentPos.x;
  int y = currentPos.y;
  Direction dir = currentPos.dir;
  
  // Front wall
  bool wallFront = sensors.dF < WALL_DETECT_CM;
  // Left wall
  bool wallLeft = sensors.dL < WALL_DETECT_CM;
  // Right wall
  bool wallRight = sensors.dR < WALL_DETECT_CM;
  
  Serial.print("Sensors - Front: "); Serial.print(sensors.dF, 1);
  Serial.print("cm, Left: "); Serial.print(sensors.dL, 1);
  Serial.print("cm, Right: "); Serial.print(sensors.dR, 1); Serial.println("cm");
  
  // Map walls relative to current direction
  Direction frontDir = dir;
  Direction leftDir = (Direction)((dir + 3) % 4);
  Direction rightDir = (Direction)((dir + 1) % 4);
  
  if (wallFront) {
    setWall(x, y, frontDir);
    Serial.print("WALL detected: Front ("); Serial.print(directionToString(frontDir)); Serial.println(")");
  }
  if (wallLeft) {
    setWall(x, y, leftDir);
    Serial.print("WALL detected: Left ("); Serial.print(directionToString(leftDir)); Serial.println(")");
  }
  if (wallRight) {
    setWall(x, y, rightDir);
    Serial.print("WALL detected: Right ("); Serial.print(directionToString(rightDir)); Serial.println(")");
  }
  
  setVisited(x, y);
  Serial.println("===================\n");
}

// ==================== FLOOD FILL ALGORITHM ====================
// void floodFill() {
//   // Initialize all cells to max value
//   for (int i = 0; i < MAZE_SIZE; i++) {
//     for (int j = 0; j < MAZE_SIZE; j++) {
//       floodFillValues[i][j] = 255;
//     }
//   }
  
//   // Goal is 0
//   floodFillValues[GOAL_X][GOAL_Y] = 0;
  
//   // Queue for BFS
//   int queueX[MAZE_SIZE * MAZE_SIZE];
//   int queueY[MAZE_SIZE * MAZE_SIZE];
//   int qHead = 0, qTail = 0;
  
//   queueX[qTail] = GOAL_X;
//   queueY[qTail] = GOAL_Y;
//   qTail++;
  
//   while (qHead < qTail) {
//     int x = queueX[qHead];
//     int y = queueY[qHead];
//     qHead++;
    
//     uint8_t currentValue = floodFillValues[x][y];
    
//     // Check all 4 neighbors
//     int dx[] = {0, 1, 0, -1};
//     int dy[] = {1, 0, -1, 0};
//     Direction dirs[] = {NORTH, EAST, SOUTH, WEST};
    
//     for (int i = 0; i < 4; i++) {
//       int nx = x + dx[i];
//       int ny = y + dy[i];
      
//       // Check bounds
//       if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
      
//       // Check if there's a wall
//       if (hasWall(x, y, dirs[i])) continue;
      
//       // Update neighbor if we found a shorter path
//       if (floodFillValues[nx][ny] > currentValue + 1) {
//         floodFillValues[nx][ny] = currentValue + 1;
//         queueX[qTail] = nx;
//         queueY[qTail] = ny;
//         qTail++;
//       }
//     }
//   }
// }
// void floodFill() {
//   // Initialize all cells to max value
//   for (int i = 0; i < MAZE_SIZE; i++) {
//     for (int j = 0; j < MAZE_SIZE; j++) {
//       floodFillValues[i][j] = 255;
//     }
//   }
  
//   // Queue for BFS
//   int queueX[MAZE_SIZE * MAZE_SIZE];
//   int queueY[MAZE_SIZE * MAZE_SIZE];
//   int qHead = 0, qTail = 0;
  
//   // Add ALL unvisited cells to queue with value 0
//   for (int x = 0; x < MAZE_SIZE; x++) {
//     for (int y = 0; y < MAZE_SIZE; y++) {
//       if (!isVisited(x, y)) {
//         floodFillValues[x][y] = 0;
//         queueX[qTail] = x;
//         queueY[qTail] = y;
//         qTail++;
//       }
//     }
//   }
  
//   // If all cells visited, we're done
//   if (qTail == 0) return;
  
//   // BFS from all unvisited cells
//   while (qHead < qTail) {
//     int x = queueX[qHead];
//     int y = queueY[qHead];
//     qHead++;
    
//     uint8_t currentValue = floodFillValues[x][y];
    
//     // Check all 4 neighbors
//     int dx[] = {0, 1, 0, -1};
//     int dy[] = {1, 0, -1, 0};
//     Direction dirs[] = {NORTH, EAST, SOUTH, WEST};
    
//     for (int i = 0; i < 4; i++) {
//       int nx = x + dx[i];
//       int ny = y + dy[i];
      
//       if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
//       if (hasWall(x, y, dirs[i])) continue;
      
//       if (floodFillValues[nx][ny] > currentValue + 1) {
//         floodFillValues[nx][ny] = currentValue + 1;
//         queueX[qTail] = nx;
//         queueY[qTail] = ny;
//         qTail++;
//       }
//     }
//   }
// }
void floodFill() {
  // Initialize all cells to max value
  for (int i = 0; i < MAZE_SIZE; i++) {
    for (int j = 0; j < MAZE_SIZE; j++) {
      floodFillValues[i][j] = 255;
    }
  }
  
  // Queue for BFS
  int queueX[MAZE_SIZE * MAZE_SIZE];
  int queueY[MAZE_SIZE * MAZE_SIZE];
  int qHead = 0, qTail = 0;
  
  // Add ALL unvisited cells to queue with value 0 (highest priority)
  int unvisitedCount = 0;
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      if (!isVisited(x, y)) {
        floodFillValues[x][y] = 0;
        queueX[qTail] = x;
        queueY[qTail] = y;
        qTail++;
        unvisitedCount++;
      }
    }
  }
  
  Serial.print("Unvisited cells remaining: "); Serial.println(unvisitedCount);
  
  // If all cells visited, we're done
  if (qTail == 0) {
    Serial.println("All cells explored!");
    return;
  }
  
  // BFS from all unvisited cells
  while (qHead < qTail) {
    int x = queueX[qHead];
    int y = queueY[qHead];
    qHead++;
    
    uint8_t currentValue = floodFillValues[x][y];
    
    // Check all 4 neighbors
    int dx[] = {0, 1, 0, -1};
    int dy[] = {1, 0, -1, 0};
    Direction dirs[] = {NORTH, EAST, SOUTH, WEST};
    
    for (int i = 0; i < 4; i++) {
      int nx = x + dx[i];
      int ny = y + dy[i];
      
      if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
      if (hasWall(x, y, dirs[i])) continue;
      
      if (floodFillValues[nx][ny] > currentValue + 1) {
        floodFillValues[nx][ny] = currentValue + 1;
        queueX[qTail] = nx;
        queueY[qTail] = ny;
        qTail++;
      }
    }
  }
}

// Direction chooseNextDirection() {
//   int x = currentPos.x;
//   int y = currentPos.y;
//   uint8_t currentFlood = floodFillValues[x][y];
  
//   Direction bestDir = currentPos.dir;
//   uint8_t minFlood = 255;
  
//   // Check all 4 directions
//   int dx[] = {0, 1, 0, -1};
//   int dy[] = {1, 0, -1, 0};
//   Direction dirs[] = {NORTH, EAST, SOUTH, WEST};
  
//   Serial.println("Evaluating directions:");
//   for (int i = 0; i < 4; i++) {
//     int nx = x + dx[i];
//     int ny = y + dy[i];
    
//     // Check bounds
//     if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
    
//     // Check if there's a wall
//     if (hasWall(x, y, dirs[i])) {
//       Serial.print("  "); Serial.print(directionToString(dirs[i])); 
//       Serial.println(": WALL");
//       continue;
//     }
    
//     uint8_t neighborFlood = floodFillValues[nx][ny];
//     Serial.print("  "); Serial.print(directionToString(dirs[i])); 
//     Serial.print(": flood="); Serial.println(neighborFlood);
    
//     // Prefer unvisited cells (exploration)
//     if (!isVisited(nx, ny)) {
//       Serial.print("    -> UNVISITED! Choosing "); Serial.println(directionToString(dirs[i]));
//       return dirs[i];
//     }
    
//     // Otherwise choose minimum flood value
//     if (neighborFlood < minFlood) {
//       minFlood = neighborFlood;
//       bestDir = dirs[i];
//     }
//   }
  
//   Serial.print("Best direction: "); Serial.println(directionToString(bestDir));
//   return bestDir;
// }

Direction chooseNextDirection() {
  int x = currentPos.x;
  int y = currentPos.y;
  
  Direction bestDir = currentPos.dir;
  uint8_t minFlood = 255;
  
  // Calculate the direction we came from (opposite of current direction)
  Direction cameFrom = (Direction)((currentPos.dir + 2) % 4);
  
  // Check all 4 directions
  int dx[] = {0, 1, 0, -1};
  int dy[] = {1, 0, -1, 0};
  Direction dirs[] = {NORTH, EAST, SOUTH, WEST};
  
  Serial.println("Evaluating directions:");
  
  // First pass: look for unvisited cells (excluding backtrack if possible)
  bool foundUnvisited = false;
  for (int i = 0; i < 4; i++) {
    int nx = x + dx[i];
    int ny = y + dy[i];
    
    if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
    if (hasWall(x, y, dirs[i])) {
      Serial.print("  "); Serial.print(directionToString(dirs[i])); 
      Serial.println(": WALL");
      continue;
    }
    
    uint8_t neighborFlood = floodFillValues[nx][ny];
    Serial.print("  "); Serial.print(directionToString(dirs[i])); 
    Serial.print(": flood="); Serial.println(neighborFlood);
    
    // Prefer unvisited cells
    if (!isVisited(nx, ny)) {
      Serial.print("    -> UNVISITED! Choosing "); Serial.println(directionToString(dirs[i]));
      return dirs[i];
    }
  }

  
  // Second pass: find minimum flood value, but avoid backtracking if possible
  Direction backtrackDir = bestDir;
  uint8_t backtrackFlood = 255;
  bool hasAlternative = false;
  
  for (int i = 0; i < 4; i++) {
    int nx = x + dx[i];
    int ny = y + dy[i];
    
    if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
    if (hasWall(x, y, dirs[i])) continue;
    
    uint8_t neighborFlood = floodFillValues[nx][ny];
    
    // Is this the direction we came from?
    if (dirs[i] == cameFrom) {
      backtrackDir = dirs[i];
      backtrackFlood = neighborFlood;
      continue;  // Skip it for now
    }
    
    // Update best direction (non-backtrack)
    if (neighborFlood < minFlood) {
      minFlood = neighborFlood;
      bestDir = dirs[i];
      hasAlternative = true;
    }
  }
  
  // If we found a non-backtrack option, use it
  if (hasAlternative) {
    Serial.print("Best direction (avoiding backtrack): "); 
    Serial.println(directionToString(bestDir));
    return bestDir;
  }
  
  // Only backtrack if we have no other choice
  Serial.print("No choice but to backtrack: "); 
  Serial.println(directionToString(backtrackDir));
  return backtrackDir;
}


Direction chooseNextDirectionLeftHand() {
  int x = currentPos.x;
  int y = currentPos.y;
  
  // Try directions in order: Left, Front, Right, Back
  Direction tryOrder[4];
  tryOrder[0] = (Direction)((currentPos.dir + 3) % 4);  // Left
  tryOrder[1] = currentPos.dir;                          // Front
  tryOrder[2] = (Direction)((currentPos.dir + 1) % 4);  // Right
  tryOrder[3] = (Direction)((currentPos.dir + 2) % 4);  // Back
  
  Serial.println("Left-hand rule - checking order: Left, Front, Right, Back");
  
  for (int i = 0; i < 4; i++) {
    Direction checkDir = tryOrder[i];
    
    // Calculate neighbor position
    int nx = x;
    int ny = y;
    switch(checkDir) {
      case NORTH: ny++; break;
      case EAST: nx++; break;
      case SOUTH: ny--; break;
      case WEST: nx--; break;
    }
    
    // Check bounds
    if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) {
      Serial.print("  "); Serial.print(directionToString(checkDir)); 
      Serial.println(": OUT OF BOUNDS");
      continue;
    }
    
    // Check wall
    if (hasWall(x, y, checkDir)) {
      Serial.print("  "); Serial.print(directionToString(checkDir)); 
      Serial.println(": WALL");
      continue;
    }
    
    // This direction is open!
    Serial.print("  "); Serial.print(directionToString(checkDir)); 
    Serial.println(": OPEN - Taking it!");
    return checkDir;
  }
  
  // Should never reach here if maze has exit
  Serial.println("ERROR: No valid direction found!");
  return currentPos.dir;
}

Direction chooseNextDirectionPriority() {
  int x = currentPos.x;
  int y = currentPos.y;
  
  Serial.println("\n=== PRIORITY-BASED EXPLORATION ===");
  Serial.print("Current pos: ("); Serial.print(x); Serial.print(","); Serial.print(y);
  Serial.print(") facing "); Serial.println(directionToString(currentPos.dir));
  
  // Calculate LEFT, RIGHT, FRONT, BACK relative to current direction
  Direction leftDir = (Direction)((currentPos.dir + 3) % 4);
  Direction rightDir = (Direction)((currentPos.dir + 1) % 4);
  Direction frontDir = currentPos.dir;
  Direction backDir = (Direction)((currentPos.dir + 2) % 4);
  
  Serial.println("Priority: LEFT → RIGHT → FRONT → BACK (relative to robot)");
  
  // Helper function to check a direction
  auto checkDirection = [&](Direction dir, const char* name) -> int {
    Serial.print("  "); Serial.print(name);
    Serial.print(" ("); Serial.print(directionToString(dir)); Serial.print("): ");
    
    int nx = x;
    int ny = y;
    switch(dir) {
      case NORTH: ny++; break;
      case EAST: nx++; break;
      case SOUTH: ny--; break;
      case WEST: nx--; break;
    }
    
    // Check bounds
    if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) {
      Serial.println("OUT OF BOUNDS");
      return -1;  // Invalid
    }
    
    Serial.print("→ ("); Serial.print(nx); Serial.print(","); Serial.print(ny); Serial.print(") ");
    
    // Check wall
    if (hasWall(x, y, dir)) {
      Serial.println("WALL");
      return -1;  // Invalid
    }
    
    // Check if visited
    if (!isVisited(nx, ny)) {
      Serial.println("UNVISITED ✓");
      return 2;  // Unvisited (highest priority)
    } else {
      Serial.println("visited");
      return 1;  // Visited (backup option)
    }
  };
  
  // Check all directions and track results
  int leftScore = checkDirection(leftDir, "LEFT");
  int rightScore = checkDirection(rightDir, "RIGHT");
  int frontScore = checkDirection(frontDir, "FRONT");
  int backScore = checkDirection(backDir, "BACK");
  
  // PASS 1: Prefer unvisited cells in priority order
  if (leftScore == 2) {
    Serial.println("→ DECISION: Taking LEFT (unvisited)");
    Serial.println("=====================================\n");
    return leftDir;
  }
  if (rightScore == 2) {
    Serial.println("→ DECISION: Taking RIGHT (unvisited)");
    Serial.println("=====================================\n");
    return rightDir;
  }
  if (frontScore == 2) {
    Serial.println("→ DECISION: Taking FRONT (unvisited)");
    Serial.println("=====================================\n");
    return frontDir;
  }
  if (backScore == 2) {
    Serial.println("→ DECISION: Taking BACK (unvisited)");
    Serial.println("=====================================\n");
    return backDir;
  }
  
  // PASS 2: All neighbors visited - take first valid in priority order
  Serial.println("\n  All accessible neighbors are visited.");
  Serial.println("  Taking first open direction...");
  
  if (leftScore == 1) {
    Serial.println("→ DECISION: Taking LEFT (visited, backtracking)");
    Serial.println("=====================================\n");
    return leftDir;
  }
  if (rightScore == 1) {
    Serial.println("→ DECISION: Taking RIGHT (visited, backtracking)");
    Serial.println("=====================================\n");
    return rightDir;
  }
  if (frontScore == 1) {
    Serial.println("→ DECISION: Taking FRONT (visited, backtracking)");
    Serial.println("=====================================\n");
    return frontDir;
  }
  if (backScore == 1) {
    Serial.println("→ DECISION: Taking BACK (visited, backtracking)");
    Serial.println("=====================================\n");
    return backDir;
  }
  
  // Should never reach here
  Serial.println("ERROR: Completely trapped!");
  Serial.println("=====================================\n");
  return frontDir;
}



Direction chooseNextDirectionPriorityLFR() {
  int x = currentPos.x;
  int y = currentPos.y;
  
  Serial.println("\n=== PRIORITY-BASED EXPLORATION ===");
  Serial.print("Current pos: ("); Serial.print(x); Serial.print(","); Serial.print(y);
  Serial.print(") facing "); Serial.println(directionToString(currentPos.dir));
  
  // Calculate LEFT, FRONT, RIGHT, BACK relative to current direction
  Direction leftDir = (Direction)((currentPos.dir + 3) % 4);
  Direction frontDir = currentPos.dir;              // ← FRONT
  Direction rightDir = (Direction)((currentPos.dir + 1) % 4);
  Direction backDir = (Direction)((currentPos.dir + 2) % 4);
  
  Serial.println("Priority: LEFT → FRONT → RIGHT → BACK (relative to robot)");  // ← UPDATED
  
  // Helper function to check a direction
  auto checkDirection = [&](Direction dir, const char* name) -> int {
    Serial.print("  "); Serial.print(name);
    Serial.print(" ("); Serial.print(directionToString(dir)); Serial.print("): ");
    
    int nx = x;
    int ny = y;
    switch(dir) {
      case NORTH: ny++; break;
      case EAST: nx++; break;
      case SOUTH: ny--; break;
      case WEST: nx--; break;
    }
    
    // Check bounds
    if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) {
      Serial.println("OUT OF BOUNDS");
      return -1;  // Invalid
    }
    
    Serial.print("→ ("); Serial.print(nx); Serial.print(","); Serial.print(ny); Serial.print(") ");
    
    // Check wall
    if (hasWall(x, y, dir)) {
      Serial.println("WALL");
      return -1;  // Invalid
    }
    
    // Check if visited
    if (!isVisited(nx, ny)) {
      Serial.println("UNVISITED ✓");
      return 2;  // Unvisited (highest priority)
    } else {
      Serial.println("visited");
      return 1;  // Visited (backup option)
    }
  };
  
  // Check all directions in NEW ORDER
  int leftScore = checkDirection(leftDir, "LEFT");
  int frontScore = checkDirection(frontDir, "FRONT");   // ← MOVED UP
  int rightScore = checkDirection(rightDir, "RIGHT");   // ← MOVED DOWN
  int backScore = checkDirection(backDir, "BACK");
  
  // PASS 1: Prefer unvisited cells in NEW PRIORITY ORDER
  if (leftScore == 2) {
    Serial.println("→ DECISION: Taking LEFT (unvisited)");
    Serial.println("=====================================\n");
    return leftDir;
  }
  if (frontScore == 2) {  // ← MOVED TO 2nd PRIORITY
    Serial.println("→ DECISION: Taking FRONT (unvisited)");
    Serial.println("=====================================\n");
    return frontDir;
  }
  if (rightScore == 2) {  // ← MOVED TO 3rd PRIORITY
    Serial.println("→ DECISION: Taking RIGHT (unvisited)");
    Serial.println("=====================================\n");
    return rightDir;
  }
  if (backScore == 2) {
    Serial.println("→ DECISION: Taking BACK (unvisited)");
    Serial.println("=====================================\n");
    return backDir;
  }
  
  // PASS 2: All neighbors visited - take first valid in NEW PRIORITY ORDER
  Serial.println("\n  All accessible neighbors are visited.");
  Serial.println("  Taking first open direction...");
  
  if (leftScore == 1) {
    Serial.println("→ DECISION: Taking LEFT (visited, backtracking)");
    Serial.println("=====================================\n");
    return leftDir;
  }
  if (frontScore == 1) {  // ← MOVED TO 2nd PRIORITY
    Serial.println("→ DECISION: Taking FRONT (visited, backtracking)");
    Serial.println("=====================================\n");
    return frontDir;
  }
  if (rightScore == 1) {  // ← MOVED TO 3rd PRIORITY
    Serial.println("→ DECISION: Taking RIGHT (visited, backtracking)");
    Serial.println("=====================================\n");
    return rightDir;
  }
  if (backScore == 1) {
    Serial.println("→ DECISION: Taking BACK (visited, backtracking)");
    Serial.println("=====================================\n");
    return backDir;
  }
  
  // Should never reach here
  Serial.println("ERROR: Completely trapped!");
  Serial.println("=====================================\n");
  return frontDir;
}



Direction chooseNextDirectionPriorityRFL() {
  int x = currentPos.x;
  int y = currentPos.y;
  
  Serial.println("\n=== PRIORITY-BASED EXPLORATION ===");
  Serial.print("Current pos: ("); Serial.print(x); Serial.print(","); Serial.print(y);
  Serial.print(") facing "); Serial.println(directionToString(currentPos.dir));
  
  // Calculate RIGHT, FRONT, LEFT, BACK relative to current direction
  Direction rightDir = (Direction)((currentPos.dir + 1) % 4);  // ← RIGHT FIRST
  Direction frontDir = currentPos.dir;                          // ← FRONT SECOND
  Direction leftDir = (Direction)((currentPos.dir + 3) % 4);   // ← LEFT THIRD
  Direction backDir = (Direction)((currentPos.dir + 2) % 4);   // ← BACK LAST
  
  Serial.println("Priority: RIGHT → FRONT → LEFT → BACK (relative to robot)");
  
  // Helper function to check a direction
  auto checkDirection = [&](Direction dir, const char* name) -> int {
    Serial.print("  "); Serial.print(name);
    Serial.print(" ("); Serial.print(directionToString(dir)); Serial.print("): ");
    
    int nx = x;
    int ny = y;
    switch(dir) {
      case NORTH: ny++; break;
      case EAST: nx++; break;
      case SOUTH: ny--; break;
      case WEST: nx--; break;
    }
    
    // Check bounds
    if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) {
      Serial.println("OUT OF BOUNDS");
      return -1;  // Invalid
    }
    
    Serial.print("→ ("); Serial.print(nx); Serial.print(","); Serial.print(ny); Serial.print(") ");
    
    // Check wall
    if (hasWall(x, y, dir)) {
      Serial.println("WALL");
      return -1;  // Invalid
    }
    
    // Check if visited
    if (!isVisited(nx, ny)) {
      Serial.println("UNVISITED ✓");
      return 2;  // Unvisited (highest priority)
    } else {
      Serial.println("visited");
      return 1;  // Visited (backup option)
    }
  };
  
  // Check all directions in NEW ORDER: RIGHT → FRONT → LEFT → BACK
  int rightScore = checkDirection(rightDir, "RIGHT");  // ← 1st CHECK
  int frontScore = checkDirection(frontDir, "FRONT");  // ← 2nd CHECK
  int leftScore = checkDirection(leftDir, "LEFT");     // ← 3rd CHECK
  int backScore = checkDirection(backDir, "BACK");     // ← 4th CHECK
  
  // PASS 1: Prefer unvisited cells in priority order: RIGHT → FRONT → LEFT → BACK
  if (rightScore == 2) {
    Serial.println("→ DECISION: Taking RIGHT (unvisited)");
    Serial.println("=====================================\n");
    return rightDir;
  }
  if (frontScore == 2) {
    Serial.println("→ DECISION: Taking FRONT (unvisited)");
    Serial.println("=====================================\n");
    return frontDir;
  }
  if (leftScore == 2) {
    Serial.println("→ DECISION: Taking LEFT (unvisited)");
    Serial.println("=====================================\n");
    return leftDir;
  }
  if (backScore == 2) {
    Serial.println("→ DECISION: Taking BACK (unvisited)");
    Serial.println("=====================================\n");
    return backDir;
  }
  
  // PASS 2: All neighbors visited - backtrack in same priority order
  Serial.println("\n  All accessible neighbors are visited.");
  Serial.println("  Taking first open direction...");
  
  if (rightScore == 1) {
    Serial.println("→ DECISION: Taking RIGHT (visited, backtracking)");
    Serial.println("=====================================\n");
    return rightDir;
  }
  if (frontScore == 1) {
    Serial.println("→ DECISION: Taking FRONT (visited, backtracking)");
    Serial.println("=====================================\n");
    return frontDir;
  }
  if (leftScore == 1) {
    Serial.println("→ DECISION: Taking LEFT (visited, backtracking)");
    Serial.println("=====================================\n");
    return leftDir;
  }
  if (backScore == 1) {
    Serial.println("→ DECISION: Taking BACK (visited, backtracking)");
    Serial.println("=====================================\n");
    return backDir;
  }
  
  // Should never reach here
  Serial.println("ERROR: Completely trapped!");
  Serial.println("=====================================\n");
  return frontDir;
}


void orientToDirection(Direction targetDir) {
  int turnCount = (targetDir - currentPos.dir + 4) % 4;
  
  if (turnCount == 1) turnRight();
  else if (turnCount == 2) turnAround();
  else if (turnCount == 3) turnLeft();
  // If turnCount == 0, already facing correct direction
}

// ==================== MAIN MAZE EXPLORATION ====================
// bool reachedGoal() {
//   return (currentPos.x == GOAL_X && currentPos.y == GOAL_Y);
// }
bool reachedGoal() {
  // Check if all cells have been visited
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      if (!isVisited(x, y)) {
        return false;  // Found an unvisited cell
      }
    }
  }
  return true;  // All cells visited!
}

// Save interval
unsigned long lastSaveTime = 0;
const unsigned long SAVE_INTERVAL_MS = 10000;  // Save every 10 seconds

struct MazeData {
  uint16_t magic;           // Magic number for validation
  uint8_t mazeSize;         // Size of maze
  uint8_t currentX, currentY;   // Current position
  uint8_t currentDir;       // Current direction (0=N, 1=E, 2=S, 3=W)
  uint8_t cellsVisited;     // Total cells visited
  uint32_t explorationTime; // Time spent exploring (seconds)
  uint8_t walls[MAZE_SIZE][MAZE_SIZE];  // Wall data
};

void saveMazeToEEPROM() {
  Serial.println("\n[EEPROM] Saving maze data...");
  
  MazeData data;
  data.magic = EEPROM_MAGIC;
  data.mazeSize = MAZE_SIZE;
  data.currentX = currentPos.x;
  data.currentY = currentPos.y;
  data.currentDir = (uint8_t)currentPos.dir;
  data.explorationTime = millis() / 1000;  // Convert to seconds
  
  // Count visited cells and copy wall data
  data.cellsVisited = 0;
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      data.walls[x][y] = maze[x][y];
      if (isVisited(x, y)) data.cellsVisited++;
    }
  }
  
  // Write to EEPROM
  EEPROM.put(EEPROM_START_ADDR, data);
  
  Serial.print("[EEPROM] Saved! Position: (");
  Serial.print(data.currentX); Serial.print(","); Serial.print(data.currentY);
  Serial.print(") Cells: "); Serial.print(data.cellsVisited);
  Serial.print("/"); Serial.println(MAZE_SIZE * MAZE_SIZE);
}

bool loadMazeFromEEPROM() {
  MazeData data;
  EEPROM.get(EEPROM_START_ADDR, data);
  
  // Check magic number
  if (data.magic != EEPROM_MAGIC) {
    Serial.println("No valid maze data found in EEPROM");
    return false;
  }
  
  Serial.println("\n=== LOADING MAZE FROM EEPROM ===");
  Serial.print("Maze size: "); Serial.println(data.mazeSize);
  Serial.print("Last position: ("); Serial.print(data.currentX);
  Serial.print(","); Serial.print(data.currentY); Serial.println(")");
  Serial.print("Cells visited: "); Serial.println(data.cellsVisited);
  
  // Restore maze data
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      maze[x][y] = data.walls[x][y];
    }
  }
  
  // Restore position
  currentPos.x = data.currentX;
  currentPos.y = data.currentY;
  currentPos.dir = (Direction)data.currentDir;
  
  Serial.println("Maze loaded successfully!");
  Serial.println("================================\n");
  return true;
}

void printMazeStatus() {
  Serial.println("\n========== MAZE STATUS ==========");
  Serial.print("Current Position: ("); 
  Serial.print(currentPos.x); Serial.print(", "); 
  Serial.print(currentPos.y); Serial.print(") facing ");
  Serial.println(directionToString(currentPos.dir));
  
  Serial.println("\nFlood Fill Values:");
  for (int y = MAZE_SIZE - 1; y >= 0; y--) {
    for (int x = 0; x < MAZE_SIZE; x++) {
      if (floodFillValues[x][y] == 255) Serial.print(" XX");
      else {
        if (floodFillValues[x][y] < 10) Serial.print("  ");
        else if (floodFillValues[x][y] < 100) Serial.print(" ");
        // Serial.print(floodFillValues[x][y]);
      }
      // Serial.print(" ");
    }
    Serial.println();
  }
  Serial.println("================================\n");
}

void maze_exploration_step() {

  // Periodic EEPROM save (every 10 seconds)
  if (millis() - lastSaveTime >= SAVE_INTERVAL_MS) {
    saveMazeToEEPROM();
    lastSaveTime = millis();
  }
  
  // 1. Scan walls at current position
  scanAndMapWalls();
  
  // 2. Check if reached goal
  if (reachedGoal()) {
    Serial.println("\n*** GOAL REACHED! ***");
    MotorStop();

    // Final save
    saveMazeToEEPROM();

    printMazeStatus();
    // You can add logic here to return to start or stop
    delay(5000);
    return;
  }
  
  // 3. Update flood fill values
  floodFill();
  
  // 4. Choose next direction
  //Direction nextDir = chooseNextDirection();
  // Direction nextDir = chooseNextDirectionLeftHand();
  // Direction nextDir = chooseNextDirectionPriority();

  Direction nextDir = chooseNextDirectionPriorityRFL();
  
  // 5. Orient to that direction
  orientToDirection(nextDir);
  
  // 6. Move forward one cell
  moveForwardOneCell();
  
  // 7. Print status
  printMazeStatus();
  
  delay(500);  // Small delay between moves
}

void maze_exploration_setup() {
  Serial.begin(9600);
  while (!Serial) { ; }  // Wait for serial connection
  
  Serial.println("\n\n========================================");
  Serial.println("    MAZE MAPPING & EXPLORATION");
  Serial.println("         9x9 Maze Solver");
  Serial.println("========================================\n");
  
  MotorInit();
  EncoderInit();
  
  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN, OUTPUT); pinMode(US_LEFT_ECHO_PIN, INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);
  
  // Initialize maze (no walls, not visited)
  for (int i = 0; i < MAZE_SIZE; i++) {
    for (int j = 0; j < MAZE_SIZE; j++) {
      maze[i][j] = 0;
    }
  }
  
  //Add boundary walls
  for (int i = 0; i < MAZE_SIZE; i++) {
    setWall(i, 0, SOUTH);           // Bottom boundary
    setWall(i, MAZE_SIZE-1, NORTH); // Top boundary
    setWall(0, i, WEST);            // Left boundary
    setWall(MAZE_SIZE-1, i, EAST);  // Right boundary
  }
  
  Serial.print("Starting position: (0, 0) facing NORTH\n");
  Serial.print("Goal position: ("); 
  Serial.println("\nStarting exploration in 3 seconds...");
  
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH); delay(500);
    digitalWrite(LED_BUILTIN, LOW); delay(500);
  }

  // Initialize save timer
  lastSaveTime = millis();
  
  Serial.println("GO!\n");
}

// ==================== WRAPPERS FOR INTEGRATION ====================
void wall_following_setup() {
  maze_exploration_setup();
}

void wall_following_step() {
  maze_exploration_step();
}