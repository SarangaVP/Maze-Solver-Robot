// #include <Arduino.h>
// #include <EEPROM.h>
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

// // --- WALL TRACKING DATA STRUCTURE ---
// #define MAX_WAYPOINTS 100  // Maximum number of waypoints to store
// struct WallSnapshot {
//   bool leftWall;
//   bool frontWall;
//   bool rightWall;
//   long encoderCount;  // Store encoder count at this snapshot
// };

// WallSnapshot wallStack[MAX_WAYPOINTS];
// int stackIndex = 0;  // Current position in stack

// // Variables for tracking distance checkpoints
// long lastCheckpointEncoder = 0;
// const long CHECKPOINT_INTERVAL = 550;  // 550 encoder pulses = ~25cm
// bool pauseCheckpoints = false;  // Flag to pause checkpoint tracking during turns

// // --- EEPROM STORAGE CONSTANTS ---
// #define EEPROM_START_ADDRESS 0
// #define EEPROM_MAGIC_NUMBER 0xABCD  // Magic number to verify valid data
// #define EEPROM_HEADER_SIZE 4        // 2 bytes for magic + 2 bytes for count

// // EEPROM Memory Map:
// // Address 0-1: Magic number (0xABCD) to verify valid data
// // Address 2-3: Stack index (number of waypoints stored)
// // Address 4+:  WallSnapshot array (each snapshot = 8 bytes)
// // -----------------------------------------

// // --- EEPROM FUNCTIONS ---

// // Save the entire wall stack to EEPROM
// void saveWallStackToEEPROM() {
//   int addr = EEPROM_START_ADDRESS;
  
//   // Write magic number (2 bytes)
//   EEPROM.put(addr, EEPROM_MAGIC_NUMBER);
//   addr += 2;
  
//   // Write stack index (2 bytes)
//   EEPROM.put(addr, stackIndex);
//   addr += 2;
  
//   // Write each wall snapshot (8 bytes each: 3 bool + 1 long)
//   for (int i = 0; i < stackIndex; i++) {
//     EEPROM.put(addr, wallStack[i]);
//     addr += sizeof(WallSnapshot);
//   }
  
//   Serial.println("\n*** Wall stack saved to EEPROM ***");
//   Serial.print("Saved ");
//   Serial.print(stackIndex);
//   Serial.println(" waypoints");
// }

// // Load wall stack from EEPROM
// bool loadWallStackFromEEPROM() {
//   int addr = EEPROM_START_ADDRESS;
//   uint16_t magicCheck;
  
//   // Read and verify magic number
//   EEPROM.get(addr, magicCheck);
//   addr += 2;
  
//   if (magicCheck != EEPROM_MAGIC_NUMBER) {
//     Serial.println("No valid data in EEPROM (magic number mismatch)");
//     return false;
//   }
  
//   // Read stack index
//   EEPROM.get(addr, stackIndex);
//   addr += 2;
  
//   // Validate stack index
//   if (stackIndex < 0 || stackIndex > MAX_WAYPOINTS) {
//     Serial.println("Invalid stack index in EEPROM");
//     stackIndex = 0;
//     return false;
//   }
  
//   // Read each wall snapshot
//   for (int i = 0; i < stackIndex; i++) {
//     EEPROM.get(addr, wallStack[i]);
//     addr += sizeof(WallSnapshot);
//   }
  
//   Serial.println("\n*** Wall stack loaded from EEPROM ***");
//   Serial.print("Loaded ");
//   Serial.print(stackIndex);
//   Serial.println(" waypoints");
  
//   return true;
// }

// // Clear EEPROM data (reset magic number)
// void clearEEPROMData() {
//   EEPROM.put(EEPROM_START_ADDRESS, (uint16_t)0x0000);
//   stackIndex = 0;
//   Serial.println("EEPROM data cleared");
// }

// // Calculate available EEPROM space
// int getAvailableEEPROMSpace() {
//   int usedBytes = EEPROM_HEADER_SIZE + (stackIndex * sizeof(WallSnapshot));
//   int totalEEPROM = EEPROM.length();
//   return totalEEPROM - usedBytes;
// }

// // Check if there's space for more waypoints
// bool canAddMoreWaypoints() {
//   return (stackIndex < MAX_WAYPOINTS) && 
//          (getAvailableEEPROMSpace() >= (int)sizeof(WallSnapshot));
// }

// // -----------------------------------------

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

// // Function to add wall snapshot to stack
// void addWallSnapshot(bool left, bool front, bool right) {
//   if (!canAddMoreWaypoints()) {
//     Serial.println("WARNING: Cannot add more waypoints (memory full)");
//     return;
//   }
  
//   if (stackIndex < MAX_WAYPOINTS) {
//     wallStack[stackIndex].leftWall = left;
//     wallStack[stackIndex].frontWall = front;
//     wallStack[stackIndex].rightWall = right;
//     wallStack[stackIndex].encoderCount = (getLeftEncoderCount() + getRightEncoderCount()) / 2;
//     stackIndex++;
    
//     Serial.print("Checkpoint ");
//     Serial.print(stackIndex);
//     Serial.print(": ");
//     if (left) Serial.print("L,");
//     if (front) Serial.print("F,");
//     if (right) Serial.print("R");
//     if (!left && !front && !right) Serial.print("NONE");
//     Serial.println();
//   }
// }

// // Function to display complete wall stack
// void displayWallStack() {
//   Serial.println("\n========== WALL STACK (PATH MAP) ==========");
//   Serial.print("Total Checkpoints: ");
//   Serial.println(stackIndex);
//   Serial.println("Format: Checkpoint# [Encoder] -> Walls");
//   Serial.println("-------------------------------------------");
  
//   for (int i = 0; i < stackIndex; i++) {
//     Serial.print("Point ");
//     Serial.print(i + 1);
//     Serial.print(" [");
//     Serial.print(wallStack[i].encoderCount);
//     Serial.print("]: ");
    
//     bool hasWall = false;
//     if (wallStack[i].leftWall) {
//       Serial.print("L");
//       hasWall = true;
//     }
//     if (wallStack[i].frontWall) {
//       if (hasWall) Serial.print(",");
//       Serial.print("F");
//       hasWall = true;
//     }
//     if (wallStack[i].rightWall) {
//       if (hasWall) Serial.print(",");
//       Serial.print("R");
//       hasWall = true;
//     }
//     if (!hasWall) {
//       Serial.print("NONE");
//     }
//     Serial.println();
//   }
//   Serial.println("===========================================\n");
  
//   // Show EEPROM usage stats
//   Serial.print("EEPROM Usage: ");
//   int usedBytes = EEPROM_HEADER_SIZE + (stackIndex * sizeof(WallSnapshot));
//   Serial.print(usedBytes);
//   Serial.print(" / ");
//   Serial.print(EEPROM.length());
//   Serial.print(" bytes (");
//   Serial.print((usedBytes * 100) / EEPROM.length());
//   Serial.println("%)");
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
//   pauseCheckpoints = true;  // PAUSE checkpoint tracking during turn
  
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
  
//   resetEncoders(); // Reset after completion
//   lastCheckpointEncoder = 0;  // Reset checkpoint reference after turn
//   pauseCheckpoints = false;  // RESUME checkpoint tracking
// }
// // -----------------------------------------



// void wall_following_step(){


//   SensorReadings readings = getAveragedSensorReadings();
//   float dF = readings.dF;
//   float dL = readings.dL;
//   float dR = readings.dR;
  
//   // --- CHECK IF CHECKPOINT REACHED (Every 550 encoder pulses) ---
//   // Only track checkpoints during straight line movement (not during turns)
//   if (!pauseCheckpoints) {
//     long currentEncoder = (getLeftEncoderCount() + getRightEncoderCount()) / 2;
//     if (currentEncoder - lastCheckpointEncoder >= CHECKPOINT_INTERVAL) {
//       bool leftWallPresent = (dL < WALL_PRESENT_CM);
//       bool frontWallPresent = (dF < WALL_PRESENT_CM);
//       bool rightWallPresent = (dR < WALL_PRESENT_CM);
      
//       addWallSnapshot(leftWallPresent, frontWallPresent, rightWallPresent);
//       lastCheckpointEncoder = currentEncoder;
//     }
//   }
//   // ---------------------------------------------------------------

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

//   // --- MODIFIED IR DETECTION: STOP, SAVE TO EEPROM, AND DISPLAY STACK ---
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
//         // DESTINATION REACHED - STOP, SAVE, AND DISPLAY
//         MotorStop();
//         delay(500);
        
//         Serial.println("\n\n*** DESTINATION REACHED! ***");
        
//         // Save to EEPROM before displaying
//         saveWallStackToEEPROM();
//         delay(100);
        
//         // Display the stack
//         displayWallStack();
        
//         // Blink LED to indicate completion
//         for (int i = 0; i < 5; i++) {
//           digitalWrite(LED_BUILTIN, HIGH);
//           delay(200);
//           digitalWrite(LED_BUILTIN, LOW);
//           delay(200);
//         }
        
//         Serial.println("\nData saved to EEPROM. Power cycle to test retrieval.");
        
//         // Stay stopped - infinite loop
//         while(1) {
//           delay(1000);
//         }
//       }
//     }
//   }
//   // ---------------------------------------------------------------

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
//         pauseCheckpoints = true;  // Pause before turn
//         MotorDrive(60, 60);
//         delay(800); //800
//         Pivot90(true); // *** ENCODER-BASED PIVOT LEFT ***
//         MotorDrive(80, 80);
//         delay(NUDGE_MS);
//         ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//         return;
//       } else if (rightOpen && frontOpen && !leftOpen) {
//         // Right and front open, but left blocked - choose RIGHT (since can't go left)
//         pauseCheckpoints = true;  // Pause before turn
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
//         pauseCheckpoints = true;  // Pause before turn
//         MotorDrive(60, 60);
//         delay(800);
//         Pivot90(false); // *** ENCODER-BASED PIVOT RIGHT ***
//         MotorDrive(80, 80);
//         delay(NUDGE_MS);
//         ignoreTurnUntil = millis() + TURN_IGNORE_MS;
//         return;
//       } else if (leftOpen && frontOpen && !rightOpen) {
//         // Left and front open, but right blocked - choose LEFT (since can't go right)
//         pauseCheckpoints = true;  // Pause before turn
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
//       pauseCheckpoints = true;  // Pause during backup
//       MotorDrive(BACKUP_PWM, BACKUP_PWM);
//       delay(220);
//       // Time-based U-turn pivot (can be made encoder-based if needed)
//       MotorDrive(80, -80); 
//       delay(960);
//       MotorDrive(80, 80);
//       delay(40);
//       resetEncoders();
//       lastCheckpointEncoder = 0;
//       pauseCheckpoints = false;  // Resume after maneuver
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
  
//   // Initialize wall tracking
//   stackIndex = 0;
//   lastCheckpointEncoder = 0;
//   resetEncoders();  // Start from zero

//   pinMode(LED_BUILTIN, OUTPUT);
//   for (int i=0;i<2;i++){ digitalWrite(LED_BUILTIN, HIGH); delay(120);
//                          digitalWrite(LED_BUILTIN, LOW);  delay(120); }

//   Serial.begin(9600);
//   Serial.println("Wall Following Mode Started");
//   Serial.println("Tracking walls every 550 encoder pulses (~25cm)");
//   Serial.println("Format: L=Left, F=Front, R=Right");
  
//   // --- NEW: TRY TO LOAD PREVIOUS DATA FROM EEPROM ---
//   Serial.println("\nChecking for saved data in EEPROM...");
//   if (loadWallStackFromEEPROM()) {
//     displayWallStack();
//     Serial.println("\nPrevious map loaded! Starting new run (will overwrite on completion)");
//     // Clear for fresh run
//     stackIndex = 0;
//     resetEncoders();
//     lastCheckpointEncoder = 0;
//   } else {
//     Serial.println("No previous data found. Starting fresh.");
//   }
  
//   Serial.println("----------------------------------------------");
// }
#include <Arduino.h>
#include <EEPROM.h>
#include "../include/modes.h"
#include "../include/config.h"   

// 🔒 New global flag to tell main.cpp that destination is reached
volatile bool g_destinationReached = false;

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

// --- WALL TRACKING DATA STRUCTURE ---
#define MAX_WAYPOINTS 100  // Maximum number of waypoints to store
struct WallSnapshot {
  bool leftWall;
  bool frontWall;
  bool rightWall;
  long encoderCount;  // Store encoder count at this snapshot
};

WallSnapshot wallStack[MAX_WAYPOINTS];
int stackIndex = 0;  // Current position in stack

// Variables for tracking distance checkpoints
long lastCheckpointEncoder = 0;
const long CHECKPOINT_INTERVAL = 550;  // 550 encoder pulses = ~25cm
bool pauseCheckpoints = false;  // Flag to pause checkpoint tracking during turns

// --- EEPROM STORAGE CONSTANTS ---
#define EEPROM_START_ADDRESS 0
#define EEPROM_MAGIC_NUMBER 0xABCD  // Magic number to verify valid data
#define EEPROM_HEADER_SIZE 4        // 2 bytes for magic + 2 bytes for count

// EEPROM Memory Map:
// Address 0-1: Magic number (0xABCD) to verify valid data
// Address 2-3: Stack index (number of waypoints stored)
// Address 4+:  WallSnapshot array (each snapshot = 8 bytes)
// -----------------------------------------

// --- EEPROM FUNCTIONS ---

// Save the entire wall stack to EEPROM
void saveWallStackToEEPROM() {
  int addr = EEPROM_START_ADDRESS;
  
  // Write magic number (2 bytes)
  EEPROM.put(addr, EEPROM_MAGIC_NUMBER);
  addr += 2;
  
  // Write stack index (2 bytes)
  EEPROM.put(addr, stackIndex);
  addr += 2;
  
  // Write each wall snapshot (8 bytes each: 3 bool + 1 long)
  for (int i = 0; i < stackIndex; i++) {
    EEPROM.put(addr, wallStack[i]);
    addr += sizeof(WallSnapshot);
  }
  
  Serial.println("\n*** Wall stack saved to EEPROM ***");
  Serial.print("Saved ");
  Serial.print(stackIndex);
  Serial.println(" waypoints");
}

// Load wall stack from EEPROM
bool loadWallStackFromEEPROM() {
  int addr = EEPROM_START_ADDRESS;
  uint16_t magicCheck;
  
  // Read and verify magic number
  EEPROM.get(addr, magicCheck);
  addr += 2;
  
  if (magicCheck != EEPROM_MAGIC_NUMBER) {
    Serial.println("No valid data in EEPROM (magic number mismatch)");
    return false;
  }
  
  // Read stack index
  EEPROM.get(addr, stackIndex);
  addr += 2;
  
  // Validate stack index
  if (stackIndex < 0 || stackIndex > MAX_WAYPOINTS) {
    Serial.println("Invalid stack index in EEPROM");
    stackIndex = 0;
    return false;
  }
  
  // Read each wall snapshot
  for (int i = 0; i < stackIndex; i++) {
    EEPROM.get(addr, wallStack[i]);
    addr += sizeof(WallSnapshot);
  }
  
  Serial.println("\n*** Wall stack loaded from EEPROM ***");
  Serial.print("Loaded ");
  Serial.print(stackIndex);
  Serial.println(" waypoints");
  
  return true;
}

// Clear EEPROM data (reset magic number)
void clearEEPROMData() {
  EEPROM.put(EEPROM_START_ADDRESS, (uint16_t)0x0000);
  stackIndex = 0;
  Serial.println("EEPROM data cleared");
}

// Calculate available EEPROM space
int getAvailableEEPROMSpace() {
  int usedBytes = EEPROM_HEADER_SIZE + (stackIndex * sizeof(WallSnapshot));
  int totalEEPROM = EEPROM.length();
  return totalEEPROM - usedBytes;
}

// Check if there's space for more waypoints
bool canAddMoreWaypoints() {
  return (stackIndex < MAX_WAYPOINTS) && 
         (getAvailableEEPROMSpace() >= (int)sizeof(WallSnapshot));
}

// -----------------------------------------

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

// Function to add wall snapshot to stack
void addWallSnapshot(bool left, bool front, bool right) {
  if (!canAddMoreWaypoints()) {
    Serial.println("WARNING: Cannot add more waypoints (memory full)");
    return;
  }
  
  if (stackIndex < MAX_WAYPOINTS) {
    wallStack[stackIndex].leftWall = left;
    wallStack[stackIndex].frontWall = front;
    wallStack[stackIndex].rightWall = right;
    wallStack[stackIndex].encoderCount = (getLeftEncoderCount() + getRightEncoderCount()) / 2;
    stackIndex++;
    
    Serial.print("Checkpoint ");
    Serial.print(stackIndex);
    Serial.print(": ");
    if (left) Serial.print("L,");
    if (front) Serial.print("F,");
    if (right) Serial.print("R");
    if (!left && !front && !right) Serial.print("NONE");
    Serial.println();
  }
}

// Function to display complete wall stack
void displayWallStack() {
  Serial.println("\n========== WALL STACK (PATH MAP) ==========");
  Serial.print("Total Checkpoints: ");
  Serial.println(stackIndex);
  Serial.println("Format: Checkpoint# [Encoder] -> Walls");
  Serial.println("-------------------------------------------");
  
  for (int i = 0; i < stackIndex; i++) {
    Serial.print("Point ");
    Serial.print(i + 1);
    Serial.print(" [");
    Serial.print(wallStack[i].encoderCount);
    Serial.print("]: ");
    
    bool hasWall = false;
    if (wallStack[i].leftWall) {
      Serial.print("L");
      hasWall = true;
    }
    if (wallStack[i].frontWall) {
      if (hasWall) Serial.print(",");
      Serial.print("F");
      hasWall = true;
    }
    if (wallStack[i].rightWall) {
      if (hasWall) Serial.print(",");
      Serial.print("R");
      hasWall = true;
    }
    if (!hasWall) {
      Serial.print("NONE");
    }
    Serial.println();
  }
  Serial.println("===========================================\n");
  
  // Show EEPROM usage stats
  Serial.print("EEPROM Usage: ");
  int usedBytes = EEPROM_HEADER_SIZE + (stackIndex * sizeof(WallSnapshot));
  Serial.print(usedBytes);
  Serial.print(" / ");
  Serial.print(EEPROM.length());
  Serial.print(" bytes (");
  Serial.print((usedBytes * 100) / EEPROM.length());
  Serial.println("%)");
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
const unsigned long TURN_IGNORE_MS = 300;  // 300 ms after a turn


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
  pauseCheckpoints = true;  // PAUSE checkpoint tracking during turn
  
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
  
  resetEncoders(); // Reset after completion
  lastCheckpointEncoder = 0;  // Reset checkpoint reference after turn
  pauseCheckpoints = false;  // RESUME checkpoint tracking
}
// -----------------------------------------



void wall_following_step(){

  SensorReadings readings = getAveragedSensorReadings();
  float dF = readings.dF;
  float dL = readings.dL;
  float dR = readings.dR;
  
  // --- CHECK IF CHECKPOINT REACHED (Every 550 encoder pulses) ---
  // Only track checkpoints during straight line movement (not during turns)
  if (!pauseCheckpoints) {
    long currentEncoder = (getLeftEncoderCount() + getRightEncoderCount()) / 2;
    if (currentEncoder - lastCheckpointEncoder >= CHECKPOINT_INTERVAL) {
      bool leftWallPresent = (dL < WALL_PRESENT_CM);
      bool frontWallPresent = (dF < WALL_PRESENT_CM);
      bool rightWallPresent = (dR < WALL_PRESENT_CM);
      
      addWallSnapshot(leftWallPresent, frontWallPresent, rightWallPresent);
      lastCheckpointEncoder = currentEncoder;
    }
  }
  // ---------------------------------------------------------------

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

  // --- MODIFIED IR DETECTION: STOP, SAVE TO EEPROM, AND DISPLAY STACK ---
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
        // DESTINATION REACHED - STOP, SAVE, AND DISPLAY
        MotorStop();
        delay(500);
        
        Serial.println("\n\n*** DESTINATION REACHED! ***");
        
        // Save to EEPROM before displaying
        saveWallStackToEEPROM();
        delay(100);
        
        // Display the stack
        displayWallStack();
        
        // Blink LED to indicate completion
        for (int i = 0; i < 5; i++) {
          digitalWrite(LED_BUILTIN, HIGH);
          delay(200);
          digitalWrite(LED_BUILTIN, LOW);
          delay(200);
        }
        
        Serial.println("\nData saved to EEPROM. Power cycle to test retrieval.");
        
        // 🔒 Tell main.cpp to freeze mode & movement
        g_destinationReached = true;

        // Just return from this step; loop() will handle freezing
        return;
      }
    }
  }
  // ---------------------------------------------------------------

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
        pauseCheckpoints = true;  // Pause before turn
        MotorDrive(60, 60);
        delay(800); //800
        Pivot90(true); // *** ENCODER-BASED PIVOT LEFT ***
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      } else if (rightOpen && frontOpen && !leftOpen) {
        // Right and front open, but left blocked - choose RIGHT (since can't go left)
        pauseCheckpoints = true;  // Pause before turn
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
        pauseCheckpoints = true;  // Pause before turn
        MotorDrive(60, 60);
        delay(800);
        Pivot90(false); // *** ENCODER-BASED PIVOT RIGHT ***
        MotorDrive(80, 80);
        delay(NUDGE_MS);
        ignoreTurnUntil = millis() + TURN_IGNORE_MS;
        return;
      } else if (leftOpen && frontOpen && !rightOpen) {
        // Left and front open, but right blocked - choose LEFT (since can't go right)
        pauseCheckpoints = true;  // Pause before turn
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
      pauseCheckpoints = true;  // Pause during backup
      MotorDrive(BACKUP_PWM, BACKUP_PWM);
      delay(220);
      // Time-based U-turn pivot (can be made encoder-based if needed)
      MotorDrive(80, -80); 
      delay(960);
      MotorDrive(80, 80);
      delay(40);
      resetEncoders();
      lastCheckpointEncoder = 0;
      pauseCheckpoints = false;  // Resume after maneuver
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
      float err = (dL - TARGET_LEFT_CM);  // Positive = too far, negative = too close
      steer = -(int)(KP_SIDE * err);      // Negative steer = turn left toward wall
      
    } else if (mode == MODE_RIGHT && rightFollow){
      // Right wall following - maintain target distance  
      float err = (TARGET_RIGHT_CM - dR); // Positive = too far, negative = too close
      steer = (int)(KP_SIDE * err);       // Positive steer = turn right toward wall  
    } 
  } else {
    steer = 0; // During ignore period, do not steer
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
  EncoderInit(); // *** Initialize encoders ***

  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN,  OUTPUT); pinMode(US_LEFT_ECHO_PIN,  INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);

  // init IR bar for bridge detection
  wf_irInitOnce();

  // NEW: Initialize startup timing
  startTime = millis();
  startupComplete = false;
  
  // Initialize wall tracking
  stackIndex = 0;
  lastCheckpointEncoder = 0;
  resetEncoders();  // Start from zero

  // Reset destination flag for a fresh wall-following run
  g_destinationReached = false;

  pinMode(LED_BUILTIN, OUTPUT);
  for (int i=0;i<2;i++){ digitalWrite(LED_BUILTIN, HIGH); delay(120);
                         digitalWrite(LED_BUILTIN, LOW);  delay(120); }

  Serial.begin(9600);
  Serial.println("Wall Following Mode Started");
  Serial.println("Tracking walls every 550 encoder pulses (~25cm)");
  Serial.println("Format: L=Left, F=Front, R=Right");
  
  // --- NEW: TRY TO LOAD PREVIOUS DATA FROM EEPROM ---
  Serial.println("\nChecking for saved data in EEPROM...");
  if (loadWallStackFromEEPROM()) {
    displayWallStack();
    Serial.println("\nPrevious map loaded! Starting new run (will overwrite on completion)");
    // Clear for fresh run
    stackIndex = 0;
    resetEncoders();
    lastCheckpointEncoder = 0;
  } else {
    Serial.println("No previous data found. Starting fresh.");
  }
  
  Serial.println("----------------------------------------------");
}
