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
#define ENCODER_COUNTS_PER_CELL 525  // Encoder counts for 25cm / 530 525

// Goal can be center (4,4) or custom position
#define GOAL_X 2
#define GOAL_Y 2


// ==================== WHITE TILE DETECTION (REUSING IR SENSORS) ====================
bool whiteGoalFound = false;
int whiteGoalX = -1;
int whiteGoalY = -1;

// Initialize IR sensors (if not already done)
static void wfe_irInitOnce() {
  static bool inited = false; 
  if (inited) return; 
  inited = true;
  pinMode(IR_LED_ENABLE_PIN, OUTPUT);
  digitalWrite(IR_LED_ENABLE_PIN, HIGH);   
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    pinMode(IR_SENSOR_PINS[i], INPUT);
  }
}

static uint8_t wfe_readIRSensors() {
  uint8_t s = 0;
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    if (digitalRead(IR_SENSOR_PINS[i]) == LOW) s |= (1 << i);
  }
  return s;
}

bool isWhiteTile() {
  uint8_t s = wfe_readIRSensors();
  
  // Count how many sensors detect white
  uint8_t whiteCount = 0;
  for (int i = 0; i < 8; i++) {
    whiteCount += ((s >> i) & 0x01);
  }
  
  // White tile: Most or all sensors should detect white
  const uint8_t WHITE_THRESHOLD = 3;
  
  bool isWhite = (whiteCount >= WHITE_THRESHOLD);
  
  if (isWhite) {
    Serial.println("*** WHITE TILE DETECTED! ***");
    Serial.print("White sensors: "); Serial.print(whiteCount);
    Serial.println("/8");
  }
  
  return isWhite;
}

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
const int   BASE_PWM         = 70;   // nominal forward speed 70
const int   BASE_PWM_MIN     = 55;   // min speed when slowing 55
const float KP_SIDE          = 1.5f; // gain when following single wall 2
const float KP_CENTER        = 6.0f; // gain when centering (dR - dL)
const int   MAX_STEER_PWM    = 50;   // steering clamp
const float TARGET_LEFT_CM   = 6.3f; // desired gap when left-only
const float TARGET_RIGHT_CM  = 6.3f; // desired gap when right-only
const float FRONT_STOP_CM    = 7.0f; // pivot if closer than this
const float FRONT_SLOW_CM    = 25.0f; // start slowing before stop
const float WALL_PRESENT_CM  = 13.0f; // consider a wall "present" if < this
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
  unsigned long dur = pulseIn(echo, HIGH, 15000UL);  //30000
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
  Pivot90(true);
  currentPos.dir = (Direction)((currentPos.dir + 3) % 4);  // -1 mod 4
}

void turnRight() {
  Pivot90(false);
  currentPos.dir = (Direction)((currentPos.dir + 1) % 4);
}

void turnAround() {
  turnRight();
  delay(100);
  turnRight();
}

void moveForwardOneCell() {
  resetEncoders();
  
  unsigned long lastSensorRead = 0;
  const unsigned long SENSOR_INTERVAL = 1; 
  const unsigned long CORRECT_INTERVAL = 2;

  // FIX: Pre-read sensors to stabilize
  usReadCM(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
  usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
  delay(10);  // Small stabilization delay
  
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

      // ADD THIS: Print sensor values
      Serial.print("L: "); Serial.print(dL, 1);
      Serial.print(" R: "); Serial.print(dR, 1);
      Serial.println();
      
      bool leftWall = (dL < WALL_PRESENT_CM);
      bool rightWall = (dR < WALL_PRESENT_CM);
      
      if (leftWall && rightWall) {
        float err = (dL - dR);  // Positive = closer to right wall
        steer = (int)(KP_CENTER * err);
      } else if (leftWall) {
        // Only left wall - maintain target distance
        // float err = (dL - TARGET_LEFT_CM);  // Positive = too far from wall
        // steer = -(int)(KP_SIDE * err);      // Negative = turn left toward wall
        float err = (dL - TARGET_LEFT_CM);  // Positive = too far from left wall
        steer = (int)(KP_SIDE * err);       // FIXED: Positive steer = turn right (away from left wall when too close)
      } else if (rightWall) {
        // Only right wall - maintain target distance
        // float err = (TARGET_RIGHT_CM - dR);  // Positive = too far from wall
        // steer = (int)(KP_SIDE * err);        // Positive = turn right toward wall
        float err = (dR - TARGET_RIGHT_CM);  // FIXED: Positive = too far from right wall
        steer = -(int)(KP_SIDE * err);       // FIXED: Negative steer = turn left (away from right wall when too close)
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
  
  resetEncoders();
}

// ==================== WALL DETECTION & MAPPING ====================
void scanAndMapWalls() {
  Serial.println("\n=== SCANNING WALLS ===");
  SensorReadings sensors = getAveragedSensorReadings();
  
  int x = currentPos.x;
  int y = currentPos.y;
  Direction dir = currentPos.dir;
  
  bool wallFront = sensors.dF < WALL_DETECT_CM;
  bool wallLeft = sensors.dL < WALL_DETECT_CM;
  bool wallRight = sensors.dR < WALL_DETECT_CM;
  
  // Map walls relative to current direction
  Direction frontDir = dir;
  Direction leftDir = (Direction)((dir + 3) % 4);
  Direction rightDir = (Direction)((dir + 1) % 4);
  
  if (wallFront) {
    setWall(x, y, frontDir);
  }
  if (wallLeft) {
    setWall(x, y, leftDir);
  }
  if (wallRight) {
    setWall(x, y, rightDir);
  }
  
  setVisited(x, y);
}

// ==================== FLOOD FILL ALGORITHM ====================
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
  
  // If all cells visited, we're done
  if (qTail == 0) {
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
  
  // Helper function to check a direction
  auto checkDirection = [&](Direction dir, const char* name) -> int {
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
      return -1;  // Invalid
    }
    
    // Check wall
    if (hasWall(x, y, dir)) {
      return -1;  // Invalid
    }
    
    // Check if visited
    if (!isVisited(nx, ny)) {
      return 2;  // Unvisited (highest priority)
    } else {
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
    return leftDir;
  }
  if (frontScore == 2) {  // ← MOVED TO 2nd PRIORITY
    return frontDir;
  }
  if (rightScore == 2) {  // ← MOVED TO 3rd PRIORITY
    return rightDir;
  }
  if (backScore == 2) {
    return backDir;
  }
  
  // PASS 2: All neighbors visited - take first valid in NEW PRIORITY ORDER

  if (leftScore == 1) {
    return leftDir;
  }
  if (frontScore == 1) {  // ← MOVED TO 2nd PRIORITY
    return frontDir;
  }
  if (rightScore == 1) {  // ← MOVED TO 3rd PRIORITY
    return rightDir;
  }
  if (backScore == 1) {
    return backDir;
  }

  // Should never reach here
  Serial.println("ERROR: Completely trapped!");
  return frontDir;
}


Direction chooseNextDirectionPriorityRFL() {
  int x = currentPos.x;
  int y = currentPos.y;
  
  // Calculate RIGHT, FRONT, LEFT, BACK relative to current direction
  Direction rightDir = (Direction)((currentPos.dir + 1) % 4);  // ← RIGHT FIRST
  Direction frontDir = currentPos.dir;                          // ← FRONT SECOND
  Direction leftDir = (Direction)((currentPos.dir + 3) % 4);   // ← LEFT THIRD
  Direction backDir = (Direction)((currentPos.dir + 2) % 4);   // ← BACK LAST
  
  // Helper function to check a direction
  auto checkDirection = [&](Direction dir, const char* name) -> int {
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
      return -1;  // Invalid
    }
    
    // Check wall
    if (hasWall(x, y, dir)) {
      return -1;  // Invalid
    }
    
    // Check if visited
    if (!isVisited(nx, ny)) {
      return 2;  // Unvisited (highest priority)
    } else {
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
    return rightDir;
  }
  if (frontScore == 2) {
    return frontDir;
  }
  if (leftScore == 2) {
    return leftDir;
  }
  if (backScore == 2) {
    return backDir;
  }
  
  // PASS 2: All neighbors visited - backtrack in same priority order
  
  if (rightScore == 1) {
    return rightDir;
  }
  if (frontScore == 1) {
    return frontDir;
  }
  if (leftScore == 1) {
    return leftDir;
  }
  if (backScore == 1) {
    return backDir;
  }
  
  // Should never reach here
  Serial.println("ERROR: Completely trapped!");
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
  uint16_t magic;           
  uint8_t mazeSize;        
  uint8_t currentX, currentY;   
  uint8_t currentDir;     
  uint8_t cellsVisited;     
  uint32_t explorationTime; 
  uint8_t walls[MAZE_SIZE][MAZE_SIZE]; 
  bool goalFound;         
  int8_t goalX, goalY;   
};

void saveMazeToEEPROM() {
  MazeData data;
  data.magic = EEPROM_MAGIC;
  data.mazeSize = MAZE_SIZE;
  data.currentX = currentPos.x;
  data.currentY = currentPos.y;
  data.currentDir = (uint8_t)currentPos.dir;
  data.explorationTime = millis() / 1000;  // Convert to seconds

  // Save goal information
  data.goalFound = whiteGoalFound;
  data.goalX = whiteGoalX;
  data.goalY = whiteGoalY;
  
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

  if (data.goalFound) {
    Serial.print("[EEPROM] WHITE GOAL at: (");
    Serial.print(data.goalX); Serial.print(","); Serial.print(data.goalY);
    Serial.println(")");
  }
}

bool loadMazeFromEEPROM() {
  MazeData data;
  EEPROM.get(EEPROM_START_ADDR, data);
  
  // Check magic number
  if (data.magic != EEPROM_MAGIC) {
    return false;
  }
  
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

  return true;
}

void maze_exploration_step() {

  // Periodic EEPROM save (every 10 seconds)
  if (millis() - lastSaveTime >= SAVE_INTERVAL_MS) {
    saveMazeToEEPROM();
    lastSaveTime = millis();
  }
  
  // 1. Scan walls at current position
  scanAndMapWalls();

  // ★ NEW: Check for white tile at current position (after entering cell)
  if (!whiteGoalFound && !(currentPos.x == 0 && currentPos.y == 0)) {
    // Use debouncing like bridge detection
    static uint8_t whiteHitCount = 0;
    const uint8_t WHITE_REQUIRED = 1;  // Must detect 3 times to confirm
    
    if (isWhiteTile()) {
      if (whiteHitCount < WHITE_REQUIRED) {
        whiteHitCount++;
      }
      
      if (whiteHitCount >= WHITE_REQUIRED) {
        // Confirmed white tile!
        whiteGoalFound = true;
        whiteGoalX = currentPos.x;
        whiteGoalY = currentPos.y;
        whiteHitCount = 0;  // Reset counter
        
        // Immediate save when goal is found
        saveMazeToEEPROM();
        
        // Visual feedback - blink LED rapidly
        for (int i = 0; i < 10; i++) {
          digitalWrite(LED_BUILTIN, HIGH);
          delay(100);
          digitalWrite(LED_BUILTIN, LOW);
          delay(100);
        }
      }
    } else {
      // Not white - reset counter
      whiteHitCount = 0;
    }
  }
  
  // 2. Check if reached goal
  if (reachedGoal()) {
    Serial.println("GOAL REACHED!");
    MotorStop();

    // Final save
    saveMazeToEEPROM();

    delay(1000);
    return;
  }
  
  // 3. Update flood fill values
  floodFill();
  
  // 4. Choose next direction
  Direction nextDir = chooseNextDirectionPriorityRFL();
  
  // 5. Orient to that direction
  orientToDirection(nextDir);
  
  // 6. Move forward one cell
  moveForwardOneCell();
  
  delay(500);  // Small delay between moves
}

void maze_exploration_setup() {
  Serial.begin(9600);
  while (!Serial) { ; }  // Wait for serial connection
  
  MotorInit();
  EncoderInit();
  
  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN, OUTPUT); pinMode(US_LEFT_ECHO_PIN, INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);

  // Initialize IR sensors for white tile detection
  wfe_irInitOnce();
  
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
  
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH); delay(500);
    digitalWrite(LED_BUILTIN, LOW); delay(500);
  }

  // Initialize save timer
  lastSaveTime = millis();

}


// ==================== SPEED RUN PHASE ====================
bool speedRunMode = false;
bool speedRunComplete = false;

// Flood fill for speed run (targets the white goal)
void floodFillToGoal(int goalX, int goalY) {
  // Initialize all cells to max value
  for (int i = 0; i < MAZE_SIZE; i++) {
    for (int j = 0; j < MAZE_SIZE; j++) {
      floodFillValues[i][j] = 255;
    }
  }
  
  // Goal cell is 0
  floodFillValues[goalX][goalY] = 0;
  
  // Queue for BFS
  int queueX[MAZE_SIZE * MAZE_SIZE];
  int queueY[MAZE_SIZE * MAZE_SIZE];
  int qHead = 0, qTail = 0;
  
  queueX[qTail] = goalX;
  queueY[qTail] = goalY;
  qTail++;
  
  // BFS from goal
  while (qHead < qTail) {
    int x = queueX[qHead];
    int y = queueY[qHead];
    qHead++;
    
    uint8_t currentValue = floodFillValues[x][y];
    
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

Direction chooseNextDirectionSpeedRun() {
  int x = currentPos.x;
  int y = currentPos.y;
  
  Direction bestDir = currentPos.dir;
  uint8_t minFlood = 255;
  
  int dx[] = {0, 1, 0, -1};
  int dy[] = {1, 0, -1, 0};
  Direction dirs[] = {NORTH, EAST, SOUTH, WEST};
  
  for (int i = 0; i < 4; i++) {
    int nx = x + dx[i];
    int ny = y + dy[i];
    
    if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
    if (hasWall(x, y, dirs[i])) continue;
    
    uint8_t neighborFlood = floodFillValues[nx][ny];
    
    if (neighborFlood < minFlood) {
      minFlood = neighborFlood;
      bestDir = dirs[i];
    }
  }
  
  return bestDir;
}

void moveForwardOneCellFast() {
  resetEncoders();
  
  const int SPEED_RUN_PWM = 70;  // Faster speed for speed run
  const unsigned long CORRECT_INTERVAL = 2;
  // unsigned long lastSensorRead = 0;

   // FIX: Initialize lastSensorRead to current time to prevent immediate correction
  unsigned long lastSensorRead = millis();
  
  // FIX: Take initial sensor reading before starting movement
  float initialL = usReadCM(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
  float initialR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

  
  while (true) {
    long cL = labs(getLeftEncoderCount());
    long cR = labs(getRightEncoderCount());
    long avg = (cL + cR) >> 1;
    
    if (avg >= ENCODER_COUNTS_PER_CELL) break;
    
    int steer = 0;
    if (millis() - lastSensorRead >= CORRECT_INTERVAL) {
      lastSensorRead = millis();
      
      float dL = usReadCM(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
      float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

      // ADD THIS: Print sensor values
      Serial.print("L: "); Serial.print(dL, 1);
      Serial.print(" R: "); Serial.print(dR, 1);
      Serial.println();
  
      
      bool leftWall = (dL < WALL_PRESENT_CM);
      bool rightWall = (dR < WALL_PRESENT_CM);
      
      if (leftWall && rightWall) {
        float err = (dL - dR);
        steer = (int)(KP_CENTER * err);
      } else if (leftWall) {
        float err = (dL - TARGET_LEFT_CM);
        steer = (int)(KP_SIDE * err);
      } else if (rightWall) {
        float err = (dR - TARGET_RIGHT_CM);
        steer = -(int)(KP_SIDE * err);
      }
      
      steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
    }
    
    int leftPWM = SPEED_RUN_PWM - steer;
    int rightPWM = SPEED_RUN_PWM + steer;
    MotorDrive(leftPWM, rightPWM);
    
    delayMicroseconds(700);
  }
  
  MotorStop();
  delay(50);  // Shorter delay for speed
  
  // Update position
  switch(currentPos.dir) {
    case NORTH: currentPos.y++; break;
    case EAST: currentPos.x++; break;
    case SOUTH: currentPos.y--; break;
    case WEST: currentPos.x--; break;
  }
  
  resetEncoders();
}

void speed_run_step() {
  // Check if reached white goal
  if (currentPos.x == whiteGoalX && currentPos.y == whiteGoalY) {
    MotorStop();
    speedRunComplete = true;
    
    // Victory celebration
    for (int i = 0; i < 20; i++) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(50);
      digitalWrite(LED_BUILTIN, LOW);
      delay(50);
    }
    
    while(1) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(500);
      digitalWrite(LED_BUILTIN, LOW);
      delay(500);
    }
    return;
  }
  
  // Choose next direction (follow shortest path)
  Direction nextDir = chooseNextDirectionSpeedRun();
  
  // Orient to that direction
  orientToDirection(nextDir);
  
  // Move forward fast
  moveForwardOneCellFast();
  
  delay(100);  // Shorter delay between moves
}

void speed_run_setup() {
  Serial.begin(9600);
  while (!Serial) { ; }
  
  MotorInit();
  EncoderInit();
  
  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN, OUTPUT); pinMode(US_LEFT_ECHO_PIN, INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);
  
  // Load maze from EEPROM
  MazeData data;
  EEPROM.get(EEPROM_START_ADDR, data);
  
  if (data.magic != EEPROM_MAGIC) {
    while(1) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(1000);
      digitalWrite(LED_BUILTIN, LOW);
      delay(1000);
    }
  }
  
  // Restore maze walls
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      maze[x][y] = data.walls[x][y];
    }
  }
  
  // Check if white goal was found
  if (!data.goalFound) {
    while(1) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(1000);
      digitalWrite(LED_BUILTIN, LOW);
      delay(1000);
    }
  }
  
  whiteGoalX = data.goalX;
  whiteGoalY = data.goalY;
  whiteGoalFound = true;
  
  // Reset robot position to start
  currentPos.x = 0;
  currentPos.y = 0;
  currentPos.dir = NORTH;
  
  // Calculate shortest path using flood fill
  floodFillToGoal(whiteGoalX, whiteGoalY);
  
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 5; i > 0; i--) {
    Serial.print(i); Serial.println("...");
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(500);
  }
  
  Serial.println("GO! GO! GO!\n");
  speedRunMode = true;

  resetEncoders();
}

// ==================== MODE SELECTION ====================
// enum RobotMode {
//   MODE_EXPLORATION,
//   MODE_SPEED_RUN
// };

// // SET THIS TO CHOOSE MODE
// static RobotMode currentMode = MODE_EXPLORATION; 
// //static RobotMode currentMode = MODE_SPEED_RUN;

// void wall_following_setup() {
//   if (currentMode == MODE_EXPLORATION) {
//     maze_exploration_setup();
//   } else if (currentMode == MODE_SPEED_RUN) {
//     speed_run_setup();
//   }
// }

// void wall_following_step() {
//   if (currentMode == MODE_EXPLORATION) {
//     maze_exploration_step();
//   } else if (currentMode == MODE_SPEED_RUN) {
//     speed_run_step();
//   }
// }


// ...existing code...

// ==================== MODE SELECTION ====================
// #define MODE_SELECT_PIN 50
// enum RobotMode {
//   MODE_EXPLORATION,
//   MODE_SPEED_RUN
// };

// // Read mode from digital pin instead of hardcoded variable
// RobotMode readCurrentMode() {
//   int pinState = digitalRead(MODE_SELECT_PIN);
//   return (pinState == HIGH) ? MODE_EXPLORATION : MODE_SPEED_RUN;
// }

// void wall_following_setup() {
//   // Initialize mode selection pin
//   pinMode(MODE_SELECT_PIN, INPUT_PULLUP);
  
//   // Read mode from pin
//   RobotMode currentMode = readCurrentMode();
  
//   // Visual feedback for selected mode
//   pinMode(LED_BUILTIN, OUTPUT);
//   if (currentMode == MODE_EXPLORATION) {
//     Serial.println("=== EXPLORATION MODE SELECTED ===");
//     // 3 short blinks for exploration
//     for (int i = 0; i < 3; i++) {
//       digitalWrite(LED_BUILTIN, HIGH);
//       delay(200);
//       digitalWrite(LED_BUILTIN, LOW);
//       delay(200);
//     }
//     maze_exploration_setup();
//   } else {
//     Serial.println("=== SPEED RUN MODE SELECTED ===");
//     // 3 long blinks for speed run
//     for (int i = 0; i < 3; i++) {
//       digitalWrite(LED_BUILTIN, HIGH);
//       delay(500);
//       digitalWrite(LED_BUILTIN, LOW);
//       delay(500);
//     }
//     speed_run_setup();
//   }
// }

// void wall_following_step() {
//   // Read mode from pin on every step (allows real-time switching if needed)
//   RobotMode currentMode = readCurrentMode();
  
//   if (currentMode == MODE_EXPLORATION) {
//     maze_exploration_step();
//   } else {
//     speed_run_step();
//   }
// }

// ...existing code...

//==================== MODE SELECTION ====================
#define MODE_EXPLORATION_PIN 51
#define MODE_SPEED_RUN_PIN 52

enum RobotMode {
  MODE_EXPLORATION,
  MODE_SPEED_RUN
};

// Read mode from digital pins
RobotMode readCurrentMode() {
  if (digitalRead(MODE_EXPLORATION_PIN) == HIGH) {
    return MODE_EXPLORATION;
  } else if (digitalRead(MODE_SPEED_RUN_PIN) == LOW) {
    return MODE_SPEED_RUN;
  }
  // Default to exploration if neither pressed
  return MODE_EXPLORATION;
}

void wall_following_setup() {
  // Initialize mode selection pins
  pinMode(MODE_EXPLORATION_PIN, INPUT_PULLUP);
  pinMode(MODE_SPEED_RUN_PIN, INPUT_PULLUP);
  
  // Read mode from pins
  RobotMode currentMode = readCurrentMode();
  
  // Visual feedback for selected mode
  pinMode(LED_BUILTIN, OUTPUT);
  if (currentMode == MODE_EXPLORATION) {
    Serial.println("=== EXPLORATION MODE SELECTED (Pin 51) ===");
    // 3 short blinks for exploration
    for (int i = 0; i < 3; i++) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(200);
      digitalWrite(LED_BUILTIN, LOW);
      delay(200);
    }
    maze_exploration_setup();
  } else {
    Serial.println("=== SPEED RUN MODE SELECTED (Pin 52) ===");
    // 3 long blinks for speed run
    for (int i = 0; i < 3; i++) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(500);
      digitalWrite(LED_BUILTIN, LOW);
      delay(500);
    }
    speed_run_setup();
  }
}

void wall_following_step() {
  // Read mode from pins on every step
  RobotMode currentMode = readCurrentMode();
  
  if (currentMode == MODE_EXPLORATION) {
    maze_exploration_step();
  } else {
    speed_run_step();
  }
}