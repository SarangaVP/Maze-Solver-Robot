
#include <Arduino.h>
#include "../include/modes.h"
#include "../include/config.h"
#include <EEPROM.h>


// EEPROM Configuration
#define EEPROM_START_ADDR 0
#define EEPROM_MAGIC 0xABCD  // Magic number to verify valid data

// ==================== MAZE CONFIGURATION ====================
#define MAZE_SIZE 4  // 4x4 maze
#define CELL_SIZE_CM 25.0f
#define ENCODER_COUNTS_PER_CELL 525  // Encoder counts for 25cm

#define IR_WHITE_THRESHOLD 4

bool whiteBlockFound = false;  // Track if white block was detected during exploration
int whiteBlockX = -1;          // Store white block coordinates
int whiteBlockY = -1;

// Goal is center of 4x4 maze (1,1) or can be set to (3,3) for corner
int GOAL_X = 3;
int GOAL_Y = 3;
int START_X = 0;
int START_Y = 0;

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
const int   PIVOT_PWM        = 80;
const uint16_t NUDGE_MS      = 80;
const long ENCODER_COUNTS_PER_90_DEG_LEFT = 265;
const long ENCODER_COUNTS_PER_90_DEG_RIGHT = 245;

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
#define WALL_DETECT_CM 15.0f

float usReadCM(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 30000UL);
  if (dur == 0) return 1.0f;
  return dur / 58.2f;
}

struct SensorReadings {
  float dF, dL, dR;
};


SensorReadings getAveragedSensorReadings() {
  const int NUM_SAMPLES = 3;
  float sumF = 0, sumL = 0, sumR = 0;
  delay(80);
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

// Forward declaration
void orientToDirection(Direction targetDir);

// ==================== IR SENSOR ARRAY FOR WHITE BLOCK DETECTION ====================
// bool isWhiteBlockDetected() {
//   int whiteCount = 0;
  
//   Serial.print("IR Sensors: [");
//   for (int i = 0; i < IR_SENSOR_COUNT; i++) {
//     int sensorValue = digitalRead(IR_SENSOR_PINS[i]);
//     Serial.print(sensorValue);
//     if (i < IR_SENSOR_COUNT - 1) Serial.print(", ");
    
//     if (sensorValue == 0) {
//       whiteCount++;
//     }
//   }
//   Serial.print("] White count: "); Serial.println(whiteCount);
  
//   if (whiteCount >= IR_WHITE_THRESHOLD) {
//     Serial.println("*** WHITE BLOCK DETECTED! ***");
//     return true;
//   }
  
//   return false;
// }

bool isWhiteBlockDetected() {
  int whiteCount = 0;
  
  Serial.print("IR Sensors: [");
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    int sensorValue = digitalRead(IR_SENSOR_PINS[i]);
    Serial.print(sensorValue);
    if (i < IR_SENSOR_COUNT - 1) Serial.print(", ");
    
    if (sensorValue == 0) {
      whiteCount++;
    }
  }
  Serial.print("] White count: "); Serial.println(whiteCount);
  
  if (whiteCount >= IR_WHITE_THRESHOLD) {
    Serial.println("*** WHITE BLOCK DETECTED! ***");
    // CHANGE: Store coordinates but don't update goal yet
    if (!whiteBlockFound) {
      whiteBlockFound = true;
      whiteBlockX = currentPos.x;
      whiteBlockY = currentPos.y;
      Serial.print("White block location stored: (");
      Serial.print(whiteBlockX); Serial.print(", ");
      Serial.print(whiteBlockY); Serial.println(")");
      Serial.println("*** Continuing exploration... ***");
    }
    return true;
  }
  
  return false;
}

// ==================== MAZE DATA STRUCTURES ====================
uint8_t maze[MAZE_SIZE][MAZE_SIZE];
uint8_t floodFillValues[MAZE_SIZE][MAZE_SIZE];
uint8_t distanceFromStart[MAZE_SIZE][MAZE_SIZE];  // For shortest path calculation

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
  currentPos.dir = (Direction)((currentPos.dir + 3) % 4);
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
  const unsigned long CORRECT_INTERVAL = 2;
  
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
    
    int leftPWM = BASE_PWM - steer;
    int rightPWM = BASE_PWM + steer;
    MotorDrive(leftPWM, rightPWM);
    
    delayMicroseconds(700);
  }
  
  MotorStop();
  delay(100);
  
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
  
  bool wallFront = sensors.dF < WALL_DETECT_CM;
  bool wallLeft = sensors.dL < WALL_DETECT_CM;
  bool wallRight = sensors.dR < WALL_DETECT_CM;
  
  Serial.print("Sensors - Front: "); Serial.print(sensors.dF, 1);
  Serial.print("cm, Left: "); Serial.print(sensors.dL, 1);
  Serial.print("cm, Right: "); Serial.print(sensors.dR, 1); Serial.println("cm");
  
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

void floodFill() {
  for (int i = 0; i < MAZE_SIZE; i++) {
    for (int j = 0; j < MAZE_SIZE; j++) {
      floodFillValues[i][j] = 255;
    }
  }
  
  int queueX[MAZE_SIZE * MAZE_SIZE];
  int queueY[MAZE_SIZE * MAZE_SIZE];
  int qHead = 0, qTail = 0;
  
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
  
  if (qTail == 0) {
    Serial.println("All cells explored!");
    return;
  }
  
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

// ==================== SHORTEST PATH FINDING ====================
// BFS to find shortest path from start to goal
// Returns path length, stores path in pathDirections array
int findShortestPath(int startX, int startY, int goalX, int goalY, Direction* pathDirections, int maxPathLength) {
  Serial.println("\n=== FINDING SHORTEST PATH ===");
  Serial.print("From ("); Serial.print(startX); Serial.print(","); Serial.print(startY);
  Serial.print(") to ("); Serial.print(goalX); Serial.print(","); Serial.print(goalY); Serial.println(")");
  
  // Initialize distance array
  for (int i = 0; i < MAZE_SIZE; i++) {
    for (int j = 0; j < MAZE_SIZE; j++) {
      distanceFromStart[i][j] = 255;  // 255 = unreachable
    }
  }
  
  // BFS queue
  int queueX[MAZE_SIZE * MAZE_SIZE];
  int queueY[MAZE_SIZE * MAZE_SIZE];
  int qHead = 0, qTail = 0;
  
  // Parent tracking not needed - reconstruct using distance array
  
  // Start BFS from goal (we'll reverse the path later)
  distanceFromStart[goalX][goalY] = 0;
  queueX[qTail] = goalX;
  queueY[qTail] = goalY;
  qTail++;
  
  int dx[] = {0, 1, 0, -1};  // N, E, S, W
  int dy[] = {1, 0, -1, 0};
  Direction dirs[] = {NORTH, EAST, SOUTH, WEST};
  
  // BFS from goal to start
  while (qHead < qTail) {
    int x = queueX[qHead];
    int y = queueY[qHead];
    qHead++;
    
    if (x == startX && y == startY) {
      // Reached start, reconstruct path
      int pathLength = distanceFromStart[x][y];
      Serial.print("Path found! Length: "); Serial.println(pathLength);
      
      // Reconstruct path backwards (from start to goal)
      int currentX = startX;
      int currentY = startY;
      int pathIdx = 0;
      
      while (currentX != goalX || currentY != goalY) {
        // Find which neighbor has distance = current - 1
        bool found = false;
        for (int i = 0; i < 4; i++) {
          int nx = currentX + dx[i];
          int ny = currentY + dy[i];
          
          if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
          if (hasWall(currentX, currentY, dirs[i])) continue;
          
          if (distanceFromStart[nx][ny] == distanceFromStart[currentX][currentY] - 1) {
            // This is the next cell in the path (towards goal)
            pathDirections[pathIdx] = dirs[i];  // Direction to move from current to next
            pathIdx++;
            currentX = nx;
            currentY = ny;
            found = true;
            break;
          }
        }
        
        if (!found) {
          Serial.println("ERROR: Could not reconstruct path!");
          return 0;
        }
      }
      
      Serial.print("Path directions: ");
      for (int i = 0; i < pathLength; i++) {
        Serial.print(directionToString(pathDirections[i]));
        if (i < pathLength - 1) Serial.print(" -> ");
      }
      Serial.println();
      
      return pathLength;
    }
    
    // Explore neighbors
    for (int i = 0; i < 4; i++) {
      int nx = x + dx[i];
      int ny = y + dy[i];
      
      if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
      if (hasWall(x, y, dirs[i])) continue;
      if (distanceFromStart[nx][ny] != 255) continue;  // Already visited
      
      distanceFromStart[nx][ny] = distanceFromStart[x][y] + 1;
      queueX[qTail] = nx;
      queueY[qTail] = ny;
      qTail++;
    }
  }
  
  Serial.println("ERROR: No path found from start to goal!");
  return 0;
}

// ==================== PATH EXECUTION ====================
void executeShortestPath(Direction* pathDirections, int pathLength) {
  Serial.println("\n=== EXECUTING SHORTEST PATH ===");
  Serial.print("Path length: "); Serial.println(pathLength);
  
  // Reset position to start
  currentPos.x = START_X;
  currentPos.y = START_Y;
  currentPos.dir = NORTH;
  
  for (int i = 0; i < pathLength; i++) {
    Serial.print("\nStep "); Serial.print(i + 1); Serial.print("/"); Serial.print(pathLength);
    Serial.print(": Need to go "); Serial.print(directionToString(pathDirections[i]));
    Serial.print(" from ("); Serial.print(currentPos.x); Serial.print(",");
    Serial.print(currentPos.y); Serial.print(") facing "); 
    Serial.println(directionToString(currentPos.dir));
    
    // Orient to the required direction
    orientToDirection(pathDirections[i]);
    
    // Move forward one cell
    moveForwardOneCell();
    
    delay(300);  // Small delay between moves
  }
  
  Serial.println("\n=== SHORTEST PATH EXECUTION COMPLETE ===");
  Serial.print("Final position: ("); Serial.print(currentPos.x);
  Serial.print(","); Serial.print(currentPos.y); Serial.println(")");
}

void orientToDirection(Direction targetDir) {
  int turnCount = (targetDir - currentPos.dir + 4) % 4;
  
  if (turnCount == 1) turnRight();
  else if (turnCount == 2) turnAround();
  else if (turnCount == 3) turnLeft();
  // If turnCount == 0, already facing correct direction
}

// ==================== EXPLORATION LOGIC ====================
Direction chooseNextDirectionPriorityRFL() {
  int x = currentPos.x;
  int y = currentPos.y;
  
  Direction rightDir = (Direction)((currentPos.dir + 1) % 4);
  Direction frontDir = currentPos.dir;
  Direction leftDir = (Direction)((currentPos.dir + 3) % 4);
  Direction backDir = (Direction)((currentPos.dir + 2) % 4);
  
  auto checkDirection = [&](Direction dir, const char* name) -> int {
    int nx = x;
    int ny = y;
    switch(dir) {
      case NORTH: ny++; break;
      case EAST: nx++; break;
      case SOUTH: ny--; break;
      case WEST: nx--; break;
    }
    
    if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) return -1;
    if (hasWall(x, y, dir)) return -1;
    if (!isVisited(nx, ny)) return 2;  // Unvisited
    return 1;  // Visited
  };
  
  int rightScore = checkDirection(rightDir, "RIGHT");
  int frontScore = checkDirection(frontDir, "FRONT");
  int leftScore = checkDirection(leftDir, "LEFT");
  int backScore = checkDirection(backDir, "BACK");
  
  // Prefer unvisited cells
  if (rightScore == 2) return rightDir;
  if (frontScore == 2) return frontDir;
  if (leftScore == 2) return leftDir;
  if (backScore == 2) return backDir;
  
  // All visited, backtrack
  if (rightScore == 1) return rightDir;
  if (frontScore == 1) return frontDir;
  if (leftScore == 1) return leftDir;
  if (backScore == 1) return backDir;
  
  return frontDir;
}

// bool reachedGoal() {
//   return (currentPos.x == GOAL_X && currentPos.y == GOAL_Y);
// }

bool allCellsVisited() {
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      if (!isVisited(x, y)) return false;
    }
  }
  return true;
}

// ==================== STATE MANAGEMENT ====================
enum MazeState {
  STATE_EXPLORING,
  STATE_FINDING_PATH,
  STATE_EXECUTING_PATH,
  STATE_COMPLETE
};

MazeState currentState = STATE_EXPLORING;
Direction shortestPath[MAZE_SIZE * MAZE_SIZE];  // Max possible path length
int shortestPathLength = 0;

void printMazeStatus() {
  Serial.println("\n========== MAZE STATUS ==========");
  Serial.print("Current Position: ("); 
  Serial.print(currentPos.x); Serial.print(", "); 
  Serial.print(currentPos.y); Serial.print(") facing ");
  Serial.println(directionToString(currentPos.dir));
  Serial.print("Goal: ("); Serial.print(GOAL_X); 
  Serial.print(","); Serial.print(GOAL_Y); Serial.println(")");
  Serial.println("================================\n");
}

// ==================== MAIN MAZE EXPLORATION ====================
void maze_exploration_step() {
  if (currentState == STATE_EXPLORING) {
    // Check for white block detection
    if (isWhiteBlockDetected()) {
      Serial.println("\n*** WHITE BLOCK DETECTED - UPDATING GOAL! ***");
      GOAL_X = currentPos.x;
      GOAL_Y = currentPos.y;
      Serial.print("New goal set to: ("); Serial.print(GOAL_X); 
      Serial.print(", "); Serial.print(GOAL_Y); Serial.println(")");
    }
    
    // Check if reached goal
    // if (reachedGoal()) {
    //   Serial.println("\n*** GOAL REACHED DURING EXPLORATION! ***");
    //   MotorStop();
    //   printMazeStatus();
    //   currentState = STATE_FINDING_PATH;
    //   return;
    // }
    
    // Check if all cells visited
    if (allCellsVisited()) {
      Serial.println("\n*** ALL CELLS EXPLORED! ***");
      MotorStop();
      //new
      if (whiteBlockFound) {
        Serial.println("\n*** WHITE BLOCK WAS FOUND DURING EXPLORATION ***");
        GOAL_X = whiteBlockX;
        GOAL_Y = whiteBlockY;
        Serial.print("Goal updated to white block location: (");
        Serial.print(GOAL_X); Serial.print(", ");
        Serial.print(GOAL_Y); Serial.println(")");
      } else {
        Serial.println("\n*** NO WHITE BLOCK FOUND ***");
        Serial.print("Using default goal: (");
        Serial.print(GOAL_X); Serial.print(", ");
        Serial.print(GOAL_Y); Serial.println(")");
      }
      //new end
      
      printMazeStatus();
      currentState = STATE_FINDING_PATH;
      return;

    }
    
    // Continue exploration
    scanAndMapWalls();
    floodFill();
    Direction nextDir = chooseNextDirectionPriorityRFL();
    orientToDirection(nextDir);
    moveForwardOneCell();
    printMazeStatus();
    delay(500);
    
  } else if (currentState == STATE_FINDING_PATH) {
    // Find shortest path from start to goal
    Serial.println("\n\n=== TRANSITIONING TO SHORTEST PATH MODE ===");
    MotorStop();
    delay(1000);
    
    shortestPathLength = findShortestPath(START_X, START_Y, GOAL_X, GOAL_Y, 
                                         shortestPath, MAZE_SIZE * MAZE_SIZE);
    
    if (shortestPathLength > 0) {
      Serial.println("Shortest path found! Executing...");
      currentState = STATE_EXECUTING_PATH;
    } else {
      Serial.println("ERROR: Could not find path!");
      currentState = STATE_COMPLETE;
    }
    
  } else if (currentState == STATE_EXECUTING_PATH) {
    // Execute the shortest path
    executeShortestPath(shortestPath, shortestPathLength);
    currentState = STATE_COMPLETE;
    
  } else if (currentState == STATE_COMPLETE) {
    Serial.println("\n*** MAZE SOLVING COMPLETE! ***");
    MotorStop();
    while (true) { delay(1000); }  // Halt
  }
}

void maze_exploration_setup() {
  Serial.begin(9600);
  while (!Serial) { ; }
  
  Serial.println("\n\n========================================");
  Serial.println("    4x4 MAZE SOLVER");
  Serial.println("    Shortest Path Finding");
  Serial.println("========================================\n");
  
  MotorInit();
  EncoderInit();
  
  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN, OUTPUT); pinMode(US_LEFT_ECHO_PIN, INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);
  
  pinMode(IR_LED_ENABLE_PIN, OUTPUT);
  digitalWrite(IR_LED_ENABLE_PIN, HIGH);
  
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    pinMode(IR_SENSOR_PINS[i], INPUT);
  }
  Serial.println("IR Sensor Array initialized");
  
  // Initialize maze
  for (int i = 0; i < MAZE_SIZE; i++) {
    for (int j = 0; j < MAZE_SIZE; j++) {
      maze[i][j] = 0;
    }
  }
  
  // Add boundary walls
  for (int i = 0; i < MAZE_SIZE; i++) {
    setWall(i, 0, SOUTH);
    setWall(i, MAZE_SIZE-1, NORTH);
    setWall(0, i, WEST);
    setWall(MAZE_SIZE-1, i, EAST);
  }
  
  Serial.print("Starting position: ("); Serial.print(START_X); 
  Serial.print(", "); Serial.print(START_Y); Serial.println(") facing NORTH");
  Serial.print("Goal position: ("); Serial.print(GOAL_X); 
  Serial.print(", "); Serial.print(GOAL_Y); Serial.println(")");
  Serial.println("\nStarting exploration in 3 seconds...");
  
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH); delay(500);
    digitalWrite(LED_BUILTIN, LOW); delay(500);
  }
  
  Serial.println("GO!\n");
  currentState = STATE_EXPLORING;
}

// ==================== WRAPPERS FOR INTEGRATION ====================
void wall_following_setup() {
  maze_exploration_setup();
}

void wall_following_step() {
  maze_exploration_step();
}

