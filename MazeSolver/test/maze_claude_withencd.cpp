#include <Arduino.h>
#include "../include/config.h"
#include "../include/modes.h"

// ============ CONSTANTS ============
const float CELL_SIZE_CM = 25.0f;           // One square = 25cm × 25cm
const float WALL_THRESHOLD_CM = 15.0f;      // Distance to consider a wall present
const int MAZE_SIZE = 4;                     // 4×4 grid

// Motor control
const uint8_t L_RPWM = 5, L_LPWM = 6;
const uint8_t R_RPWM = 9, R_LPWM = 10;
const uint8_t L_EN = 7, R_EN = 8;

const int BASE_SPEED = 60;
const int TURN_SPEED = 70;

// Encoder parameters (ADJUST THESE FOR YOUR ROBOT)
const float WHEEL_DIAMETER_CM = 6.5f;       // Measure your wheel diameter
const int ENCODER_TICKS_PER_REV = 440;      // Ticks per wheel revolution
const float WHEEL_BASE_CM = 15.0f;          // Distance between wheels

// Calculate ticks per cm
const float CM_PER_TICK = (PI * WHEEL_DIAMETER_CM) / ENCODER_TICKS_PER_REV;
const int TICKS_FOR_CELL = (int)(CELL_SIZE_CM / CM_PER_TICK);
const int TICKS_FOR_90_DEG = (int)((WHEEL_BASE_CM * PI / 4.0f) / CM_PER_TICK);

// PID constants for straight driving
const float KP_DRIVE = 2.0f;
const float KI_DRIVE = 0.1f;
const float KD_DRIVE = 0.5f;

// ============ ENUMS & STRUCTS ============
enum Direction { NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3 };
enum CellState { UNVISITED, VISITED, ENDPOINT };

struct Position {
  int x, y;
};

struct Cell {
  CellState state;
  bool wallNorth, wallEast, wallSouth, wallWest;
  bool checked;
};

// ============ GLOBAL STATE ============
Cell maze[MAZE_SIZE][MAZE_SIZE];
Position currentPos = {0, 0};  // Start at bottom-left
Direction currentDir = NORTH;   // Facing north initially
bool mazeComplete = false;
int unvisitedCount = 16;

// Encoder variables
volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;
volatile long leftEncoderLast = 0;
volatile long rightEncoderLast = 0;

// ============ ENCODER INTERRUPT HANDLERS ============
void leftEncoderISR() {
  // Read both channels
  bool A = digitalRead(LEFT_ENC_A_PIN);
  bool B = digitalRead(LEFT_ENC_B_PIN);
  
  // Determine direction (simple quadrature)
  if (A == B) {
    leftEncoderCount++;
  } else {
    leftEncoderCount--;
  }
}

void rightEncoderISR() {
  bool A = digitalRead(RIGHT_ENC_A_PIN);
  bool B = digitalRead(RIGHT_ENC_B_PIN);
  
  if (A == B) {
    rightEncoderCount++;
  } else {
    rightEncoderCount--;
  }
}

void resetEncoders() {
  noInterrupts();
  leftEncoderCount = 0;
  rightEncoderCount = 0;
  leftEncoderLast = 0;
  rightEncoderLast = 0;
  interrupts();
}

long getLeftEncoder() {
  long count;
  noInterrupts();
  count = leftEncoderCount;
  interrupts();
  return count;
}

long getRightEncoder() {
  long count;
  noInterrupts();
  count = rightEncoderCount;
  interrupts();
  return count;
}

// ============ MOTOR FUNCTIONS ============
void motorInit() {
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  pinMode(L_EN, OUTPUT); pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH);
  digitalWrite(R_EN, HIGH);
}

void driveMotors(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  
  if (left >= 0) { analogWrite(L_RPWM, left); analogWrite(L_LPWM, 0); }
  else { analogWrite(L_RPWM, 0); analogWrite(L_LPWM, -left); }
  
  if (right >= 0) { analogWrite(R_RPWM, right); analogWrite(R_LPWM, 0); }
  else { analogWrite(R_RPWM, 0); analogWrite(R_LPWM, -right); }
}

void stopMotors() { 
  driveMotors(0, 0); 
  delay(100);
}

// ============ SENSOR FUNCTIONS ============
float readUltrasonic(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long duration = pulseIn(echo, HIGH, 30000UL);
  if (duration == 0) return 400.0f;
  return duration / 58.2f;
}

bool checkWhiteSquare() {
  // Read all 8 IR sensors - white surface reflects IR (HIGH reading)
  int whiteCount = 0;
  for (int i = 0; i < IR_SENSOR_COUNT; i++) {
    if (digitalRead(IR_SENSOR_PINS[i]) == HIGH) {
      whiteCount++;
    }
  }
  // If majority of sensors detect white, we found the endpoint
  return (whiteCount >= 6);
}

// ============ ENCODER-BASED MOVEMENT ============
void moveForwardOneCell() {
  resetEncoders();
  
  long targetTicks = TICKS_FOR_CELL;
  float errorSum = 0;
  float lastError = 0;
  
  Serial.print("Moving forward, target ticks: ");
  Serial.println(targetTicks);
  
  while (true) {
    long leftTicks = getLeftEncoder();
    long rightTicks = getRightEncoder();
    long avgTicks = (leftTicks + rightTicks) / 2;
    
    // Check if we've reached target distance
    if (avgTicks >= targetTicks) {
      break;
    }
    
    // PID control to keep robot straight
    float error = (float)(leftTicks - rightTicks);
    errorSum += error;
    errorSum = constrain(errorSum, -1000, 1000);  // Anti-windup
    float errorDelta = error - lastError;
    lastError = error;
    
    // Calculate steering correction
    float correction = KP_DRIVE * error + KI_DRIVE * errorSum + KD_DRIVE * errorDelta;
    correction = constrain(correction, -40, 40);
    
    // Also use ultrasonic for wall correction if walls present
    float dL = readUltrasonic(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
    float dR = readUltrasonic(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
    
    float wallCorrection = 0;
    if (dL < WALL_THRESHOLD_CM && dR < WALL_THRESHOLD_CM) {
      wallCorrection = (dL - dR) * 3.0f;
      wallCorrection = constrain(wallCorrection, -20, 20);
    }
    
    float totalCorrection = correction + wallCorrection;
    totalCorrection = constrain(totalCorrection, -50, 50);
    
    // Drive motors with correction
    int leftSpeed = BASE_SPEED - (int)totalCorrection;
    int rightSpeed = BASE_SPEED + (int)totalCorrection;
    
    driveMotors(leftSpeed, rightSpeed);
    delay(10);
  }
  
  stopMotors();
  
  Serial.print("Moved. Left ticks: ");
  Serial.print(getLeftEncoder());
  Serial.print(", Right ticks: ");
  Serial.println(getRightEncoder());
  
  // Update position based on direction
  switch (currentDir) {
    case NORTH: currentPos.y++; break;
    case EAST:  currentPos.x++; break;
    case SOUTH: currentPos.y--; break;
    case WEST:  currentPos.x--; break;
  }
  
  // Ensure position is within bounds
  currentPos.x = constrain(currentPos.x, 0, MAZE_SIZE - 1);
  currentPos.y = constrain(currentPos.y, 0, MAZE_SIZE - 1);
  
  delay(200);
}

void turnRight() {
  Serial.println("Turning right 90°");
  resetEncoders();
  
  long targetTicks = TICKS_FOR_90_DEG;
  
  // Turn in place - right wheel backward, left forward
  while (true) {
    long leftTicks = abs(getLeftEncoder());
    long rightTicks = abs(getRightEncoder());
    long avgTicks = (leftTicks + rightTicks) / 2;
    
    if (avgTicks >= targetTicks) {
      break;
    }
    
    driveMotors(TURN_SPEED, -TURN_SPEED);
    delay(10);
  }
  
  stopMotors();
  currentDir = (Direction)((currentDir + 1) % 4);
  delay(200);
}

void turnLeft() {
  Serial.println("Turning left 90°");
  resetEncoders();
  
  long targetTicks = TICKS_FOR_90_DEG;
  
  // Turn in place - left wheel backward, right forward
  while (true) {
    long leftTicks = abs(getLeftEncoder());
    long rightTicks = abs(getRightEncoder());
    long avgTicks = (leftTicks + rightTicks) / 2;
    
    if (avgTicks >= targetTicks) {
      break;
    }
    
    driveMotors(-TURN_SPEED, TURN_SPEED);
    delay(10);
  }
  
  stopMotors();
  currentDir = (Direction)((currentDir + 3) % 4);
  delay(200);
}

void turnAround() {
  Serial.println("Turning 180°");
  resetEncoders();
  
  long targetTicks = TICKS_FOR_90_DEG * 2;
  
  while (true) {
    long leftTicks = abs(getLeftEncoder());
    long rightTicks = abs(getRightEncoder());
    long avgTicks = (leftTicks + rightTicks) / 2;
    
    if (avgTicks >= targetTicks) {
      break;
    }
    
    driveMotors(TURN_SPEED, -TURN_SPEED);
    delay(10);
  }
  
  stopMotors();
  currentDir = (Direction)((currentDir + 2) % 4);
  delay(200);
}

// ============ MAZE MAPPING ============
void scanWalls() {
  delay(100);  // Stabilize before reading
  
  float dF = readUltrasonic(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  float dL = readUltrasonic(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
  float dR = readUltrasonic(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
  
  Cell* current = &maze[currentPos.x][currentPos.y];
  
  // Map walls based on current direction
  bool frontWall = (dF < WALL_THRESHOLD_CM);
  bool leftWall = (dL < WALL_THRESHOLD_CM);
  bool rightWall = (dR < WALL_THRESHOLD_CM);
  
  switch (currentDir) {
    case NORTH:
      current->wallNorth = frontWall;
      current->wallWest = leftWall;
      current->wallEast = rightWall;
      break;
    case EAST:
      current->wallEast = frontWall;
      current->wallNorth = leftWall;
      current->wallSouth = rightWall;
      break;
    case SOUTH:
      current->wallSouth = frontWall;
      current->wallEast = leftWall;
      current->wallWest = rightWall;
      break;
    case WEST:
      current->wallWest = frontWall;
      current->wallSouth = leftWall;
      current->wallNorth = rightWall;
      break;
  }
  
  Serial.print("Pos[");
  Serial.print(currentPos.x);
  Serial.print(",");
  Serial.print(currentPos.y);
  Serial.print("] Dir:");
  Serial.print(currentDir);
  Serial.print(" Walls: F=");
  Serial.print(frontWall);
  Serial.print(" L=");
  Serial.print(leftWall);
  Serial.print(" R=");
  Serial.print(rightWall);
  Serial.print(" (dF=");
  Serial.print(dF);
  Serial.print(" dL=");
  Serial.print(dL);
  Serial.print(" dR=");
  Serial.print(dR);
  Serial.println(")");
}

Direction chooseNextDirection() {
  Cell* current = &maze[currentPos.x][currentPos.y];
  
  // Priority: try to visit unvisited cells
  // Check all four directions
  Direction options[4];
  int optionCount = 0;
  
  // Check each direction for valid moves
  for (int d = 0; d < 4; d++) {
    Direction testDir = (Direction)d;
    bool blocked = false;
    Position nextPos = currentPos;
    
    // Check if there's a wall in this direction
    switch (testDir) {
      case NORTH: 
        blocked = current->wallNorth || (currentPos.y >= MAZE_SIZE - 1);
        nextPos.y++;
        break;
      case EAST:
        blocked = current->wallEast || (currentPos.x >= MAZE_SIZE - 1);
        nextPos.x++;
        break;
      case SOUTH:
        blocked = current->wallSouth || (currentPos.y <= 0);
        nextPos.y--;
        break;
      case WEST:
        blocked = current->wallWest || (currentPos.x <= 0);
        nextPos.x--;
        break;
    }
    
    // If not blocked and leads to unvisited cell, add as option
    if (!blocked && 
        nextPos.x >= 0 && nextPos.x < MAZE_SIZE &&
        nextPos.y >= 0 && nextPos.y < MAZE_SIZE &&
        maze[nextPos.x][nextPos.y].state == UNVISITED) {
      options[optionCount++] = testDir;
    }
  }
  
  // If no unvisited cells available, try any open direction
  if (optionCount == 0) {
    for (int d = 0; d < 4; d++) {
      Direction testDir = (Direction)d;
      bool blocked = false;
      Position nextPos = currentPos;
      
      switch (testDir) {
        case NORTH: 
          blocked = current->wallNorth || (currentPos.y >= MAZE_SIZE - 1);
          nextPos.y++;
          break;
        case EAST:
          blocked = current->wallEast || (currentPos.x >= MAZE_SIZE - 1);
          nextPos.x++;
          break;
        case SOUTH:
          blocked = current->wallSouth || (currentPos.y <= 0);
          nextPos.y--;
          break;
        case WEST:
          blocked = current->wallWest || (currentPos.x <= 0);
          nextPos.x--;
          break;
      }
      
      if (!blocked &&
          nextPos.x >= 0 && nextPos.x < MAZE_SIZE &&
          nextPos.y >= 0 && nextPos.y < MAZE_SIZE) {
        options[optionCount++] = testDir;
      }
    }
  }
  
  // Return first available option, or current direction if none
  return (optionCount > 0) ? options[0] : currentDir;
}

// ============ MAIN MAZE SOLVING LOGIC ============
void maze_solving_step() {
  // Check if we found the endpoint
  if (checkWhiteSquare()) {
    maze[currentPos.x][currentPos.y].state = ENDPOINT;
    Serial.println("============================");
    Serial.println("=== ENDPOINT FOUND! ===");
    Serial.println("============================");
    stopMotors();
    mazeComplete = true;
    
    // Celebrate with LED blinks
    for (int i = 0; i < 10; i++) {
      digitalWrite(LED_BUILTIN, HIGH); delay(100);
      digitalWrite(LED_BUILTIN, LOW); delay(100);
    }
    
    // Print final maze map
    Serial.println("\nFinal Maze Map:");
    for (int y = MAZE_SIZE - 1; y >= 0; y--) {
      for (int x = 0; x < MAZE_SIZE; x++) {
        if (maze[x][y].state == ENDPOINT) Serial.print("E ");
        else if (maze[x][y].state == VISITED) Serial.print("V ");
        else Serial.print(". ");
      }
      Serial.println();
    }
    
    while (true) { delay(1000); }  // Stop forever
  }
  
  // Mark current cell as visited
  if (maze[currentPos.x][currentPos.y].state == UNVISITED) {
    maze[currentPos.x][currentPos.y].state = VISITED;
    unvisitedCount--;
    Serial.print("*** Visited cells: ");
    Serial.print(16 - unvisitedCount);
    Serial.println(" / 16 ***");
  }
  
  // Scan surrounding walls
  scanWalls();
  
  // Choose next direction
  Direction nextDir = chooseNextDirection();
  
  Serial.print("Current dir: ");
  Serial.print(currentDir);
  Serial.print(", Next dir: ");
  Serial.println(nextDir);
  
  // Calculate turns needed
  int turnDiff = (nextDir - currentDir + 4) % 4;
  
  // Execute turns
  if (turnDiff == 1) {
    turnRight();
  } else if (turnDiff == 2) {
    turnAround();
  } else if (turnDiff == 3) {
    turnLeft();
  }
  
  // Move forward if no wall ahead
  float dF = readUltrasonic(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  if (dF > WALL_THRESHOLD_CM) {
    moveForwardOneCell();
  } else {
    // Dead end - should have been handled by wall scan
    Serial.println("WARNING: Dead end detected!");
    turnAround();
  }
  
  delay(300);  // Brief pause between moves
}

void maze_solving_setup() {
  Serial.begin(9600);
  delay(2000);  // Give time to open serial monitor
  Serial.println("================================");
  Serial.println("=== MAZE SOLVER STARTING ===");
  Serial.println("================================");
  
  motorInit();
  configurePins();
  
  // Setup encoder interrupts
  // Using interrupt pins: D2(INT4), D3(INT5), D18(INT3), D19(INT2)
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), rightEncoderISR, CHANGE);
  
  Serial.print("Encoder setup: Ticks per cell = ");
  Serial.print(TICKS_FOR_CELL);
  Serial.print(", Ticks per 90° = ");
  Serial.println(TICKS_FOR_90_DEG);
  
  // Initialize maze grid
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      maze[x][y].state = UNVISITED;
      maze[x][y].wallNorth = false;
      maze[x][y].wallEast = false;
      maze[x][y].wallSouth = false;
      maze[x][y].wallWest = false;
      maze[x][y].checked = false;
    }
  }
  
  // Startup indicator
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH); delay(200);
    digitalWrite(LED_BUILTIN, LOW); delay(200);
  }
  
  Serial.println("Ready to explore maze!");
  Serial.println("Starting position: [0,0] facing NORTH");
  delay(2000);
}