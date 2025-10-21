#include <Arduino.h>
#include "../include/config.h"
#include "../include/modes.h"

// ============ CONSTANTS ============
const float CELL_SIZE_CM = 25.0f;           // One square = 25cm × 25cm
const float WALL_THRESHOLD_CM = 15.0f;      // Distance to consider a wall present
const float CENTER_DISTANCE_CM = 12.5f;     // Half cell size for centering
const int MAZE_SIZE = 4;                     // 4×4 grid

// Motor control
const uint8_t L_RPWM = 5, L_LPWM = 6;
const uint8_t R_RPWM = 9, R_LPWM = 10;
const uint8_t L_EN = 7, R_EN = 8;

const int BASE_SPEED = 70;
const int TURN_SPEED = 80;
const int ALIGN_SPEED = 60;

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

void stopMotors() { driveMotors(0, 0); }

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

// ============ NAVIGATION FUNCTIONS ============
void turnRight() {
  driveMotors(TURN_SPEED, -TURN_SPEED);
  delay(450);  // Adjust timing for 90° turn
  stopMotors();
  delay(100);
  currentDir = (Direction)((currentDir + 1) % 4);
}

void turnLeft() {
  driveMotors(-TURN_SPEED, TURN_SPEED);
  delay(450);
  stopMotors();
  delay(100);
  currentDir = (Direction)((currentDir + 3) % 4);
}

void turnAround() {
  driveMotors(TURN_SPEED, -TURN_SPEED);
  delay(900);  // 180° turn
  stopMotors();
  delay(100);
  currentDir = (Direction)((currentDir + 2) % 4);
}

void moveForwardOneCell() {
  // Move forward 25cm using encoder feedback would be ideal
  // For now, using timed movement with wall correction
  unsigned long startTime = millis();
  
  while (millis() - startTime < 1500) {  // Adjust time for 25cm
    float dL = readUltrasonic(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
    float dR = readUltrasonic(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
    
    // Simple wall following during movement
    int steer = 0;
    if (dL < WALL_THRESHOLD_CM && dR < WALL_THRESHOLD_CM) {
      steer = (int)((dL - dR) * 5.0f);
    }
    steer = constrain(steer, -30, 30);
    
    driveMotors(BASE_SPEED - steer, BASE_SPEED + steer);
    delay(20);
  }
  
  stopMotors();
  delay(100);
  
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
}

// ============ MAZE MAPPING ============
void scanWalls() {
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
  Serial.print("] Walls: F=");
  Serial.print(frontWall);
  Serial.print(" L=");
  Serial.print(leftWall);
  Serial.print(" R=");
  Serial.println(rightWall);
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
  
  // Return first available option, or current direction if none
  return (optionCount > 0) ? options[0] : currentDir;
}

// ============ MAIN MAZE SOLVING LOGIC ============
void maze_solving_step() {
  // Check if we found the endpoint
  if (checkWhiteSquare()) {
    maze[currentPos.x][currentPos.y].state = ENDPOINT;
    Serial.println("=== ENDPOINT FOUND! ===");
    stopMotors();
    mazeComplete = true;
    // Celebrate with LED blinks
    for (int i = 0; i < 10; i++) {
      digitalWrite(LED_BUILTIN, HIGH); delay(100);
      digitalWrite(LED_BUILTIN, LOW); delay(100);
    }
    return;
  }
  
  // Mark current cell as visited
  if (maze[currentPos.x][currentPos.y].state == UNVISITED) {
    maze[currentPos.x][currentPos.y].state = VISITED;
    unvisitedCount--;
    Serial.print("Visited cells: ");
    Serial.println(16 - unvisitedCount);
  }
  
  // Scan surrounding walls
  scanWalls();
  
  // Choose next direction
  Direction nextDir = chooseNextDirection();
  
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
    // Dead end - try another direction
    Serial.println("Dead end - turning around");
    turnAround();
  }
  
  delay(200);  // Brief pause between moves
}

void maze_solving_setup() {
  Serial.begin(9600);
  Serial.println("=== Maze Solver Starting ===");
  
  motorInit();
  configurePins();
  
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
    digitalWrite(LED_BUILTIN, HIGH); delay(150);
    digitalWrite(LED_BUILTIN, LOW); delay(150);
  }
  
  Serial.println("Ready to explore maze!");
  delay(1000);
}