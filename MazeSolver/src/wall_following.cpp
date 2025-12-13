// src/wall_following.cpp - REFACTORED VERSION
#include <Arduino.h>
#include "../include/modes.h"
#include "../include/config.h"
#include "../include/maze_common.h"  // ← ADD THIS
#include <EEPROM.h>

// ==================== EEPROM CONFIGURATION ====================
#define EEPROM_START_ADDR 0
#define EEPROM_MAGIC 0xABCD

// ==================== MAZE CONFIGURATION ====================
#define MAZE_SIZE 9
#define CELL_SIZE_CM 25.0f
#define ENCODER_COUNTS_PER_CELL 525

#define GOAL_X 2
#define GOAL_Y 2

// ==================== WHITE TILE DETECTION ====================
bool whiteGoalFound = false;
int whiteGoalX = -1;
int whiteGoalY = -1;

// ==================== DIRECTION & POSITION ====================
enum Direction { NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3 };

struct Position {
  int x, y;
  Direction dir;
};

Position currentPos = {0, 0, NORTH};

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

// ==================== MOVEMENT PRIMITIVES (MAZE-SPECIFIC) ====================
void turnLeft() {
  Pivot90(true);  // ← Use common function
  currentPos.dir = (Direction)((currentPos.dir + 3) % 4);
}

void turnRight() {
  Pivot90(false);  // ← Use common function
  currentPos.dir = (Direction)((currentPos.dir + 1) % 4);
}

void turnAround() {
  turnRight();
  delay(100);
  turnRight();
}

void moveForwardOneCellWithPosition() {
  moveForwardOneCell(ENCODER_COUNTS_PER_CELL);  // ← Use common function
  
  // Update position based on direction
  switch(currentPos.dir) {
    case NORTH: currentPos.y++; break;
    case EAST: currentPos.x++; break;
    case SOUTH: currentPos.y--; break;
    case WEST: currentPos.x--; break;
  }
}

// ==================== WALL DETECTION & MAPPING ====================
void scanAndMapWalls() {
  Serial.println("\n=== SCANNING WALLS ===");
  SensorReadings sensors = getAveragedSensorReadings();  // ← Use common function
  
  int x = currentPos.x;
  int y = currentPos.y;
  Direction dir = currentPos.dir;
  
  bool wallFront = sensors.dF < WALL_PRESENT_CM;  // ← Use common constant
  bool wallLeft = sensors.dL < WALL_PRESENT_CM;
  bool wallRight = sensors.dR < WALL_PRESENT_CM;
  
  Direction frontDir = dir;
  Direction leftDir = (Direction)((dir + 3) % 4);
  Direction rightDir = (Direction)((dir + 1) % 4);
  
  if (wallFront) setWall(x, y, frontDir);
  if (wallLeft) setWall(x, y, leftDir);
  if (wallRight) setWall(x, y, rightDir);
  
  setVisited(x, y);
}

// ==================== FLOOD FILL ALGORITHM ====================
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
  
  if (qTail == 0) return;
  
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
    
    if (!isVisited(nx, ny)) return 2;
    else return 1;
  };
  
  int rightScore = checkDirection(rightDir, "RIGHT");
  int frontScore = checkDirection(frontDir, "FRONT");
  int leftScore = checkDirection(leftDir, "LEFT");
  int backScore = checkDirection(backDir, "BACK");
  
  // Pass 1: Prefer unvisited
  if (rightScore == 2) return rightDir;
  if (frontScore == 2) return frontDir;
  if (leftScore == 2) return leftDir;
  if (backScore == 2) return backDir;
  
  // Pass 2: Backtrack
  if (rightScore == 1) return rightDir;
  if (frontScore == 1) return frontDir;
  if (leftScore == 1) return leftDir;
  if (backScore == 1) return backDir;
  
  Serial.println("ERROR: Completely trapped!");
  return frontDir;
}

void orientToDirection(Direction targetDir) {
  int turnCount = (targetDir - currentPos.dir + 4) % 4;
  
  if (turnCount == 1) turnRight();
  else if (turnCount == 2) turnAround();
  else if (turnCount == 3) turnLeft();
}

// ==================== GOAL CHECK ====================
bool reachedGoal() {
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      if (!isVisited(x, y)) return false;
    }
  }
  return true;
}

// ==================== EEPROM SAVE/LOAD ====================
unsigned long lastSaveTime = 0;
const unsigned long SAVE_INTERVAL_MS = 10000;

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
  data.explorationTime = millis() / 1000;
  data.goalFound = whiteGoalFound;
  data.goalX = whiteGoalX;
  data.goalY = whiteGoalY;
  
  data.cellsVisited = 0;
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      data.walls[x][y] = maze[x][y];
      if (isVisited(x, y)) data.cellsVisited++;
    }
  }
  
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
  
  if (data.magic != EEPROM_MAGIC) return false;
  
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      maze[x][y] = data.walls[x][y];
    }
  }
  
  currentPos.x = data.currentX;
  currentPos.y = data.currentY;
  currentPos.dir = (Direction)data.currentDir;

  return true;
}

// ==================== MAIN MAZE EXPLORATION ====================
void maze_exploration_step() {
  // Periodic EEPROM save
  if (millis() - lastSaveTime >= SAVE_INTERVAL_MS) {
    saveMazeToEEPROM();
    lastSaveTime = millis();
  }
  
  scanAndMapWalls();

  // Check for white tile
  if (!whiteGoalFound && !(currentPos.x == 0 && currentPos.y == 0)) {
    static uint8_t whiteHitCount = 0;
    const uint8_t WHITE_REQUIRED = 1;
    
    if (isWhiteTile()) {  // ← Use common function
      if (whiteHitCount < WHITE_REQUIRED) whiteHitCount++;
      
      if (whiteHitCount >= WHITE_REQUIRED) {
        whiteGoalFound = true;
        whiteGoalX = currentPos.x;
        whiteGoalY = currentPos.y;
        whiteHitCount = 0;
        
        saveMazeToEEPROM();
        
        for (int i = 0; i < 10; i++) {
          digitalWrite(LED_BUILTIN, HIGH);
          delay(100);
          digitalWrite(LED_BUILTIN, LOW);
          delay(100);
        }
      }
    } else {
      whiteHitCount = 0;
    }
  }
  
  if (reachedGoal()) {
    Serial.println("GOAL REACHED!");
    MotorStop();  // ← Use common function
    saveMazeToEEPROM();
    delay(1000);
    return;
  }
  
  floodFill();
  Direction nextDir = chooseNextDirectionPriorityRFL();
  orientToDirection(nextDir);
  moveForwardOneCellWithPosition();
  
  delay(500);
}

void maze_exploration_setup() {
  Serial.begin(9600);
  while (!Serial) { ; }
  
  MotorInit();       // ← Use common function
  EncoderInit();     // ← Use common function
  UltrasonicInit();  // ← Use common function
  irInitOnce();      // ← Use common function
  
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
  
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH); delay(500);
    digitalWrite(LED_BUILTIN, LOW); delay(500);
  }

  lastSaveTime = millis();
}

// ==================== SPEED RUN PHASE ====================
bool speedRunMode = false;
bool speedRunComplete = false;

void floodFillToGoal(int goalX, int goalY) {
  for (int i = 0; i < MAZE_SIZE; i++) {
    for (int j = 0; j < MAZE_SIZE; j++) {
      floodFillValues[i][j] = 255;
    }
  }
  
  floodFillValues[goalX][goalY] = 0;
  
  int queueX[MAZE_SIZE * MAZE_SIZE];
  int queueY[MAZE_SIZE * MAZE_SIZE];
  int qHead = 0, qTail = 0;
  
  queueX[qTail] = goalX;
  queueY[qTail] = goalY;
  qTail++;
  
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
  moveForwardOneCell(ENCODER_COUNTS_PER_CELL);  // ← Use common function (fast version can be added to common if needed)
  
  // Update position
  switch(currentPos.dir) {
    case NORTH: currentPos.y++; break;
    case EAST: currentPos.x++; break;
    case SOUTH: currentPos.y--; break;
    case WEST: currentPos.x--; break;
  }
}

void speed_run_step() {
  if (currentPos.x == whiteGoalX && currentPos.y == whiteGoalY) {
    MotorStop();  // ← Use common function
    speedRunComplete = true;
    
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
  
  Direction nextDir = chooseNextDirectionSpeedRun();
  orientToDirection(nextDir);
  moveForwardOneCellFast();
  
  delay(100);
}

void speed_run_setup() {
  Serial.begin(9600);
  while (!Serial) { ; }
  
  MotorInit();       // ← Use common function
  EncoderInit();     // ← Use common function
  UltrasonicInit();  // ← Use common function
  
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
  
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      maze[x][y] = data.walls[x][y];
    }
  }
  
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
  
  currentPos.x = 0;
  currentPos.y = 0;
  currentPos.dir = NORTH;
  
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
}

// ==================== MODE SELECTION ====================
enum RobotMode {
  MODE_EXPLORATION,
  MODE_SPEED_RUN
};

static RobotMode currentMode = MODE_EXPLORATION;

void wall_following_setup() {
  if (currentMode == MODE_EXPLORATION) {
    maze_exploration_setup();
  } else if (currentMode == MODE_SPEED_RUN) {
    speed_run_setup();
  }
}

void wall_following_step() {
  if (currentMode == MODE_EXPLORATION) {
    maze_exploration_step();
  } else if (currentMode == MODE_SPEED_RUN) {
    speed_run_step();
  }
}