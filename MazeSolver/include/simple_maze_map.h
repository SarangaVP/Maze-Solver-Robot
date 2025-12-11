// simple_maze_map.h - Simple array-based maze mapping
#pragma once
#include <Arduino.h>

#define MAP_SIZE 9  // Maximum 9x9 for Section B

// Wall direction bits
#define WALL_N (1 << 0)  // North
#define WALL_E (1 << 1)  // East  
#define WALL_S (1 << 2)  // South
#define WALL_W (1 << 3)  // West
#define VISITED (1 << 4) // Been here

class SimpleMazeMap {
private:
  uint8_t cells[MAP_SIZE][MAP_SIZE];  // Wall data for each cell
  int8_t robotX, robotY;              // Current position
  uint8_t robotDir;                   // 0=N, 1=E, 2=S, 3=W
  
public:
  SimpleMazeMap() {
    clear();
  }
  
  void clear() {
    for (uint8_t x = 0; x < MAP_SIZE; x++) {
      for (uint8_t y = 0; y < MAP_SIZE; y++) {
        cells[x][y] = 0;
      }
    }
    robotX = 0;
    robotY = 0;
    robotDir = 0;  // Start facing North
  }
  
  void setPosition(int8_t x, int8_t y, uint8_t dir) {
    robotX = x;
    robotY = y;
    robotDir = dir;
  }
  
  // Store walls at current position
  void addWalls(bool front, bool left, bool right) {
    if (robotX < 0 || robotX >= MAP_SIZE || robotY < 0 || robotY >= MAP_SIZE) return;
    
    cells[robotX][robotY] |= VISITED;
    
    if (front) addWallDir(robotDir);
    if (left)  addWallDir((robotDir + 3) % 4);
    if (right) addWallDir((robotDir + 1) % 4);
  }
  
  void moveForward() {
    int8_t dx[] = {0, 1, 0, -1};  // N, E, S, W
    int8_t dy[] = {1, 0, -1, 0};
    
    robotX += dx[robotDir];
    robotY += dy[robotDir];
  }
  
  void turnLeft()   { robotDir = (robotDir + 3) % 4; }
  void turnRight()  { robotDir = (robotDir + 1) % 4; }
  void turnAround() { robotDir = (robotDir + 2) % 4; }
  
  // Print map to Serial
  void printMap() {
    Serial.println(F("\n=== MAZE MAP ==="));
    
    for (int8_t y = MAP_SIZE - 1; y >= 0; y--) {
      // Top walls
      Serial.print("  ");
      for (uint8_t x = 0; x < MAP_SIZE; x++) {
        Serial.print("+");
        Serial.print((cells[x][y] & WALL_N) ? "---" : "   ");
      }
      Serial.println("+");
      
      // Cell content and side walls
      Serial.print(y);
      Serial.print(" ");
      for (uint8_t x = 0; x < MAP_SIZE; x++) {
        Serial.print((cells[x][y] & WALL_W) ? "|" : " ");
        
        if (x == robotX && y == robotY) {
          Serial.print(" R ");  // Robot here
        } else if (cells[x][y] & VISITED) {
          Serial.print(" * ");  // Visited
        } else {
          Serial.print("   ");  // Unvisited
        }
      }
      Serial.println("|");
    }
    
    // Bottom
    Serial.print("  ");
    for (uint8_t x = 0; x < MAP_SIZE; x++) {
      Serial.print("+---");
    }
    Serial.println("+");
    
    // X axis
    Serial.print("  ");
    for (uint8_t x = 0; x < MAP_SIZE; x++) {
      Serial.print("  ");
      Serial.print(x);
      Serial.print(" ");
    }
    Serial.println();
    
    Serial.print(F("\nRobot at ("));
    Serial.print(robotX);
    Serial.print(F(","));
    Serial.print(robotY);
    Serial.print(F(") facing "));
    const char* dirs[] = {"N", "E", "S", "W"};
    Serial.println(dirs[robotDir]);
  }
  
  // Getters for EEPROM save
  int8_t getX() { return robotX; }
  int8_t getY() { return robotY; }
  uint8_t getDir() { return robotDir; }
  
  uint8_t getCellData(uint8_t x, uint8_t y) {
    if (x >= MAP_SIZE || y >= MAP_SIZE) return 0;
    return cells[x][y];
  }
  
  void setCellData(uint8_t x, uint8_t y, uint8_t data) {
    if (x >= MAP_SIZE || y >= MAP_SIZE) return;
    cells[x][y] = data;
  }
  
private:
  void addWallDir(uint8_t dir) {
    cells[robotX][robotY] |= (1 << dir);
    
    // Add opposite wall to neighbor
    int8_t dx[] = {0, 1, 0, -1};
    int8_t dy[] = {1, 0, -1, 0};
    int8_t nx = robotX + dx[dir];
    int8_t ny = robotY + dy[dir];
    
    if (nx >= 0 && nx < MAP_SIZE && ny >= 0 && ny < MAP_SIZE) {
      cells[nx][ny] |= (1 << ((dir + 2) % 4));
    }
  }
};