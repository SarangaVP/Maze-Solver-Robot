// #include <Arduino.h>
// #include "../include/config.h"
// #include "../include/modes.h"

// // Handoff flags 
// volatile bool g_requestLineMode = false;
// volatile bool g_requestWallMode = false;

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

//   pinMode(MODE_PIN, INPUT_PULLUP); 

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

//   //AUTO handoff takes priority over pin mode9
//   if (g_requestLineMode && currentMode != Mode::LINE) {
//     // g_requestLineMode = false;
//     // switchTo(Mode::LINE);
//   } else if (g_requestWallMode && currentMode != Mode::WALL) {
//     g_requestWallMode = false;
//     switchTo(Mode::WALL);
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

// Handoff flags 
volatile bool g_requestLineMode = false;
volatile bool g_requestWallMode = false;

// Mode select pin
constexpr uint8_t MODE_PIN = 31;   // HIGH -> line follow, LOW -> wall follow

enum class Mode { SMALL_MAZE, LINE, BIG_MAZE };
Mode currentMode;
Mode lastMode;

unsigned long lastCheck = 0;
const unsigned long debounceMs = 50;

Mode readModePin() {
  int s = digitalRead(MODE_PIN);
  return (s == HIGH) ? Mode::LINE : Mode::SMALL_MAZE;
}

void switchTo(Mode m) {
  if (m == Mode::SMALL_MAZE) {
    small_maze_setup();
    Serial.println(F("[MODE] Small Maze - L→R→F Priority"));
  } else if (m == Mode::LINE) {
    line_following_setup();
    Serial.println(F("[MODE] Line Following"));
  } else {
    wall_following_setup();
    Serial.println(F("[MODE] Big Maze - Exploration"));
  }
  currentMode = m;
}

void setup() {
  Serial.begin(115200);

  pinMode(MODE_PIN, INPUT_PULLUP); 

  // START WITH SMALL MAZE
  currentMode = Mode::SMALL_MAZE;
  lastMode = currentMode;
  switchTo(currentMode);
  
  Serial.println("\n╔════════════════════════════════════╗");
  Serial.println("║   COMPETITION SEQUENCE             ║");
  Serial.println("║   1. Small Maze (L→R→F)            ║");
  Serial.println("║   2. Line Following                ║");
  Serial.println("║   3. Big Maze Exploration          ║");
  Serial.println("╚════════════════════════════════════╝\n");
}

void loop() {
  // Manual mode switch with debounce (optional override)
  if (millis() - lastCheck > debounceMs) {
    lastCheck = millis();
    Mode m = readModePin();
    if (m != lastMode && m != currentMode) {
      switchTo(m);
      lastMode = m;
    }
  }

  // AUTO HANDOFF - Priority: Line request > Wall request
  if (g_requestLineMode && currentMode != Mode::LINE) {
    Serial.println("\n[AUTO HANDOFF] White cell detected → Switching to LINE FOLLOWING");
    g_requestLineMode = false;
    switchTo(Mode::LINE);
    delay(500);  // Brief pause after mode switch
    
  } else if (g_requestWallMode && currentMode != Mode::BIG_MAZE) {
    Serial.println("\n[AUTO HANDOFF] Line ended → Switching to BIG MAZE");
    g_requestWallMode = false;
    switchTo(Mode::BIG_MAZE);
    delay(500);  // Brief pause after mode switch
  }

  // Run one step of the active controller
  if (currentMode == Mode::SMALL_MAZE) {
    small_maze_step();
  } else if (currentMode == Mode::LINE) {
    line_following_step();
  } else {
    wall_following_step();
  }
}