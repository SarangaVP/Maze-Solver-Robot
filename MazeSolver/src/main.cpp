#include <Arduino.h>
#include "../include/config.h"
#include "../include/modes.h"

// Handoff flags 
volatile bool g_requestLineMode = false;
volatile bool g_requestWallMode = false;
volatile bool g_requestSmallMazeMode = false;

// Mode select pin
constexpr uint8_t MODE_PIN = 31;

enum class Mode { LINE, WALL, SMALL_MAZE };
Mode currentMode;
Mode lastMode;

unsigned long lastCheck = 0;
const unsigned long debounceMs = 50;

Mode readModePin() {
  int s = digitalRead(MODE_PIN);
  return (s == HIGH) ? Mode::LINE : Mode::WALL;
}

void switchTo(Mode m) {
  if (m == Mode::LINE) {
    line_following_setup();
    Serial.println(F("[MODE] Line Following"));
  } else if (m == Mode::WALL) {
    wall_following_setup();
    Serial.println(F("[MODE] Wall Following"));
  } else if (m == Mode::SMALL_MAZE) {
    small_maze_setup();
    Serial.println(F("[MODE] Small Maze"));
  }
  currentMode = m;
}

void setup() {
  Serial.begin(9600);

  pinMode(MODE_PIN, INPUT_PULLUP); 

  // Force SMALL_MAZE mode at startup
  currentMode = Mode::SMALL_MAZE;
  lastMode    = currentMode;
  switchTo(currentMode);

  Serial.println(F("*** FORCED TO SMALL MAZE MODE ***"));
}

void loop() {
  //DISABLED: Pin 31 mode switching 
  /*
  if (millis() - lastCheck > debounceMs) {
    lastCheck = millis();
    Mode m = readModePin();
    if (m != lastMode) {
      switchTo(m);
      lastMode = m;
    }
  }
  */

  //Auto handoff (mode switching)
  if (g_requestLineMode && currentMode != Mode::LINE) {
    g_requestLineMode = false;
    switchTo(Mode::LINE);
    Serial.println(F("→ Auto-switched to LINE mode"));
  } else if (g_requestWallMode && currentMode != Mode::WALL) {
    g_requestWallMode = false;
    switchTo(Mode::WALL);
    Serial.println(F("→ Auto-switched to WALL mode"));
  } else if (g_requestSmallMazeMode && currentMode != Mode::SMALL_MAZE) {
    g_requestSmallMazeMode = false;
    switchTo(Mode::SMALL_MAZE);
    Serial.println(F("→ Auto-switched to SMALL_MAZE mode"));
  }

  // Run one step of the active controller
  if (currentMode == Mode::LINE) {
    line_following_step();
  } else if (currentMode == Mode::WALL) {
    wall_following_step();
  } else if (currentMode == Mode::SMALL_MAZE) {
    small_maze_step();
  }
}