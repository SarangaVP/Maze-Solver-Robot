#include <Arduino.h>
#include "../include/config.h"
#include "../include/modes.h"

// Handoff flags 
volatile bool g_requestLineMode = false;
volatile bool g_requestWallMode = false;
volatile bool g_requestMapMode  = false;

// Mode select pin
constexpr uint8_t MODE_PIN = 31;   // HIGH -> line follow, LOW -> wall follow

enum class Mode { LINE, WALL, MAP };
static Mode currentMode;
static Mode lastMode;

static unsigned long lastCheck = 0;
static const unsigned long debounceMs = 50;

static Mode readModePin() {
  int s = digitalRead(MODE_PIN);
  return (s == HIGH) ? Mode::LINE : Mode::WALL;
}

static void switchTo(Mode m) {
  if (m == Mode::LINE) {
    line_following_setup();
    Serial.println(F("[MODE] Line Following"));
  } else if (m == Mode::WALL) {
    small_wall_following_setup();
    Serial.println(F("[MODE] Wall Following"));
  } else { // MAP
    // NOTE: implemented in wall_mapping.cpp (global wrappers)
    wall_following_setup();
    Serial.println(F("[MODE] Wall Mapping"));
  }
  currentMode = m;
}

void setup() {
  Serial.begin(115200);
  pinMode(MODE_PIN, INPUT_PULLUP);

  currentMode = readModePin();
  lastMode = currentMode;
  switchTo(currentMode);
}

void loop() {
  // Manual mode switch (pin) - disabled once MAP mode starts
  if (currentMode != Mode::MAP) {
    if (millis() - lastCheck > debounceMs) {
      lastCheck = millis();
      Mode m = readModePin();
      if (m != lastMode) {
        switchTo(m);
        lastMode = m;
      }
    }
  }

  // AUTO handoff flags (priority: MAP > LINE > WALL)
  if (g_requestMapMode && currentMode != Mode::MAP) {
    g_requestMapMode = false;
    switchTo(Mode::MAP);
  } else if (g_requestLineMode && currentMode != Mode::LINE) {
    g_requestLineMode = false;
    switchTo(Mode::LINE);
  } else if (g_requestWallMode && currentMode != Mode::WALL) {
    g_requestWallMode = false;
    switchTo(Mode::WALL);
  }

  // Run one step of the active controller
  if (currentMode == Mode::LINE) {
    line_following_step();
  } else if (currentMode == Mode::WALL) {
    small_wall_following_step();
  } else {
    wall_following_step();
  }
}
