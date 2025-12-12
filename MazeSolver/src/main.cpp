#include <Arduino.h>
#include "../include/config.h"
#include "../include/modes.h"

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
//     g_requestLineMode = false;
//     switchTo(Mode::LINE);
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


void setup() {
  Serial.begin(115200);
  
  // CALL THE NEW FUNCTION FROM wall_following.cpp
  run_calibration_turn(); 
}

void loop() {
  // Empty, because run_calibration_turn() has a while(1) loop inside it.
}

