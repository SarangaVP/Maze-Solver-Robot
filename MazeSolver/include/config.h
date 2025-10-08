// config.h — Arduino Mega 2560 pin map
#pragma once
#include <Arduino.h>

/*
  ===== Hardware Summary =====
  - 3x Ultrasonic sensors: FRONT / LEFT / RIGHT (TRIG, ECHO)
  - IR sensor array: IR LED enable + 8 digital outputs (D1..D8)
  - 2x Motor encoders: LEFT & RIGHT, each with channels A & B
  - 3x Mode switches: MAP / MEDIUM / FAST (active-low)
*/

// ---------- Ultrasonic (TRIG=OUTPUT, ECHO=INPUT) ----------
#define US_FRONT_TRIG_PIN   46
#define US_FRONT_ECHO_PIN   47
#define US_LEFT_TRIG_PIN    42
#define US_LEFT_ECHO_PIN    43
#define US_RIGHT_TRIG_PIN   44
#define US_RIGHT_ECHO_PIN   45

// ---------- IR Sensor Array ----------
#define IR_LED_ENABLE_PIN   30   // drive HIGH to turn IR emitters on
#define IR_D1_PIN           29
#define IR_D2_PIN           28
#define IR_D3_PIN           27
#define IR_D4_PIN           26
#define IR_D5_PIN           25
#define IR_D6_PIN           24
#define IR_D7_PIN           23
#define IR_D8_PIN           22

static const uint8_t IR_SENSOR_PINS[8] = {
  IR_D1_PIN, IR_D2_PIN, IR_D3_PIN, IR_D4_PIN,
  IR_D5_PIN, IR_D6_PIN, IR_D7_PIN, IR_D8_PIN
};
#define IR_SENSOR_COUNT     8

// ---------- Motor Encoders (use external-interrupt pins) ----------
/*
  Mega external interrupts: D2(INT4), D3(INT5), D18(INT3), D19(INT2), D20(INT1), D21(INT0)
  Using 2/3 and 18/19 gives four interrupt-capable lines for clean quadrature.
*/
#define LEFT_ENC_A_PIN       2    // INT4
#define LEFT_ENC_B_PIN      18    // INT3
#define RIGHT_ENC_A_PIN      3    // INT5
#define RIGHT_ENC_B_PIN     19    // INT2

// ---------- Mode Switches (ACTIVE-LOW with INPUT_PULLUP) ----------
#define SW_MAP_PIN          31    // Mapping program
#define SW_MEDIUM_PIN       32    // Medium-speed solving
#define SW_FAST_PIN         33    // Fast solving

// ---------- Common settings ----------
#define SWITCH_ACTIVE_LOW    1
#define CONFIG_DEBOUNCE_MS  20

// ---------- One-shot I/O configuration ----------
inline void configurePins()
{
  // Ultrasonics
  pinMode(US_FRONT_TRIG_PIN, OUTPUT);  pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN,  OUTPUT);  pinMode(US_LEFT_ECHO_PIN,  INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT);  pinMode(US_RIGHT_ECHO_PIN, INPUT);

  // IR array
  pinMode(IR_LED_ENABLE_PIN, OUTPUT);  digitalWrite(IR_LED_ENABLE_PIN, HIGH);
  for (uint8_t i = 0; i < IR_SENSOR_COUNT; ++i) pinMode(IR_SENSOR_PINS[i], INPUT);

  // Encoders (use pullups if open-collector/optical)
  pinMode(LEFT_ENC_A_PIN,  INPUT_PULLUP);
  pinMode(LEFT_ENC_B_PIN,  INPUT_PULLUP);
  pinMode(RIGHT_ENC_A_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B_PIN, INPUT_PULLUP);

  // Mode switches
  pinMode(SW_MAP_PIN,    INPUT_PULLUP);
  pinMode(SW_MEDIUM_PIN, INPUT_PULLUP);
  pinMode(SW_FAST_PIN,   INPUT_PULLUP);
}

// ---------- Convenience macros ----------
#define SW_MAP_PRESSED()     (digitalRead(SW_MAP_PIN)    == LOW)
#define SW_MEDIUM_PRESSED()  (digitalRead(SW_MEDIUM_PIN) == LOW)
#define SW_FAST_PRESSED()    (digitalRead(SW_FAST_PIN)   == LOW)
