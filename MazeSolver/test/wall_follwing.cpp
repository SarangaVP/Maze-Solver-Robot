#include <Arduino.h>

// Ultrasonic pins
#define US_FRONT_TRIG_PIN   40
#define US_FRONT_ECHO_PIN   41
#define US_LEFT_TRIG_PIN    42
#define US_LEFT_ECHO_PIN    43
#define US_RIGHT_TRIG_PIN   44
#define US_RIGHT_ECHO_PIN   45

// PWM pins for motors
const uint8_t L_RPWM = 5;   // left forward
const uint8_t L_LPWM = 6;   // left reverse
const uint8_t R_RPWM = 9;   // right forward
const uint8_t R_LPWM = 10;  // right reverse

// Shared enable control
const uint8_t L_EN = 7;     // both boards' L_EN lines
const uint8_t R_EN = 8;     // both boards' R_EN lines

// Tuning
const int   BASE_PWM       = 120;
const int   BASE_PWM_MIN   = 90;
const float KP             = 8.0f;
const int   MAX_STEER_PWM  = 90;
const float TARGET_LEFT_CM = 15.0f;
const float FRONT_STOP_CM  = 18.0f;
const float FRONT_SLOW_CM  = 28.0f;
const uint16_t LOOP_DT_MS  = 30;

void setup(){
  
}

void loop(){
  
}
