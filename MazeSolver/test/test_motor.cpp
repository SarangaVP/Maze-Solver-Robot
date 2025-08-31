
#include <Arduino.h>

const int RPWM = 5;   // PWM pin for forward direction
const int LPWM = 6;   // PWM pin for reverse direction

void setup() {
  pinMode(RPWM, OUTPUT);  // Set motor control pins as outputs
  pinMode(LPWM, OUTPUT);
}

void loop() {
  // Run motor forward at low speed
  analogWrite(RPWM, 100);
  analogWrite(LPWM, 0);
  delay(2000);

  // Run motor forward at higher speed
  analogWrite(RPWM, 220);
  analogWrite(LPWM, 0);
  delay(2000);

  // Stop motor
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
  delay(2000);

  // Run motor backward at low speed
  analogWrite(LPWM, 100);
  analogWrite(RPWM, 0);
  delay(2000);

  // Run motor backward at higher speed
  analogWrite(LPWM, 220);
  analogWrite(RPWM, 0);
  delay(2000);

  // Stop motor before next cycle
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
  delay(2000);
}
