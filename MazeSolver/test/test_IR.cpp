
#include <Arduino.h>

// Pin setup (change as needed)
const uint8_t TRIG = 7;
const uint8_t ECHO = 6;

// Ultrasonic helper
float usPulseCM(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW); 
  delayMicroseconds(2);
  digitalWrite(trig, HIGH); 
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long dur = pulseIn(echo, HIGH, 30000UL); // timeout around 30ms
  if (dur == 0) return 400.0f; // max range
  return dur / 58.2f;          // µs -> cm
}

void setup() {
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  digitalWrite(TRIG, LOW);

  Serial.begin(115200);
  while (!Serial) { /* wait for USB serial */ }
}

void loop() {
  float cm = usPulseCM(TRIG, ECHO);
  Serial.print("Dist: ");
  Serial.print(cm, 1);
  Serial.println(" cm");
  delay(200);
}
