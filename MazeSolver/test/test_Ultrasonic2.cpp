#include <Arduino.h>
#include <config.h>  // your pin map + configurePins()

// --- Ultrasonic distance (cm) ---
static inline float readUltrasonic(uint8_t trig, uint8_t echo) {
  // make sure line is quiet
  digitalWrite(trig, LOW);
  delayMicroseconds(2);

  // 10 µs trigger pulse
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  // wait for echo (timeout 30 ms)
  unsigned long duration = pulseIn(echo, HIGH, 30000UL);
  if (duration == 0) return NAN;               // no echo
  return (duration * 0.034f) / 2.0f;           // convert µs to cm
}

static inline void quietAllTrigs() {
  digitalWrite(US_FRONT_TRIG_PIN, LOW);
  digitalWrite(US_LEFT_TRIG_PIN,  LOW);
  digitalWrite(US_RIGHT_TRIG_PIN, LOW);
}

void setup() {
  Serial.begin(9600);
  configurePins();      // from config.h (sets all pinModes)
  quietAllTrigs();      // ensure all TRIG lines are low
}

void loop() {
  // Read one-by-one to reduce crosstalk
  float distFront = readUltrasonic(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  delay(20);
  float distLeft  = readUltrasonic(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
  delay(20);
  float distRight = readUltrasonic(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

  // Print for inspection (NAN means no echo)
  Serial.print(F("Front: "));
  if (isnan(distFront)) Serial.print(F("N/A"));
  else                  Serial.print(distFront, 1);
  Serial.print(F(" cm  |  Left: "));
  if (isnan(distLeft))  Serial.print(F("N/A"));
  else                  Serial.print(distLeft, 1);
  Serial.print(F(" cm  |  Right: "));
  if (isnan(distRight)) Serial.print(F("N/A"));
  else                  Serial.print(distRight, 1);
  Serial.println(F(" cm"));

  delay(50);
}
