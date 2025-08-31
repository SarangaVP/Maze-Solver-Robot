#include <Arduino.h>

#define TRIG_PIN 10   // Trigger pin: sends the ultrasound pulse
#define ECHO_PIN 9    // Echo pin: receives the reflected pulse

long duration;        // Stores pulse travel time in microseconds
float distance;       // Stores calculated distance in centimeters

void setup() {
  pinMode(TRIG_PIN, OUTPUT); // Trigger pin set as output
  pinMode(ECHO_PIN, INPUT);  // Echo pin set as input
  Serial.begin(9600);
}

void loop() {
  // Ensure trigger pin is LOW before sending the pulse
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  // Send a 10 µs HIGH pulse to trigger the sensor
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Measure duration of HIGH signal on echo pin
  duration = pulseIn(ECHO_PIN, HIGH);

  // Convert duration into distance
  distance = duration * 0.034 / 2;

  // Print the result to Serial Monitor
  Serial.print("Distance: ");
  Serial.print(distance);
  Serial.println(" cm");

  delay(500);
}
