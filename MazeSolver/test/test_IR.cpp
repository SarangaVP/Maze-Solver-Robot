
#include <Arduino.h>

int sensorPins[8] = {22, 23, 24, 25, 26, 27, 28, 29};  // D0–D7 → Mega pins 22–29
int sensorValues[8];

const int irPin = A0;  // Connect IR analog output pin here

void setup() {
  Serial.begin(9600);

  // Configure digital pins as input
  for (int i = 0; i < 8; i++) {
    pinMode(sensorPins[i], INPUT);
  }
}

void loop() {
  // Read all digital sensors
  for (int i = 0; i < 8; i++) {
    sensorValues[i] = digitalRead(sensorPins[i]);
  }

  // Read analog IR pin
  int irValue = analogRead(irPin);
  int scaledIR = map(irValue, 0, 1023, 0, 1000);  // scale to 0–1000

  // Print values
  Serial.print("Digital (D0-D7): ");
  for (int i = 0; i < 8; i++) {
    Serial.print(sensorValues[i]);
    Serial.print(" ");
  }

  Serial.print(" | Analog IR: ");
  Serial.print(irValue);
  Serial.print(" (~");
  Serial.print(scaledIR);
  Serial.print(")");

  Serial.println();

  delay(200);
}

