#include <Arduino.h>

#define LED_BUILTIN 48

void setup() {
  Serial.begin(115200);
  Serial.println("ESP32-S3 started!");
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  Serial.println("Toggling LED...");
  digitalWrite(LED_BUILTIN, HIGH);
  delay(500);
  digitalWrite(LED_BUILTIN, LOW);
  delay(500);
}
