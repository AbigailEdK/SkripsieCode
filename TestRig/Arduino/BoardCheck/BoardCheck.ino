const int ledPin = 13; // onboard LED (try 10 or 15 if 13 doesn't work)

void setup() {
  Serial.begin(115200);
  // Do NOT block waiting for Serial
  pinMode(ledPin, OUTPUT);

  Serial.println("ESP32-S3 is alive!");
}

void loop() {
  // Blink LED every 500 ms
  static unsigned long previousMillis = 0;
  unsigned long currentMillis = millis();

  if (currentMillis - previousMillis >= 500) {
    previousMillis = currentMillis;
    digitalWrite(ledPin, !digitalRead(ledPin)); // toggle LED
  }

  // Print a message every second
  static unsigned long lastPrint = 0;
  if (currentMillis - lastPrint >= 1000) {
    lastPrint = currentMillis;
    Serial.println("Loop is running...");
  }
}
