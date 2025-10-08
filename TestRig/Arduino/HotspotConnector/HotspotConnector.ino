#include <WiFi.h>

const char* ssid = "YOUR_PHONE_SSID";
const char* password = "YOUR_PHONE_PASSWORD";

WiFiServer server(5000);

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Connecting to WiFi...");
  WiFi.begin(ssid, password);

  unsigned long startAttemptTime = millis();

  // Wait for connection or timeout
  while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < 20000) {
    Serial.print(".");
    delay(500);
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi connected!");
    Serial.print("ESP32 IP Address: ");
    Serial.println(WiFi.localIP());
    server.begin();
  } else {
    Serial.println("\nFailed to connect to WiFi.");
    Serial.print("Status code: ");
    Serial.println(WiFi.status());  // Debug number
  }
}

void loop() {
  // normal server loop
}
