#include <WiFi.h>
#include <ArduinoOTA.h>

const char* ssid = "Lucifer";
const char* password = "Abigailef";

void setup() {
  Serial.begin(115200);
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected: " + WiFi.localIP().toString());

  // OTA setup
  ArduinoOTA.setHostname("esp32-s3");
  ArduinoOTA.begin();
}

void loop() {
  ArduinoOTA.handle();  // keep OTA running
}

