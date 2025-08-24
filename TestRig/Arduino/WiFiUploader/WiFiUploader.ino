#include <WiFi.h>

// Replace with your iPhone hotspot credentials
const char* ssid = "Lucifer";
const char* password = "12345678"; // Use a simple password for testing

const int maxRetries = 10;      // Number of connection attempts
const int retryDelay = 5000;    // Delay between attempts (ms)

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("ESP32 iPhone Hotspot Connector");

  // Set ESP32 to station mode
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  // Scan networks
  scanNetworks();

  // Attempt to connect
  connectToWiFi();
}

void loop() {
  // Nothing needed here
}

// ----------------------- Functions -----------------------
void scanNetworks() {
  Serial.println("Scanning for Wi-Fi networks...");
  int n = WiFi.scanNetworks();
  if (n == 0) {
    Serial.println("No networks found");
  } else {
    Serial.printf("%d networks found:\n", n);
    for (int i = 0; i < n; ++i) {
      Serial.printf("%d: %s (RSSI: %d dBm)%s\n", i + 1,
                    WiFi.SSID(i).c_str(),
                    WiFi.RSSI(i),
                    (WiFi.encryptionType(i) == WIFI_AUTH_OPEN) ? " [Open]" : "");
    }
  }
}

void connectToWiFi() {
  Serial.printf("\nAttempting to connect to SSID: %s\n", ssid);
  int attempt = 0;

  while (WiFi.status() != WL_CONNECTED && attempt < maxRetries) {
    WiFi.disconnect(true);      // Disconnect previous attempt
    delay(1000);
    WiFi.begin(ssid, password); // Start new attempt

    unsigned long startTime = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startTime < 15000) {
      Serial.print(".");
      delay(500);
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.println("\nConnected successfully!");
      Serial.print("IP Address: ");
      Serial.println(WiFi.localIP());
      return;
    } else {
      Serial.println("\nConnection attempt failed.");
      attempt++;
      Serial.printf("Retrying in %d seconds... (Attempt %d/%d)\n", retryDelay/1000, attempt, maxRetries);
      delay(retryDelay);
    }
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nFailed to connect after multiple attempts.");
    Serial.println("Tips:");
    Serial.println("- Maximize Compatibility ON in iPhone hotspot settings");
    Serial.println("- Use simple password (letters + numbers only)");
    Serial.println("- Reduce distance between ESP32 and iPhone");
  }
}
