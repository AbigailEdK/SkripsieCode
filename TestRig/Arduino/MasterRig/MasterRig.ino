#include "Includes.h"

// // WIFI SETUP
// const char* ssid = "YourSSID";
// const char* password = "YourPassword";

// WiFiUDP udp;
// const char* udpAddress = "192.168.x.x";  // PC's IP address
// const int udpPort = 1234;

void setup() {
  I2C_init(I2C_SDA, I2C_SCL); // Initialise I2C protocol
  SensorStart(LSM_ADR); // Initialise sensor

  // // WIFI TRANSMISSION
  // Serial.begin(115200);

  // WiFi.begin(ssid, password);
  // while (WiFi.status() != WL_CONNECTED) {
  //   delay(500);
  //   Serial.print(".");
  // }
  // Serial.println("Connected to WiFi!");
}

void loop() {
  float* IMU_poll = SensorRead(LSM_ADR);      // Serial print incoming values from the sensor

  float ax = imuData[0];
  float ay = imuData[1];
  float az = imuData[2];
  float gx = imuData[3];
  float gy = imuData[4];
  float gz = imuData[5];

  // // Send as CSV string
  // udp.beginPacket(udpAddress, udpPort);
  // udp.printf("%f,%f,%f,%f,%f,%f,%f,%f,%f\n", ax, ay, az, gx, gy, gz, mx, my, mz);
  // udp.endPacket();

  delay(10); // ~100 Hz
}
