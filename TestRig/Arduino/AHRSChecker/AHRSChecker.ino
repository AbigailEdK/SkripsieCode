#include <Wire.h>

#define TCAADDR 0x70       // TCA9548A default address
#define DEVICE_ADDR 0x68   // Replace with your device's I2C address
#define CHANNEL 2          // Replace with the channel number you want to use (0-7)

void tcaSelect(uint8_t channel) {
  if (channel > 7) return; // Only 0-7 are valid channels
  Wire.beginTransmission(TCAADDR);
  Wire.write(1 << channel); // Send bitmask to select channel
  Wire.endTransmission();
}

void setup() {
  Serial.begin(115200);
  Wire.begin(7, 6); // Initialize I2C (default SDA=21, SCL=22 on ESP32)

  Serial.println("Initializing I2C through TCA9548A...");

  // Select the desired channel on the mux
  tcaSelect(CHANNEL);
  Serial.print("Channel ");
  Serial.print(CHANNEL);
  Serial.println(" selected.");

  // Attempt to communicate with the device
  Wire.beginTransmission(DEVICE_ADDR);
  uint8_t error = Wire.endTransmission();
  if (error == 0) {
    Serial.print("Device found at address 0x");
    Serial.println(DEVICE_ADDR, HEX);

    // Example: read 1 byte from device register 0x00
    Wire.beginTransmission(DEVICE_ADDR);
    Wire.write(0x00); // Register to read from
    Wire.endTransmission(false); // Send repeated start
    Wire.requestFrom(DEVICE_ADDR, (uint8_t)1);

    if (Wire.available()) {
      uint8_t value = Wire.read();
      Serial.print("Received byte: 0x");
      Serial.println(value, HEX);
    } else {
      Serial.println("No data received from device.");
    }

  } else {
    Serial.println("No device found at that address.");
  }
}

void loop() {
  // Nothing here, single initialization and read
}
