#include <Wire.h>

#define MUX_ADDR 0x70  // TCA9548A default address
#define SDA_pin 7
#define SCL_pin 6

void selectMuxChannel(uint8_t channel) {
  if (channel > 7) return;
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << channel);  
  Wire.endTransmission();
  delay(5);
}

void scanChannel(uint8_t channel) {
  Serial.print("Scanning channel ");
  Serial.println(channel);
  selectMuxChannel(channel);

  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    uint8_t error = Wire.endTransmission();
    if (error == 0) {
      Serial.print("  Found device at 0x");
      Serial.println(addr, HEX);
    }
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_pin, SCL_pin);

  Serial.println("Starting MUX I2C Scanner...");
}

void loop() {
  for (uint8_t ch = 0; ch < 8; ch++) {
    scanChannel(ch);
    delay(500);
  }

  Serial.println("Scan complete.\n");
  delay(3000);
}
