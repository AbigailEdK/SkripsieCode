#include <Wire.h>

#define LSM6DS3_ADDR 0x6B   // default I2C address
#define INT1_PIN 2          // change to your ESP32 GPIO for INT1

// Write helper
void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(LSM6DS3_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

// Read helper
uint8_t readRegister(uint8_t reg) {
  Wire.beginTransmission(LSM6DS3_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(LSM6DS3_ADDR, (uint8_t)1);
  return Wire.read();
}

// Interrupt Service Routine
void IRAM_ATTR int1ISR() {
  // Keep ISR very short
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  Serial.println("INT1 triggered (data ready)!");
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("Initializing LSM6DS3 with INT1...");

  Wire.begin();
  Wire.setClock(400000);

  // --- Configure LSM6DS3 ---
  // CTRL3_C (0x12): reset first
  writeRegister(0x12, 0x01);
  delay(50);

  // CTRL1_XL (0x10): Accelerometer 104 Hz, 2g, BW = 100 Hz
  writeRegister(0x10, 0b01000000);

  // CTRL2_G (0x11): Gyro 104 Hz, 245 dps
  writeRegister(0x11, 0b01000000);

  // INT1_CTRL (0x0D): route accel + gyro data ready to INT1
  writeRegister(0x0D, 0b00000011);

  // CTRL3_C (0x12): enable block data update (BDU)
  writeRegister(0x12, 0b01000100);

  Serial.println("LSM6DS3 configured.");

  // --- Setup ESP32 interrupt ---
  pinMode(INT1_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(INT1_PIN), int1ISR, RISING);

  Serial.println("Waiting for INT1 interrupts...");
}

void loop() {
  // Do nothing, just wait for interrupts
}
