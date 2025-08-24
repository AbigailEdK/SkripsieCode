#include <Wire.h>

#define LSM6DS3_ADDR 0x6B
#define INT1_PIN 4  // ESP32 GPIO connected to LSM6DS3 INT1
#define I2C_SDA 8
#define I2C_SCL 9
#define LED_PIN 13

volatile bool dataReady = false;

// ISR: set a flag only
void IRAM_ATTR int1ISR() {
  dataReady = true;
}

// Write one byte to a register
void writeRegister(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(LSM6DS3_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// Read two bytes from a register (little endian)
int16_t read16(uint8_t reg) {
  Wire.beginTransmission(LSM6DS3_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(LSM6DS3_ADDR, (uint8_t)2);
  uint8_t l = Wire.read();
  uint8_t h = Wire.read();
  return (int16_t)(h << 8 | l);
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.begin();
  Wire.setClock(400000); // 400 kHz I2C

  Serial.println("Initializing LSM6DS3...");

  // Reset device
  writeRegister(0x12, 0x01);
  delay(100);

  // Enable accelerometer 104 Hz, 2g
  writeRegister(0x10, 0b01000000);

  // Enable gyro 104 Hz, 245 dps
  writeRegister(0x11, 0b01000000);

  // Route accel+gyro DRDY to INT1
  writeRegister(0x0D, 0b00000011);

  // Enable block data update
  writeRegister(0x12, 0b01000100);

  // Setup interrupt pin
  pinMode(INT1_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(INT1_PIN), int1ISR, RISING);

  Serial.println("LSM6DS3 configured. Waiting for INT1 interrupts...");
}

void loop() {
  if (dataReady) {
    // Read accelerometer
    float ax = read16(0x28) * 0.000061;
    float ay = read16(0x28 + 2) * 0.000061;
    float az = read16(0x28 + 4) * 0.000061;

    Serial.print("Accel X: "); Serial.print(ax);
    Serial.print(" Y: "); Serial.print(ay);
    Serial.print(" Z: "); Serial.println(az);

    dataReady = false;
  }
}
