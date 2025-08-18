#include <Arduino.h>
#include <Wire.h>

#define I2C_SDA 21
#define I2C_SCL 20
#define LSM6DS3_ADDR 0x6B
#define LED_PIN 13      // on-board LED

#define OUTX_L_XL 0x28
#define OUTX_L_G  0x22

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  // Test communication
  Wire.beginTransmission(LSM6DS3_ADDR);
  if (Wire.endTransmission() == 0) {
    Serial.println("LSM6DS3 detected at 0x6B!");
  } else {
    Serial.println("LSM6DS3 NOT detected!");
  }
}

int16_t read16(uint8_t reg) {
  Wire.beginTransmission(LSM6DS3_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(LSM6DS3_ADDR, 2);
  uint8_t l = Wire.read();
  uint8_t h = Wire.read();
  return (int16_t)(h << 8 | l);
}

void loop() {
  digitalWrite(13, !digitalRead(13)); // blink LED

  // Poll accelerometer
  float ax = read16(OUTX_L_XL) * 0.000061;
  float ay = read16(OUTX_L_XL+2) * 0.000061;
  float az = read16(OUTX_L_XL+4) * 0.000061;

  Serial.print("Accel X: "); Serial.print(ax);
  Serial.print(" Y: "); Serial.print(ay);
  Serial.print(" Z: "); Serial.println(az);

  delay(500);
}
