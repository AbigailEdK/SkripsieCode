#include <Wire.h>

#define ICM_ADDR 0x68   // ICM-20948 default I2C address
#define AK_ADDR  0x0C   // AK09916 magnetometer I2C address

// ICM-20948 registers
#define USER_CTRL   0x03
#define INT_PIN_CFG 0x0F
#define PWR_MGMT_1  0x06

// AK09916 registers
#define AK_WHO_AM_I 0x01
#define AK_ST1      0x10
#define AK_HXL      0x11
#define AK_CNTL2    0x31

void setup() {
  Serial.begin(115200);
  Wire.begin(7, 6);

  // --- Wake up ICM-20948 ---
  writeICM(PWR_MGMT_1, 0x01);

  // --- Disable I2C master ---
  uint8_t userCtrl = readICM(USER_CTRL);
  userCtrl &= ~(1 << 5); // Clear I2C_MST_EN
  writeICM(USER_CTRL, userCtrl);

  // --- Enable bypass mode ---
  uint8_t intCfg = readICM(INT_PIN_CFG);
  intCfg |= (1 << 1); // Set BYPASS_EN
  writeICM(INT_PIN_CFG, intCfg);

  delay(10);

  // --- Check WHO_AM_I ---
  uint8_t who = readMag(AK_WHO_AM_I);
  Serial.print("AK09916 WHO_AM_I = 0x");
  Serial.println(who, HEX);

  // --- Put magnetometer into continuous measurement mode (10Hz) ---
  writeMag(AK_CNTL2, 0x08);

  delay(10);
}

void loop() {
  if (magDataReady()) {
    int16_t mx, my, mz;
    readMagData(mx, my, mz);

    Serial.print("Mag X: "); Serial.print(mx);
    Serial.print(" Y: "); Serial.print(my);
    Serial.print(" Z: "); Serial.println(mz);
  }
  delay(120);
}

// --- Check data ready ---
bool magDataReady() {
  return (readMag(AK_ST1) & 0x01);
}

// --- Read X, Y, Z magnetometer data ---
void readMagData(int16_t &x, int16_t &y, int16_t &z) {
  Wire.beginTransmission(AK_ADDR);
  Wire.write(AK_HXL);
  Wire.endTransmission(false);
  Wire.requestFrom(AK_ADDR, (uint8_t)6);

  if (Wire.available() == 6) {
    uint8_t xl = Wire.read();
    uint8_t xh = Wire.read();
    uint8_t yl = Wire.read();
    uint8_t yh = Wire.read();
    uint8_t zl = Wire.read();
    uint8_t zh = Wire.read();

    x = (int16_t)((xh << 8) | xl);
    y = (int16_t)((yh << 8) | yl);
    z = (int16_t)((zh << 8) | zl);
  }
}

// --- Low-level helpers ---
uint8_t readICM(uint8_t reg) {
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(ICM_ADDR, (uint8_t)1);
  if (Wire.available()) return Wire.read();
  return 0;
}

void writeICM(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t readMag(uint8_t reg) {
  Wire.beginTransmission(AK_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(AK_ADDR, (uint8_t)1);
  if (Wire.available()) return Wire.read();
  return 0;
}

void writeMag(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(AK_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}
