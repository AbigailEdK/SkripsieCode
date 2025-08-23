#include <Wire.h>
#include "SparkFunLSM6DS3.h"

#define I2C_SDA 21
#define I2C_SCL 20
#define INT1_PIN 2
#define LED_PIN 13 // change if your board LED is on a different pin

volatile bool dataReady = false; // set by interrupt

LSM6DS3 mySensor;

void IRAM_ATTR handleDataReady() {
  dataReady = true;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  pinMode(INT1_PIN, INPUT);

  // Initialize I2C
  Wire.begin(I2C_SDA, I2C_SCL);

  Serial.println("Checking LSM6DS3...");

  if (mySensor.begin() == false) {
    Serial.println("Failed to initialize LSM6DS3. Check wiring!");
    while(1);
  }

  Serial.println("LSM6DS3 detected successfully!");

  // Configure DRDY interrupt on INT1 manually
  mySensor.writeRegister(0x12, 0x44); // IF_INC=1, BDU=1
  mySensor.writeRegister(0x0D, 0x03); // INT1: accel+gyro data-ready

  attachInterrupt(digitalPinToInterrupt(INT1_PIN), handleDataReady, RISING);
}

void loop() {
  // Blink LED to show sketch is alive
  static unsigned long lastBlink = 0;
  unsigned long now = millis();
  if (now - lastBlink >= 500) {
    lastBlink = now;
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }

  // Quick INT1 sanity check
  static unsigned long lastCheck = 0;
  if (now - lastCheck >= 1000) { // every 1s
    lastCheck = now;
    int pinState = digitalRead(INT1_PIN);
    if (pinState == HIGH) {
      Serial.println("Warning: INT1 pin HIGH continuously, check wiring!");
    }
    else if (pinState == LOW) {
      Serial.println("INT1 pin LOW (normal when idle).");
    }
  }

  // Read sensor only when interrupt flag is set
  if (dataReady) {
    dataReady = false;

    // Accelerometer
    float ax = mySensor.readFloatAccelX();
    float ay = mySensor.readFloatAccelY();
    float az = mySensor.readFloatAccelZ();

    // Gyroscope
    float gx = mySensor.readFloatGyroX();
    float gy = mySensor.readFloatGyroY();
    float gz = mySensor.readFloatGyroZ();

    Serial.print("Accel (g): X=");
    Serial.print(ax, 2);
    Serial.print(" Y=");
    Serial.print(ay, 2);
    Serial.print(" Z=");
    Serial.println(az, 2);

    Serial.print("Gyro (°/s): X=");
    Serial.print(gx, 2);
    Serial.print(" Y=");
    Serial.print(gy, 2);
    Serial.print(" Z=");
    Serial.println(gz, 2);
  }
}
