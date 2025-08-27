#include "Includes.h"

// // WIFI SETUP
// const char* ssid = "YourSSID";
// const char* password = "YourPassword";

// WiFiUDP udp;
// const char* udpAddress = "192.168.x.x";  // PC's IP address
// const int udpPort = 1234;

void IRAM_ATTR int1_ISR(){ DRDY_int1 = true; }
void IRAM_ATTR int2_ISR(){ DRDY_int2 = true; }
void IRAM_ATTR int3_ISR(){ DRDY_int3 = true; }
void IRAM_ATTR int4_ISR(){ DRDY_int4 = true; }
void IRAM_ATTR int5_ISR(){ DRDY_int5 = true; }

void setup() {
  I2C_init(I2C_SDA, I2C_SCL); // Initialise I2C protocol
  delay(50); // give sensor time to wake up
  Serial.println("I2C initialised.");
  
  IMUStart(LSM_ADR, INT1_PIN); // Initialise sensor
  delay(50); // give sensor time to wake up
  Serial.println("IMU set up.");
  
  attachInterrupt(digitalPinToInterrupt(INT1_PIN), int1_ISR, RISING);
  delay(50); // give sensor time to wake up
  Serial.println("ISR attached.");

  startScreen();
  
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
  // Check to see if instructions were sent
  if (Serial.available() > 0) {
    CommandChecker();
  }

  // If data is allowed to be output to terminal
  if (Output){
    // Serial.print(" DataReady: "); Serial.print(DRDY_int1); Serial.print(" \n ");
    // Serial.print(" IntPin: "); Serial.print(digitalRead(INT1_PIN)); Serial.print(" \n ");
    // Get data from sensor 1
    if (DRDY_int1 && !pollSens){
      // checkF1(); // Read and print data for F1
      
      float* imuData = SensorRead(LSM_ADR);      // Serial print incoming values from the sensor

      float ax = imuData[0];
      float ay = imuData[1];
      float az = imuData[2];
      float gx = imuData[3];
      float gy = imuData[4];
      float gz = imuData[5];

      Serial.print("Accel X: "); Serial.print(ax);
      Serial.print(" Y: "); Serial.print(ay);
      Serial.print(" Z: "); Serial.println(az);
      
      Serial.print("Gyro X: "); Serial.print(gx);
      Serial.print(" Y: "); Serial.print(gy);
      Serial.print(" Z: "); Serial.println(gz);
      DRDY_int1 = false; // Reset flag
      Serial.print(" DataReady: "); Serial.print(DRDY_int1); Serial.print(" \n ");
      Serial.print(" IntPin: "); Serial.print(digitalRead(INT1_PIN)); Serial.print(" \n ");
    }


    // Continuosly poll sensor (use without interrupts); set with POLL command
    if (pollSens){
      pollSensor(LSM_ADR);
    }

    // // Send as CSV string
    // udp.beginPacket(udpAddress, udpPort);
    // udp.printf("%f,%f,%f,%f,%f,%f,%f,%f,%f\n", ax, ay, az, gx, gy, gz, mx, my, mz);
    // udp.endPacket();

    // delay(10); // ~100 Hz
    // Serial.print(" DataReady: "); Serial.print(DRDY_int1); Serial.print(" \n ");
  }
}

