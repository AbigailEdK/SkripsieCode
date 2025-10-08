#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"
#include "MuxAddresses.h"
#include "AHRSAddresses.h"

void setup() {
  Serial.begin(115200);
  // Serial.println("Starting BLE Server on ESP32-S3...");
  // BluetoothSerialStart();

  WiFiStart();

  I2C_init(I2C_SDA, I2C_SCL); // Initialise I2C protocol
  delay(10); // give sensor time to wake up
  Serial.println("I2C initialised.");

  // IMUStart(LSM_ADR); // Initialise sensor 1
  // Serial.println("IMU set up.");

  // Select sensor to poll
  // selectMuxChannel(F5);
  // delay(100); 
  // // AHRSStart();
  // IMUStart(LSM_ADR);
  
//   startScreen();
}

void loop() {
    // Accept a new client if none connected
    if (!client || !client.connected()) {
        client = server.available();
    }

    if (client && client.connected()) {
        // --- Handle Serial commands ---
        if (Serial.available() > 0) {
            String cmd = Serial.readStringUntil('\n');
            cmd.trim();
            CommandChecker(cmd);
        }

        // --- Handle WiFi commands ---
        if (client.available()) {
            String cmd = client.readStringUntil('\n');
            cmd.trim();
            if (cmd.length() > 0) {
                receivedCommand = cmd;
                commandReady = true;
            }
        }

        // --- Handle command ---
        if (commandReady) {
            CommandChecker(receivedCommand);
            commandReady = false;
        }

        // --- Sensor polling ---
        if (CALIB1 || CALIB2 || pollSens) {
            MUXreadSensors();

            // Example: send dataBuffer to client
            String msg = "";
            for (int i = 0; i < 39; i++) {
                msg += String(dataBuffer[i], 3); // 3 decimal places
                if (i < 38) msg += ",";
            }
            msg += "\n";
            client.print(msg);
        }
    }
}
