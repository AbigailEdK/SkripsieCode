#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"
#include "MuxAddresses.h"
#include "AHRSAddresses.h"

// Sensor initialiser through mux
void muxStartup(){
  for (uint8_t ch = 0; ch < 7; ch++){
    selectMuxChannel(ch); // Select mux channel to communicate with
    delay(10);            // Delay for switching to happen 
    
    if (ch == P1){ AHRSStart();} // Start up AHRS
    else { IMUStart(LSM_ADR);}   // Start up IMUs 
  }
}

// Select a channel on the mux (0–7)
void selectMuxChannel(uint8_t channel) {
  if (channel > 7) return;

  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << channel);  // each bit corresponds to a channel
  Wire.endTransmission();
}

// Sensor finder through mux 
void muxSearcher(){
  for (uint8_t ch = 0; ch < 7; ch++){
    selectMuxChannel(ch); // Select mux channel to communicate with
    delay(10);            // Delay for switching to happen 

    Wire.beginTransmission(LSM_ADR); // Talk to 0x6B
    Wire.write(WHO_AM_I);           // Point to this register in device
    Wire.endTransmission(false);    // End transmission, but do not release bus
    Wire.requestFrom(LSM_ADR, 1);   // Request 1 byte of data from IMU

    if (Wire.available()) {         // If data received, display it
      uint8_t whoami = Wire.read();
      BTSerial.print("Channel "); BTSerial.print(ch);
      BTSerial.print(" WHO_AM_I: 0x"); BTSerial.println(whoami, HEX);
    } 
  }
}

void MUXreadSensors(){
  selectMuxChannel(ch); // Select mux channel to communicate with
  delay(10);            // Delay for switching to happen 
  
  if (ch == P1){ AHRSPoll(AHRS_ADR);}   // Read data from AHRS sensor
  else { IMUTransmit(LSM_ADR);}         // Read data from all IMUs
}

