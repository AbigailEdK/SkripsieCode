#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"
#include "MuxAddresses.h"
#include "AHRSAddresses.h"
#include "MadgwickHeader.h"

Madgwick filter_main;       // For AHRS (with mag)
Madgwick filter_imus[5];    // For the 5 IMU-only sensors

void MadgwickInit(uint8_t pollFreq){
  filter_main.begin(pollFreq); 
  for (int i = 0; i < 5; i++) {
    filter_imus[i].begin(pollFreq);
  }
}