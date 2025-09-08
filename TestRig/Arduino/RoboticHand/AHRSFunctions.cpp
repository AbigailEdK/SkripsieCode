#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"
#include "AHRSAddresses.h"

// VARIABLES -------------------------------------------
float ahrsData[6];  
float scale_ACCEL = 0.000244f;
float scale_GYRO  = 0.035f;

float accelBiasX = 0;
float accelBiasY = 0;
float accelBiasZ = 0;

float gyroBiasX = 0;
float gyroBiasY = 0;
float gyroBiasZ = 0;

// FUNCTIONS -------------------------------------------
void AHRSAccelStart(uint8_t sensor_addr){

}


void AHRSGyroStart(uint8_t sensor_addr){

}

void AHRSMagStart(uint8_t sensor_addr){

}


void AHRScalibrateGyro(uint8_t sensor_addr, uint16_t samples = 500, uint16_t delay_ms = 5){

}


void AHRScalibrateAccel(uint8_t sensor_addr, uint16_t samples = 500, uint16_t delay_ms = 5){

}

void AHRScalibrateMag(uint8_t sensor_addr, uint16_t samples = 500, uint16_t delay_ms = 5){

}

void AHRSStart(uint8_t sensor_addr){


}


void AHRSPoll(uint8_t sensor_addr){


}


void AHRSTransmit(uint8_t sensor_addr){


}



