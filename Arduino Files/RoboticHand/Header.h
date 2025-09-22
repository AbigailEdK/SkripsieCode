#ifndef Header_h   // Put these two lines at the top of your file.
#define Header_h   // (Use a suitable name, usually based on the file name.)

// INCLUDES --------------------------------------------
#include <Wire.h>
#include <Arduino.h>

// EXTERNAL VARIABLES ----------------------------------
extern volatile bool  Output;
enum Commands {  CMD_ADDR, CMD_FREE, CMD_LOCK, CMD_POLL, CMD_UNKNOWN, CMD_HELP };
extern volatile bool  pollSens;

// IMU VARIABLES
extern float imuData[6];  
extern float scale_XL = 0.000244f;
extern float scale_G  = 0.035f;
extern float XLBiasX = 0;
extern float XLBiasY = 0;
extern float XLBiasZ = 0;
extern float GBiasX = 0;
extern float GBiasY = 0;
extern float GBiasZ = 0;

// AHRS VARIABLES
extern float ahrsData[6];  
extern float scale_ACCEL = 0.000244f;
extern float scale_GYRO  = 0.035f;
extern float accelBiasX = 0;
extern float accelBiasY = 0;
extern float accelBiasZ = 0;
extern float gyroBiasX = 0;
extern float gyroBiasY = 0;
extern float gyroBiasZ = 0;

// Admin Functions -------------------------------------
void startScreen();
Commands parseCommand(const String &cmd);
void CommandChecker();
int16_t read16(uint8_t sensor_addr, uint8_t reg);
void I2C_init(uint8_t I2C_data, uint8_t I2C_clock);
void I2C_AddressFinder();
void SensorTransmit(uint8_t sensor_addr, uint8_t register_addr, uint8_t message, uint16_t wait_ms = 50);

// Mux Functions ---------------------------------------
void muxStartup();
void selectMuxChannel(uint8_t channel);
void muxSearcher();
void MUXreadSensors()

// IMU Functions ---------------------------------------
void IMUAccelStart(uint8_t sensor_addr);
void IMUGyroStart(uint8_t sensor_addr);
void IMUcalibrateGyro(uint8_t sensor_addr, uint16_t samples = 500, uint16_t delay_ms = 5);
void IMUcalibrateAccel(uint8_t sensor_addr, uint16_t samples = 500, uint16_t delay_ms = 5);
void IMUMasterConfig(uint8_t sensor_addr);
void IMUControlStart(uint8_t sensor_addr);
void IMUStart(uint8_t sensor_addr);
void IMUPoll(uint8_t sensor_addr);
void IMUTransmit(uint8_t sensor_addr);

// AHRS Functions --------------------------------------
void AHRSAccelStart(uint8_t sensor_addr);
void AHRSGyroStart(uint8_t sensor_addr);
void AHRSMagStart(uint8_t sensor_addr);
void AHRSControlStart(uint8_t sensor_addr);
void AHRScalibrateGyro(uint8_t sensor_addr, uint16_t samples = 500, uint16_t delay_ms = 5);
void AHRScalibrateAccel(uint8_t sensor_addr, uint16_t samples = 500, uint16_t delay_ms = 5);
void AHRScalibrateMag(uint8_t sensor_addr, uint16_t samples = 500, uint16_t delay_ms = 5);
void AHRSStart();
void AHRSPoll(uint8_t sensor_addr);
void AHRSTransmit(uint8_t sensor_addr);

#endif // Header.h    // Put this line at the end of your file.
