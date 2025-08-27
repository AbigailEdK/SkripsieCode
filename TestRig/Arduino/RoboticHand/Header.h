#ifndef Header_h   // Put these two lines at the top of your file.
#define Header_h   // (Use a suitable name, usually based on the file name.)

// INCLUDES --------------------------------------------
#include <Wire.h>
#include <Arduino.h>

// EXTERNAL VARIABLES ----------------------------------
extern float imuData[6]; 
extern volatile bool  Output;
enum Commands { CMD_START, CMD_STOP, CMD_ADDR, CMD_FREE, CMD_LOCK, CMD_SDATA, CMD_DRDY, CMD_POLL, CMD_UNKNOWN };
extern volatile bool  pollSens;
extern float scale_XL;
extern float scale_G;

// Admin Functions -------------------------------------
void startScreen();
Commands parseCommand(const String &cmd);
void CommandChecker();
int16_t read16(uint8_t sensor_addr, uint8_t reg);
void I2C_init(uint8_t I2C_data, uint8_t I2C_clock);
void I2C_AddressFinder();

// Mux Functions ---------------------------------------
void muxStartup();
void selectMuxChannel(uint8_t channel);
void muxSearcher();

// IMU Functions ---------------------------------------
void IMUTransmit(uint8_t sensor_addr, uint8_t register_addr, uint8_t message, uint16_t wait_ms = 50);
void IMUAccelStart(uint8_t sensor_addr);
void IMUGyroStart(uint8_t sensor_addr);
void IMUMasterConfig(uint8_t sensor_addr);
void IMUControlStart(uint8_t sensor_addr);
void IMUStart(uint8_t sensor_addr);
void pollSensor(uint8_t sensor_addr);

#endif // Header.h    // Put this line at the end of your file.
