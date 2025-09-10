#ifndef Includes.h   // Put these two lines at the top of your file.
#define Includes.h   // (Use a suitable name, usually based on the file name.)

// INCLUDES --------------------------------------------
#include <Wire.h>
#include <Arduino.h>


// PINS ------------------------------------------------
#define I2C_SDA 5
#define I2C_SCL 6
#define LED_PIN 13

// INTERRUPT PINS --------------------------------------
#define INT1_PIN 18
#define INT2_PIN 5
#define INT3_PIN 6
#define INT4_PIN 7
#define INT5_PIN 15
#define INT6_PIN 16

// SENSOR ADDRESSES ------------------------------------
#define LSM_ADR 0x6B
#define MUX_ADDR 0x70

// FIFO REGISTERS --------------------------------------
#define FIFO_CTRL1 0x06
#define FIFO_CTRL2 0x07
#define FIFO_CTRL3 0x08
#define FIFO_CTRL4 0x09
#define FIFO_CTRL5 0x0A

// INTERRUPT REGISTERS ---------------------------------
#define INT1_CTRL 0x0D
#define INT2_CTRL 0x0E

// CONTROL REGISTERS -----------------------------------
#define MASTER_CONFIG 0x1A
#define WAKE_UP_SRC 0x1B
#define STATUS_REG 0x1E
#define WHO_AM_I 0x0F

#define CTRL3_C 0x12
#define CTRL4_C 0x13
#define CTRL5_C 0x14
#define CTRL6_C 0x15
#define CTRL10_C 0x19

// ACCELEROMETER REGISTERS -----------------------------
// CONTROL
#define CTRL1_XL 0x10
#define CTRL8_XL 0x17
#define CTRL9_XL 0x18

// DATA
#define OUTX_L_XL 0x28
#define OUTX_H_XL 0x29
#define OUTY_L_XL 0x2A
#define OUTY_H_XL 0x2B
#define OUTZ_L_XL 0x2C
#define OUTZ_H_XL 0x2D

// GYROSCOPE REGISTERS ---------------------------------
// CONTROL
#define CTRL2_G 0x11
#define CTRL7_G 0x16

// DATA
#define OUTX_L_G 0x22
#define OUTX_H_G 0x23
#define OUTY_L_G 0x24
#define OUTY_H_G 0x25
#define OUTZ_L_G 0x26
#define OUTZ_H_G 0x27

// EXTERNAL VARIABLES ----------------------------------
extern float imuData[6]; 
extern volatile bool  DRDY_int1;
extern volatile bool  DRDY_int2;
extern volatile bool  DRDY_int3;
extern volatile bool  DRDY_int4;
extern volatile bool  DRDY_int5;
extern volatile bool  SendData;
extern volatile bool  Output;
enum Commands { CMD_START, CMD_STOP, CMD_ADDR, CMD_FREE, CMD_LOCK, CMD_SDATA, CMD_DRDY, CMD_POLL, CMD_UNKNOWN };
extern volatile bool  pollSens;
extern float scale_XL;
extern float scale_G;
extern BluetoothSerial BTSerial;  // tells the compiler this exists in another file


// FUNCTION DEFINITIONS --------------------------------
void AccelStart(uint8_t sensor_addr);
void GyroStart(uint8_t sensor_addr);
void InterruptStart(uint8_t sensor_addr, uint8_t int_pin);
void MasterConfig(uint8_t sensor_addr);
void ControlStart(uint8_t sensor_addr);
void IMUStart(uint8_t sensor_addr, uint8_t int_pin);
int16_t read16(uint8_t sensor_addr, uint8_t reg);
void I2C_init(uint8_t I2C_data, uint8_t I2C_clock);
void muxStartup();
float* SensorRead(uint8_t sensor_addr);
void selectMuxChannel(uint8_t channel);
void muxSearcher();
void I2C_AddressFinder();
void CommandChecker();
void checkF1();
Commands parseCommand(const String &cmd);
void pollSensor(uint8_t sensor_addr);
void startScreen();
void IMUTransmit(uint8_t sensor_addr);

void IRAM_ATTR int1_ISR();
void IRAM_ATTR int2_ISR();
void IRAM_ATTR int3_ISR();
void IRAM_ATTR int4_ISR();
void IRAM_ATTR int5_ISR();

#endif // Includes.h    // Put this line at the end of your file.
