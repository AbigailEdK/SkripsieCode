#include "Includes.h"

float imuData[6];  // Allocate storage
volatile bool DRDY_int1 = false;
volatile bool DRDY_int2 = false;
volatile bool DRDY_int3 = false;
volatile bool DRDY_int4 = false;
volatile bool DRDY_int5 = false;
volatile bool SendData = false;
volatile bool Output = false;
volatile bool pollSens = false;


// Global scale factors (set after configuring the sensor)
float scale_XL = 0.000244f;
float scale_G  = 0.035f;

// Startup message of commands
void startScreen(){
  Serial.print("===================================================================== \n");
  Serial.print("---------------------LIST OF AVAILABLE COMMANDS:--------------------- \n");
  Serial.print("===================================================================== \n");
  Serial.print("FREE:  Allow data to be output to the terminal.\n");
  Serial.print("LOCK:  Prevent data from being output to the terminal. \n");
  Serial.print("START: Allow data to be streamed from sensor. \n");
  Serial.print("STOP:  Prevent data from being streamed from sensor. \n");
  Serial.print("ADDR:  Get the addresses of all sensors connected to board. \n");
  Serial.print("SDATA: See if sensor is allowed to output data. \n");
  Serial.print("DRDY:  See the current interrupt flag of the sensor. \n");
  Serial.print("POLL:  Start/Stop the sensor from polling continuously. \n");
  Serial.print("===================================================================== \n");
}

// COMMAND METHODS ===================================================================================== 
Commands parseCommand(const String &cmd) {
  if (cmd == "START") return CMD_START;
  if (cmd == "STOP") return CMD_STOP;
  if (cmd == "ADDR") return CMD_ADDR;
  if (cmd == "FREE") return CMD_FREE;
  if (cmd == "LOCK") return CMD_LOCK;
  if (cmd == "SDATA") return CMD_SDATA;
  if (cmd == "DRDY") return CMD_DRDY;
  if (cmd == "POLL") return CMD_POLL;
  return CMD_UNKNOWN;
}

void CommandChecker() {
  if (Serial.available() == 0) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();

  switch(parseCommand(cmd)) {
    case CMD_START:
      SendData = true;
      Serial.println("Data streaming started. \n");
      break;
    case CMD_STOP:
      SendData = false;
      Serial.println("Data streaming stopped. \n");
      break;
    case CMD_ADDR:
      I2C_AddressFinder();
      break;
    case CMD_FREE:
      Output = true;
      Serial.print("Terminal opened. \n");
      delay(1000);
      break;
    case CMD_LOCK:
      Output = false;
      Serial.print("Terminal locked. \n");
      break;
    case CMD_SDATA:
      Serial.print(" SendData: "); Serial.print(SendData); Serial.print(" \n ");
      break;
    case CMD_DRDY:
      Serial.print(" DataReady: "); Serial.print(DRDY_int1); Serial.print(" \n ");
      break;
    case CMD_POLL:
      if (pollSens){ pollSens = false; Serial.print("Polling locked. \n");}
      else { pollSens = true; Serial.print("Polling opened. \n");}
      break;
    default:
      Serial.print("Unknown command: "); Serial.println(cmd);
      break;
  }
}
// =====================================================================================================

// IMU COMMANDS ========================================================================================
// Transmission to IMU
void messageTransmit(uint8_t sensor_addr, uint8_t register_addr, uint8_t message, uint16_t wait_ms = 10){
  Wire.beginTransmission(sensor_addr);
  Wire.write(register_addr);      
  Wire.write(message);      
  Wire.endTransmission();
  delay(wait_ms);
}

// Wake accelerometer from sleep
void AccelStart(uint8_t sensor_addr){
  // messageTransmit(sensor_addr, CTRL1_XL, 0x7C); // 883 Hz, 8g
  messageTransmit(sensor_addr, CTRL1_XL, 0x10); // 12.5 Hz, 2g
  messageTransmit(sensor_addr, CTRL8_XL, 0x09); // Enable LPF
  // messageTransmit(sensor_addr, CTRL9_XL, 0x38); // Enable measurements of accelerometer
}

// Wake gyroscope from sleep
void GyroStart(uint8_t sensor_addr){
  // messageTransmit(sensor_addr, CTRL2_G, 0x78); // 833 Hz, 1000 dps
  messageTransmit(sensor_addr, CTRL2_G, 0x10); // 12.5 Hz, 245 dps
  messageTransmit(sensor_addr, CTRL4_C, 0x02); // Enable LPF1
  messageTransmit(sensor_addr, CTRL6_C, 0x15); // FTYPE = 01. 195 Hz cutoff
  messageTransmit(sensor_addr, CTRL7_G, 0x00); // Normal, no HPF
}

// Initialise interrupts on sensor
void InterruptStart(uint8_t sensor_addr, uint8_t int_pin){
  messageTransmit(sensor_addr, INT1_CTRL, 0x03); // Enable Data Ready for both accel and gyro
  // messageTransmit(sensor_addr, 0x0B, 0x01);            // DRDY pulsed mode
  pinMode(int_pin, INPUT); // Set interrupt pin for sensor
  Serial.print("INT_PIN state: ");
  Serial.println(digitalRead(int_pin));
}

void MasterConfig(uint8_t sensor_addr){
  messageTransmit(sensor_addr, MASTER_CONFIG, 0x80); // Enable master DRDY on Int1
}

void ControlStart(uint8_t sensor_addr){
  messageTransmit(sensor_addr, CTRL3_C, 0x44);  // BDU, interrupt pads active high, push/pull mode, increment addr
  // messageTransmit(sensor_addr, CTRL6_C, 0x10);  // Normal power mode
  // messageTransmit(sensor_addr, CTRL10_C, 0x38); // Enable measurements and significant motion detection
}

// Start up accel, gyro, and interrupts, and configure IMU
void IMUStart(uint8_t sensor_addr, uint8_t int_pin){
  AccelStart(sensor_addr);
  GyroStart(sensor_addr);
  MasterConfig(sensor_addr);
  ControlStart(sensor_addr);
  // InterruptStart(sensor_addr, int_pin);
}

// Read sensor data from registers
int16_t read16(uint8_t sensor_addr, uint8_t reg){
  Wire.beginTransmission(sensor_addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)2);
  uint8_t l = Wire.read();
  uint8_t h = Wire.read();
  return (int16_t)(h << 8 | l);
}

// Initialise I2C protocol
void I2C_init(uint8_t I2C_data, uint8_t I2C_clock){
  Serial.begin(115200);
  Wire.begin(I2C_data, I2C_clock);
  Wire.setClock(100000);  

  BTSerial.begin("ESP32-BT"); // Bluetooth device name
  Serial.println("Bluetooth started");
}

// Sensor initialiser through mux
void muxStartup(){
  for (uint8_t ch = 0; ch < 7; ch++){
    selectMuxChannel(ch); // Select mux channel to communicate with
    delay(10);            // Delay for switching to happen 
    IMUStart(LSM_ADR, INT1_PIN); // Start up sensor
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
      Serial.print("Channel "); Serial.print(ch);
      Serial.print(" WHO_AM_I: 0x"); Serial.println(whoami, HEX);
    } 
  }
}

void I2C_AddressFinder() {
  byte error, address;
  int nDevices = 0;

  for(address = 1; address < 127; address++ ) { //Loop through all addresses
    Wire.beginTransmission(address);            //Sends START condition
    error = Wire.endTransmission();             //Tries to complete transmission
    if (error == 0) {                           //Device is present (device ACKs)
      Serial.print("I2C device found at 0x");
      Serial.println(address, HEX);
      nDevices++;
    }
  }
  if(nDevices == 0) Serial.println("No I2C devices found");
}

// Print to serial the data from sensor 1
void checkF1(){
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
}

// // Read and return sensor data
// float* SensorRead(uint8_t sensor_addr){
//   static float data[6];
//   static float scale_XL = 0.000244;
//   static float scale_G = 0.035;

//   // float ax = read16(sensor_addr, OUTX_L_XL) * 0.000061;
//   // float ay = read16(sensor_addr, OUTX_L_XL + 2) * 0.000061;
//   // float az = read16(sensor_addr, OUTX_L_XL + 4) * 0.000061;

//   data[0] = read16(sensor_addr, OUTX_L_XL) * scale_XL;      // ax
//   data[1] = read16(sensor_addr, OUTX_L_XL + 2) * scale_XL;  // ay
//   data[2] = read16(sensor_addr, OUTX_L_XL + 4) * scale_XL;  // az

//   data[3] = read16(sensor_addr, OUTX_L_G) * scale_G;       // gx
//   data[4] = read16(sensor_addr, OUTX_L_G + 2) * scale_G;   // gy
//   data[5] = read16(sensor_addr, OUTX_L_G + 4) * scale_G;   // gz

//   return data;
// }

float* SensorRead(uint8_t sensor_addr) {
  static float data[6];
  uint8_t raw[12];

  // Start burst read from OUTX_L_G (gyro) or OUTX_L_XL (accel)
  Wire.beginTransmission(sensor_addr);
  Wire.write(OUTX_L_XL);  // first accel register
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)12);

  for (int i = 0; i < 12; i++) {
    raw[i] = Wire.read();
  }

  // Combine accel
  int16_t ax = (int16_t)(raw[1] << 8 | raw[0]);
  int16_t ay = (int16_t)(raw[3] << 8 | raw[2]);
  int16_t az = (int16_t)(raw[5] << 8 | raw[4]);

  // Combine gyro
  int16_t gx = (int16_t)(raw[7] << 8 | raw[6]);
  int16_t gy = (int16_t)(raw[9] << 8 | raw[8]);
  int16_t gz = (int16_t)(raw[11] << 8 | raw[10]);

  // Apply scaling
  data[0] = ax * scale_XL;
  data[1] = ay * scale_XL;
  data[2] = az * scale_XL;
  data[3] = gx * scale_G;
  data[4] = gy * scale_G;
  data[5] = gz * scale_G;

  return data;
}

// void pollSensor(uint8_t sensor_addr){
//   digitalWrite(LED_PIN, !digitalRead(LED_PIN));

//   float ax = read16(sensor_addr, OUTX_L_XL) * 0.000061;
//   float ay = read16(sensor_addr, OUTX_L_XL + 2) * 0.000061;
//   float az = read16(sensor_addr, OUTX_L_XL + 4) * 0.000061;

//   float gx = read16(sensor_addr, OUTX_L_G) * 0.000061;
//   float gy = read16(sensor_addr, OUTX_L_G + 2) * 0.000061;
//   float gz = read16(sensor_addr, OUTX_L_G + 4) * 0.000061;

//   Serial.print("Accel X: "); Serial.print(ax);
//   Serial.print(" Y: "); Serial.print(ay);
//   Serial.print(" Z: "); Serial.println(az);
  
//   Serial.print("Gyro X: "); Serial.print(gx);
//   Serial.print(" Y: "); Serial.print(gy);
//   Serial.print(" Z: "); Serial.println(gz);

//   delay(50);
// }

void pollSensor(uint8_t sensor_addr) {
  digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  uint8_t raw[12];

  // Burst read accel + gyro in one go
  Wire.beginTransmission(sensor_addr);
  Wire.write(OUTX_L_XL);  // start at accel X low
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)12);

  for (int i = 0; i < 12; i++) {
    raw[i] = Wire.read();
  }

  // Combine accel
  int16_t ax_raw = (int16_t)(raw[1] << 8 | raw[0]);
  int16_t ay_raw = (int16_t)(raw[3] << 8 | raw[2]);
  int16_t az_raw = (int16_t)(raw[5] << 8 | raw[4]);

  // Combine gyro
  int16_t gx_raw = (int16_t)(raw[7] << 8 | raw[6]);
  int16_t gy_raw = (int16_t)(raw[9] << 8 | raw[8]);
  int16_t gz_raw = (int16_t)(raw[11] << 8 | raw[10]);

  // Apply scaling 
  float ax = ax_raw * scale_XL;  
  float ay = ay_raw * scale_XL;
  float az = az_raw * scale_XL;

  float gx = gx_raw * scale_G;     
  float gy = gy_raw * scale_G;
  float gz = gz_raw * scale_G;

  // Print results
  Serial.print("Accel X: "); Serial.print(ax);
  Serial.print(" Y: "); Serial.print(ay);
  Serial.print(" Z: "); Serial.println(az);

  Serial.print("Gyro  X: "); Serial.print(gx);
  Serial.print(" Y: "); Serial.print(gy);
  Serial.print(" Z: "); Serial.println(gz);

  delay(50);
}

// Transmit IMU values in CSV format
void IMUTransmit(uint8_t sensor_addr) {
    uint8_t raw[6];

    // ----- Read accelerometer -----
    Wire.beginTransmission(sensor_addr);
    Wire.write(OUTX_L_XL);  // start at accel X low
    Wire.endTransmission(false);
    Wire.requestFrom(sensor_addr, (uint8_t)6);

    for (int i = 0; i < 6; i++) raw[i] = Wire.read();
    int16_t ax_raw = (int16_t)(raw[1] << 8 | raw[0]);
    int16_t ay_raw = (int16_t)(raw[3] << 8 | raw[2]);
    int16_t az_raw = (int16_t)(raw[5] << 8 | raw[4]);

    float ax = ax_raw * scale_XL;
    float ay = ay_raw * scale_XL; 
    float az = az_raw * scale_XL; 

    // ----- Read gyroscope -----
    Wire.beginTransmission(sensor_addr);
    Wire.write(OUTX_L_G);  // start at gyro X low
    Wire.endTransmission(false);
    Wire.requestFrom(sensor_addr, (uint8_t)6);

    for (int i = 0; i < 6; i++) raw[i] = Wire.read();
    int16_t gx_raw = (int16_t)(raw[1] << 8 | raw[0]);
    int16_t gy_raw = (int16_t)(raw[3] << 8 | raw[2]);
    int16_t gz_raw = (int16_t)(raw[5] << 8 | raw[4]);

    float gx = gx_raw * scale_G; 
    float gy = gy_raw * scale_G; 
    float gz = gz_raw * scale_G; 

    // ----- Send CSV data over Serial (Python-friendly) -----
    // // Terminal
    // Serial.print(ax); Serial.print(",");
    // Serial.print(ay); Serial.print(",");
    // Serial.print(az); Serial.print(",");
    // Serial.print(gx); Serial.print(",");
    // Serial.print(gy); Serial.print(",");
    // Serial.println(gz);  // newline signals end of row

    // Bluetooth
    BTSerial.print(ax); BTSerial.print(",");
    BTSerial.print(ay); BTSerial.print(",");
    BTSerial.print(az); BTSerial.print(",");
    BTSerial.print(gx); BTSerial.print(",");
    BTSerial.print(gy); BTSerial.print(",");
    BTSerial.println(gz);  // newline signals end of row

    delay(10);
}
// =====================================================================================================

