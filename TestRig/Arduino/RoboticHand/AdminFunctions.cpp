#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"

// VARIABLES -------------------------------------------
volatile bool SendData = false;
volatile bool Output = false;
volatile bool pollSens = false;


// FUNCTIONS -------------------------------------------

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
  delay(50);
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