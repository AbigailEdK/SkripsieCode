#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"
#include "MuxAddresses.h"
#include "AHRSAddresses.h"

// VARIABLES -------------------------------------------
volatile bool Output = false;
volatile bool pollSens = false;

BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;
bool deviceConnected = false;

float dataBuffer[39] = {0};

// FUNCTIONS -------------------------------------------
// Server callbacks
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    deviceConnected = true;
    Serial.println("BLE client connected!");
  }

  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    Serial.println("BLE client disconnected!");
  }
};

// Startup message of commands
void startScreen(){
  Serial.print("===================================================================== \n");
  Serial.print("---------------------LIST OF AVAILABLE COMMANDS:--------------------- \n");
  Serial.print("===================================================================== \n");
  Serial.print("FREE:  Allow data to be output to the terminal.\n");
  Serial.print("LOCK:  Prevent data from being output to the terminal. \n");
  Serial.print("ADDR:  Get the addresses of all sensors connected to board. \n");
  Serial.print("POLL:  Start/Stop the sensor from polling continuously. \n");
  Serial.print("HELP:  Print start screen again. \n");
  Serial.print("===================================================================== \n");
}

Commands parseCommand(const String &cmd) {
  if (cmd == "ADDR") return CMD_ADDR;
  if (cmd == "FREE") return CMD_FREE;
  if (cmd == "LOCK") return CMD_LOCK;
  if (cmd == "POLL") return CMD_POLL;
  if (cmd == "HELP") return CMD_HELP;
  return CMD_UNKNOWN;
}

void CommandChecker() {
  if (Serial.available() == 0) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();

  switch(parseCommand(cmd)) {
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
    case CMD_POLL:
      if (pollSens){ pollSens = false; Serial.print("Polling locked. \n");}
      else { pollSens = true; Serial.print("Polling opened. \n");}
      break;
    case CMD_HELP:
      startScreen();
      break;
    default:
      Serial.print("Unknown command: "); Serial.println(cmd);
      break;
  }
}

// Transmission to sensor / mux
void SensorTransmit(uint8_t sensor_addr, uint8_t register_addr, uint8_t message, uint16_t wait_ms) {
  Wire.beginTransmission(sensor_addr);
  Wire.write(register_addr);
  Wire.write(message);
  Wire.endTransmission();
  delay(wait_ms);
}

uint8_t SensorReceive(uint8_t sensor_addr, uint8_t reg_addr) {
  Wire.beginTransmission(sensor_addr);   // Start communication
  Wire.write(reg_addr);                  // Tell sensor which register we want
  Wire.endTransmission(false);           // Send, but keep connection for read
  
  Wire.requestFrom((int)sensor_addr, 1); // Ask for 1 byte back
  if (Wire.available()) {
    return Wire.read();                  // Return received byte
  } else {
    return 0; // Return 0 if nothing received (error case)
  }
}

// Read sensor data from registers (single I2C bus version)
int16_t read16(uint8_t sensor_addr, uint8_t reg){
  Wire.beginTransmission(sensor_addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)2);
  
  if (Wire.available() < 2) return 0; // safety check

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

void BluetoothSerialStart(){
  // Initialize BLE
  BLEDevice::init("ESP32S3_BLE"); // BLE device name
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  // Create BLE service
  BLEService* pService = pServer->createService(SERVICE_UUID);

  // Create BLE characteristic
  pCharacteristic = pService->createCharacteristic(
                      CHARACTERISTIC_UUID,
                      BLECharacteristic::PROPERTY_NOTIFY
                    );

  // Add descriptor to allow notifications
  pCharacteristic->addDescriptor(new BLE2902());

  // Start the service
  pService->start();

  // Start advertising
  pServer->getAdvertising()->start();
  Serial.println("Waiting for BLE client to connect...");
}

void BluetoothTransmit(){
  int chunkSizes[] = {9, 6, 6, 6, 6, 6};
  int index = 0;

  for (int chunk = 0; chunk < 6; chunk++) {
      int size = chunkSizes[chunk];
      char msg[200];  // make sure this is large enough for each chunk
      int offset = 0;

      for (int i = 0; i < size; i++) {
          offset += snprintf(msg + offset, sizeof(msg) - offset, "%f", dataBuffer[index]);
          index++;

          if (i < size - 1) {
              offset += snprintf(msg + offset, sizeof(msg) - offset, ",");
          }
      }

      msg[offset] = '\0';
      pCharacteristic->setValue(msg);
      pCharacteristic->notify();  // send this chunk
      delay(10);                  // small delay to prevent BLE overflow
  }
}
