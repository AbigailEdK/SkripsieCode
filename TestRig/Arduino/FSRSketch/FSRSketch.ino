// Pin setup
const int fsrPin = 4;   // ADC pin connected to the divider output (change if needed)
const int VCC    = 3.3;  // ESP32-S3 ADC reference voltage (3.3V typical)

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);  // ESP32 supports 12-bit ADC (0–4095)
}

void loop() {
  // Read raw ADC value
  int rawADC = analogRead(fsrPin);

  // Convert to voltage
  float voltage = (rawADC / 4095.0) * VCC;

  // Compute FSR resistance:
  // Voltage divider: Vout = Vcc * (R_fixed / (R_fixed + R_fsr))
  // Rearranged: R_fsr = (R_fixed * (Vcc - Vout)) / Vout
  const float R_fixed = 10000.0; // 10k resistor in ohms
  float fsrResistance;

  if (voltage > 0) {
    fsrResistance = (R_fixed * (VCC - voltage)) / voltage;
  } else {
    fsrResistance = 1e6; // Arbitrary large number if no pressure
  }

  // Print values
  Serial.print("ADC: ");
  Serial.print(rawADC);
  Serial.print(" | Voltage: ");
  Serial.print(voltage, 3);
  Serial.print(" V | FSR Resistance: ");
  Serial.print(fsrResistance);
  Serial.println(" ohms");

  delay(200);
}
