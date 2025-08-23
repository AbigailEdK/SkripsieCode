// Simple pulse generator for testing with a logic analyzer
// Connect your analyzer to pin 8 and GND

const int pulsePin = 8;
const int pulsePin2 = 9;

void setup() {
  pinMode(pulsePin, OUTPUT);
  pinMode(pulsePin2, OUTPUT);
}

void loop() {
  digitalWrite(pulsePin, HIGH);  // set pin high
  delay(1); 
  digitalWrite(pulsePin2, HIGH);  // set pin high
  delay(1);                      // wait 1 ms
  digitalWrite(pulsePin, LOW);   // set pin low
  delay(1); 
  digitalWrite(pulsePin2, LOW);   // set pin low
  delay(1);                      // wait 1 ms
}
