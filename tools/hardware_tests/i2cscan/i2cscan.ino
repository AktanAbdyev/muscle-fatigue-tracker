#include <Wire.h>

void report() {
  pinMode(A4, INPUT);
  pinMode(A5, INPUT);
  delay(5);
  int sdaNoPull = digitalRead(A4), sclNoPull = digitalRead(A5);
  int sdaV = analogRead(A4), sclV = analogRead(A5);
  Serial.print(F("SDA(A4) no pullup: ")); Serial.print(sdaNoPull);
  Serial.print(F(" adc=")); Serial.print(sdaV);
  Serial.print(F("  SCL(A5) no pullup: ")); Serial.print(sclNoPull);
  Serial.print(F(" adc=")); Serial.println(sclV);

  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true);
  uint8_t found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    uint8_t e = Wire.endTransmission();
    if (e == 0) { Serial.print(F("FOUND 0x")); Serial.println(a, HEX); found++; }
    else if (e == 5) { Serial.println(F("TIMEOUT (bus stuck)")); break; }
  }
  Serial.print(F("devices: ")); Serial.println(found);
  Wire.end();
}

void setup() {
  Serial.begin(38400);
}

void loop() {
  report();
  delay(1500);
}
