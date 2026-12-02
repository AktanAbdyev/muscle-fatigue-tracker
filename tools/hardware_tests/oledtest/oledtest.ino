// Проверка дисплея стандартной библиотекой Wire: весь экран горит, потом полосы
#include <Wire.h>
const uint8_t A = 0x3C;

uint8_t cmd(uint8_t c) {
  Wire.beginTransmission(A); Wire.write(0x00); Wire.write(c); return Wire.endTransmission();
}

void fill(uint8_t pattern, uint8_t colOffset) {
  for (uint8_t page = 0; page < 8; page++) {
    cmd(0xB0 | page); cmd(colOffset & 0x0F); cmd(0x10 | (colOffset >> 4));
    for (uint8_t chunk = 0; chunk < 132 / 12 + 1; chunk++) {
      Wire.beginTransmission(A); Wire.write(0x40);
      for (uint8_t i = 0; i < 12; i++) Wire.write(((chunk * 12 + i) / 8) % 2 ? pattern : 0x00);
      Wire.endTransmission();
    }
  }
}

void initDisplay() {
  const uint8_t init[] = {0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14,
                          0xAD, 0x8B,  // включение питания для SH1106 (SSD1306 игнорирует)
                          0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1,
                          0xDB, 0x40, 0xA4, 0xA6, 0x2E, 0xAF};
  uint8_t err = 0;
  for (uint8_t i = 0; i < sizeof(init); i++) err |= cmd(init[i]);
  Serial.print(F("init err=")); Serial.println(err);
}

void setup() {
  Serial.begin(38400);
  Wire.begin();
  Wire.setClock(100000);
  delay(200);
  initDisplay();
}

void loop() {
  Serial.println(F("STAGE A: all pixels on (A5)"));
  cmd(0xA5);
  delay(4000);
  Serial.println(F("STAGE B: stripes from RAM"));
  cmd(0xA4);
  fill(0xFF, 0);
  delay(4000);
  initDisplay();
}
