// Маленький драйвер OLED 0.96" 128x64 (SSD1306, I2C) без кадрового буфера.
//
// Почему не Adafruit_SSD1306: ей нужен буфер 1024 байта, а у Uno всего 2048.
// Здесь хранится только текст (8 строк по 21 символу) и длины полосок, а пиксели
// вычисляются на лету. Экран рисуется порциями по 8 байт (около 0.3 мс), чтобы
// не задерживать обработку сигнала. Нет дисплея или отошёл провод - трекер
// работает дальше, а дисплей ищется заново каждые 2 с.
//
// Подключение: VCC - 5V, GND - GND, SDA - A4, SCL - A5. Адрес 0x3C или 0x3D.
#pragma once
#include <Arduino.h>
#include <avr/pgmspace.h>

// Шрифт 5x7, по столбцам. Порядок: " %-:!.,", цифры, А-Я (без Ё), "+>"
const uint8_t FONT[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00,  // ' '
  0x63, 0x13, 0x08, 0x64, 0x63,  // '%'
  0x08, 0x08, 0x08, 0x08, 0x08,  // '-'
  0x00, 0x00, 0x36, 0x00, 0x00,  // ':'
  0x00, 0x00, 0x5F, 0x00, 0x00,  // '!'
  0x00, 0x60, 0x60, 0x00, 0x00,  // '.'
  0x00, 0x50, 0x30, 0x00, 0x00,  // ','
  0x3E, 0x51, 0x49, 0x45, 0x3E,  // '0'
  0x00, 0x42, 0x7F, 0x40, 0x00,  // '1'
  0x42, 0x61, 0x51, 0x49, 0x46,  // '2'
  0x21, 0x41, 0x45, 0x4B, 0x31,  // '3'
  0x18, 0x14, 0x12, 0x7F, 0x10,  // '4'
  0x27, 0x45, 0x45, 0x45, 0x39,  // '5'
  0x3C, 0x4A, 0x49, 0x49, 0x30,  // '6'
  0x01, 0x71, 0x09, 0x05, 0x03,  // '7'
  0x36, 0x49, 0x49, 0x49, 0x36,  // '8'
  0x06, 0x49, 0x49, 0x29, 0x1E,  // '9'
  0x7E, 0x09, 0x09, 0x09, 0x7E,  // 'А'
  0x7F, 0x49, 0x49, 0x49, 0x31,  // 'Б'
  0x7F, 0x49, 0x49, 0x49, 0x36,  // 'В'
  0x7F, 0x01, 0x01, 0x01, 0x01,  // 'Г'
  0x60, 0x3E, 0x21, 0x3F, 0x60,  // 'Д'
  0x7F, 0x49, 0x49, 0x49, 0x41,  // 'Е'
  0x63, 0x14, 0x7F, 0x14, 0x63,  // 'Ж'
  0x22, 0x41, 0x49, 0x49, 0x36,  // 'З'
  0x7F, 0x10, 0x08, 0x04, 0x7F,  // 'И'
  0x7C, 0x21, 0x12, 0x09, 0x7C,  // 'Й'
  0x7F, 0x08, 0x14, 0x22, 0x41,  // 'К'
  0x40, 0x3E, 0x01, 0x01, 0x7F,  // 'Л'
  0x7F, 0x02, 0x0C, 0x02, 0x7F,  // 'М'
  0x7F, 0x08, 0x08, 0x08, 0x7F,  // 'Н'
  0x3E, 0x41, 0x41, 0x41, 0x3E,  // 'О'
  0x7F, 0x01, 0x01, 0x01, 0x7F,  // 'П'
  0x7F, 0x09, 0x09, 0x09, 0x06,  // 'Р'
  0x3E, 0x41, 0x41, 0x41, 0x22,  // 'С'
  0x01, 0x01, 0x7F, 0x01, 0x01,  // 'Т'
  0x27, 0x48, 0x48, 0x48, 0x3F,  // 'У'
  0x1C, 0x22, 0x7F, 0x22, 0x1C,  // 'Ф'
  0x63, 0x14, 0x08, 0x14, 0x63,  // 'Х'
  0x3F, 0x20, 0x20, 0x3F, 0x60,  // 'Ц'
  0x07, 0x08, 0x08, 0x08, 0x7F,  // 'Ч'
  0x7F, 0x40, 0x7F, 0x40, 0x7F,  // 'Ш'
  0x3F, 0x20, 0x3F, 0x20, 0x7F,  // 'Щ'
  0x01, 0x7F, 0x48, 0x48, 0x30,  // 'Ъ'
  0x7F, 0x48, 0x30, 0x00, 0x7F,  // 'Ы'
  0x7F, 0x48, 0x48, 0x48, 0x30,  // 'Ь'
  0x22, 0x41, 0x49, 0x49, 0x3E,  // 'Э'
  0x7F, 0x08, 0x3E, 0x41, 0x3E,  // 'Ю'
  0x46, 0x29, 0x19, 0x09, 0x7F,  // 'Я'
  0x08, 0x08, 0x3E, 0x08, 0x08,  // '+'
  0x00, 0x41, 0x22, 0x14, 0x08,  // '>'
};

// Команды включения SSD1306 128x64, постраничная адресация
const uint8_t OLED_INIT[] PROGMEM = {
  0xD5, 0x80,  0xA8, 0x3F,  0xD3, 0x00,  0x40,  0x8D, 0x14,  0x20, 0x02,
  0xA1,  0xC8,  0xDA, 0x12,  0x81, 0x8F,  0xD9, 0xF1,  0xDB, 0x40,
  0xA4,  0xA6,  0x2E,  0xAF
};
// Начала частей, на которые делится настройка (не разрывая команды)
const uint8_t OLED_INIT_PART[] PROGMEM = {0, 7, 13, 19, 25};
const uint8_t OLED_INIT_PARTS = 4;

class Oled {
 public:
  static const uint8_t ROWS = 8, COLS = 21;
  static const uint8_t NO_BAR = 255;

  bool    ok = false;      // дисплей найден и отвечает
  uint8_t bar[ROWS];       // NO_BAR - строка текста, иначе длина полоски 0..127
  bool    inverse[ROWS];   // тёмный текст на светлом фоне
  uint8_t barMark = 0;     // столбец с отметкой порога на полосках
  uint8_t bigRow = NO_BAR; // первая из 3 строк крупного числа (NO_BAR - его нет)

  void begin() {
    PORTC |= _BV(PC4) | _BV(PC5);  // слабая подтяжка SDA/SCL
    clear();
    connect();
  }

  void clear() {
    bigRow = NO_BAR;
    for (uint8_t r = 0; r < ROWS; r++) {
      bar[r] = NO_BAR;
      inverse[r] = false;
      for (uint8_t c = 0; c < COLS; c++) text[r][c] = 0;
    }
  }

  // Строка из памяти программ: F("...") в UTF-8, прописные русские буквы
  void print(uint8_t row, uint8_t col, const __FlashStringHelper *s) {
    PGM_P p = (PGM_P)s;
    uint8_t b;
    while ((b = pgm_read_byte(p++)) && col < COLS) {
      if (b == 0xD0) b = 0x80 | (pgm_read_byte(p++) & 0x3F);  // А..Я -> 0x90..0xAF
      text[row][col++] = glyph(b);
    }
  }

  // То же, но по центру строки
  void printCentered(uint8_t row, const __FlashStringHelper *s) {
    PGM_P p = (PGM_P)s;
    uint8_t n = 0, b;
    while ((b = pgm_read_byte(p++))) if (b != 0xD0) n++;  // русская буква = 2 байта
    print(row, n < COLS ? (COLS - n) / 2 : 0, s);
  }

  // Целое число, выровненное вправо так, чтобы кончалось в столбце lastCol.
  // plus - писать "+" перед положительным числом
  void printInt(uint8_t row, uint8_t lastCol, int v, bool plus = false) {
    bool neg = v < 0, pos = plus && v > 0;
    if (neg) v = -v;
    int8_t c = lastCol;
    do {
      text[row][c--] = DIGIT0 + v % 10;
      v /= 10;
    } while (v && c >= 0);
    if (c >= 0 && (neg || pos)) text[row][c] = glyph(neg ? '-' : '+');
  }

  // Крупное число со знаком % (в 3 раза больше обычного) по центру строк row..row+2.
  // plus - писать "+" перед положительным числом
  void printBig(uint8_t row, int v, bool plus = false) {
    if (v > 999) v = 999;
    if (v < -99) v = -99;
    bigRow = row;
    bigLen = 0;
    if (v < 0) { big[bigLen++] = glyph('-'); v = -v; }
    else if (plus && v > 0) big[bigLen++] = glyph('+');
    uint8_t d[3], n = 0;
    do { d[n++] = v % 10; v /= 10; } while (v);
    while (n) big[bigLen++] = DIGIT0 + d[--n];
    big[bigLen++] = glyph('%');
  }

  // Ровно две цифры (для минут и секунд)
  void print2(uint8_t row, uint8_t col, uint8_t v) {
    text[row][col]     = DIGIT0 + v / 10;
    text[row][col + 1] = DIGIT0 + v % 10;
  }

  // Найти дисплей и включить его. false - не отвечает
  bool connect() {
    // Внутренняя подтяжка SDA (A4) и SCL (A5) к 5 В, как в библиотеке Wire:
    // модули часто тянут линии только к 3.3 В, а Arduino на 5 В
    // уверенно видит "1" лишь от 3.5 В
    DDRC  &= ~(_BV(4) | _BV(5));
    PORTC |=  _BV(4) | _BV(5);
    TWSR = 0;
    // 400 кГц; если на этой скорости дисплей не ответил, в следующий раз 100 кГц
    // (у части модулей слабая подтяжка линий)
    TWBR = slow ? 72 : 12;
    TWCR = _BV(TWEN);
    for (addr = 0x3C; addr <= 0x3D; addr++) {
      ok = true;
      for (uint8_t i = 0; i < OLED_INIT_PARTS; i++) sendInit(i);
      if (ok) break;
    }
    if (!ok) slow = !slow;
    drawing = false;
    frames = 0;
    initPart = OLED_INIT_PARTS;
    return ok;
  }

  bool busy() { return drawing; }

  // Начать вывод нового кадра (текст до конца кадра не менять)
  void startFrame() {
    if (!ok) return;
    if (++frames >= 20) {  // раз в ~10 с повторить настройку:
      frames = 0;          // если у дисплея моргнуло питание, он оживёт сам
      initPart = 0;
    }
    page = col = 0;
    needPos = true;
    drawing = ok;
  }

  // Передать одну порцию кадра. Вызывать, когда нет необработанных отсчётов
  void step() {
    if (!drawing) return;
    if (initPart < OLED_INIT_PARTS) {
      sendInit(initPart++);
      if (!ok) drawing = false;
      return;
    }
    if (needPos) {  // начало страницы: установить позицию
      needPos = false;
      start();
      write(0x00);
      write(0xB0 | page);
      write(0x00);
      write(0x10);
      stop();
      if (!ok) drawing = false;
      return;
    }
    start();
    write(0x40);
    for (uint8_t i = 0; i < 8; i++) write(pixels(page, col + i));
    stop();
    if (!ok) { drawing = false; return; }
    col += 8;
    if (col >= 128) {
      col = 0;
      needPos = true;
      if (++page >= ROWS) drawing = false;
    }
  }

 private:
  static const uint8_t DIGIT0 = 7, LETTER0 = 17, EXTRA0 = 49;
  uint8_t text[ROWS][COLS];  // номера символов в FONT
  uint8_t big[5], bigLen;    // крупное число: номера символов
  uint8_t addr, page, col, frames, initPart;
  bool    drawing = false, needPos = true, slow = false;

  static uint8_t glyph(uint8_t b) {
    if (b >= '0' && b <= '9')   return DIGIT0 + b - '0';
    if (b >= 0x90 && b <= 0xAF) return LETTER0 + b - 0x90;
    switch (b) {
      case '%': return 1;
      case '-': return 2;
      case ':': return 3;
      case '!': return 4;
      case '.': return 5;
      case ',': return 6;
      case '+': return EXTRA0;
      case '>': return EXTRA0 + 1;
    }
    return 0;
  }

  // Столбец символа g, растянутый в 3 раза по высоте: 7 точек -> 21 пиксель на
  // 3 страницах. k - номер страницы. Без циклов и делений: это считается на
  // каждый байт кадра, а время на передачу ограничено
  static uint8_t triple(uint8_t g, uint8_t k) {
    uint8_t b = 0;
    if (k == 0) {        // пиксели 0-7: точки 0,0,0,1,1,1,2,2
      if (g & 0x01) b |= 0x07;
      if (g & 0x02) b |= 0x38;
      if (g & 0x04) b |= 0xC0;
    } else if (k == 1) { // пиксели 8-15: точки 2,3,3,3,4,4,4,5
      if (g & 0x04) b |= 0x01;
      if (g & 0x08) b |= 0x0E;
      if (g & 0x10) b |= 0x70;
      if (g & 0x20) b |= 0x80;
    } else {             // пиксели 16-23: точки 5,5,6,6,6,7,7,7
      if (g & 0x20) b |= 0x03;
      if (g & 0x40) b |= 0x1C;
      if (g & 0x80) b |= 0xE0;
    }
    return b;
  }

  // 8 пикселей столбца x на странице r (младший бит сверху)
  uint8_t pixels(uint8_t r, uint8_t x) {
    if (bigRow != NO_BAR && r >= bigRow && r < bigRow + 3) {
      // символ 18x24: каждая точка шрифта - квадрат 3x3
      uint8_t x0 = (128 + 3 - bigLen * 18) / 2;
      if (x < x0) return 0;
      uint8_t dx = x - x0, cell = dx / 18, sub = (dx % 18) / 3;
      if (cell >= bigLen || sub >= 5) return 0;
      return triple(pgm_read_byte(&FONT[big[cell] * 5 + sub]), r - bigRow);
    }
    if (bar[r] != NO_BAR) {
      if (x == barMark) return x < bar[r] ? 0x00 : 0x7E;  // на полоске - просвет
      if (x == 0 || x == 127 || x < bar[r]) return 0x7E;
      return 0x42;
    }
    uint8_t b = 0;
    if (x >= 1 && x < 1 + COLS * 6) {
      uint8_t cell = (x - 1) / 6, sub = (x - 1) % 6;
      if (sub < 5) b = pgm_read_byte(&FONT[text[r][cell] * 5 + sub]);
    }
    return inverse[r] ? ~b : b;
  }

  void sendInit(uint8_t part) {
    start();
    write(0x00);
    for (uint8_t i = pgm_read_byte(&OLED_INIT_PART[part]); i < pgm_read_byte(&OLED_INIT_PART[part + 1]); i++)
      write(pgm_read_byte(&OLED_INIT[i]));
    stop();
  }

  // --- I2C. После первой же ошибки ok = false и остальные вызовы ничего не делают
  bool wait() {
    for (uint16_t n = 0; n < 2000; n++)
      if (TWCR & _BV(TWINT)) return true;
    return false;
  }

  void fail() {
    ok = false;
    TWCR = 0;  // отпустить линии
    TWCR = _BV(TWEN);
  }

  void start() {
    if (!ok) return;
    TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
    if (!wait()) { fail(); return; }
    TWDR = addr << 1;
    TWCR = _BV(TWINT) | _BV(TWEN);
    if (!wait()) { fail(); return; }
    if ((TWSR & 0xF8) != 0x18) { stop(); fail(); }
  }

  void write(uint8_t b) {
    if (!ok) return;
    TWDR = b;
    TWCR = _BV(TWINT) | _BV(TWEN);
    if (!wait()) { fail(); return; }
    if ((TWSR & 0xF8) != 0x28) { stop(); fail(); }
  }

  void stop() {
    if (!ok) return;
    TWCR = _BV(TWINT) | _BV(TWSTO) | _BV(TWEN);
    for (uint16_t n = 0; n < 2000; n++)
      if (!(TWCR & _BV(TWSTO))) return;
    fail();
  }
};
