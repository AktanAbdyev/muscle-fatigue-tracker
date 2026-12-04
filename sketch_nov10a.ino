// Muscle Fatigue Tracker - этап 3: фильтрация ЭМГ + оценка усталости + OLED-дисплей
// 3 ЭМГ-датчика на A0, A1, A2 -> OLED 128x64 (I2C: SDA - A4, SCL - A5)
//                             -> Serial Plotter (38400 бод), если подключён компьютер
//
// Отсчёты берёт таймер (прерывание), поэтому дисплей и Serial не сбивают их шаг.
//
// Цепочка для каждого канала (частота опроса 500 Гц):
//   АЦП -> ВЧ-фильтр 20 Гц -> гребенчатый режектор -> выпрямление -> НЧ-фильтр 4 Гц
//          (4-й порядок:       (убирает наводку сети   (|x|)          (огибающая =
//           смещение, дрейф,    50 Гц и её гармоники)                  "сила" мышцы)
//           артефакты движения)
//
// Пока мышца напряжена, раз в секунду считаются два признака:
//   - средняя частота ЭМГ (при усталости спектр сдвигается вниз) - главный признак;
//   - средняя амплитуда (огибающая) - чтобы видеть, держится ли усилие.
// По всем секундам работы через точки проводится прямая (метод наименьших
// квадратов). Индекс усталости - на сколько % прямая частоты опустилась от
// начала работы до текущей секунды. Прямая не зависит от неудачного начала
// и сглаживает скачки частоты при колебаниях усилия.
// Встроенный светодиод (пин 13) загорается, когда частота упала на FATIGUE_LIMIT %.
//
// Каждое удержание - отдельное измерение (за паузу частота быстро
// восстанавливается, и прямая через несколько подходов сгладила бы усталость).
// Когда мышца расслабилась, на дисплее итог: насколько устала мышца, оценка
// словами, частота и амплитуда в начале и в конце, время работы. Итог виден,
// пока мышца снова не напряжётся дольше 2 с.
//
// Общее состояние мышцы (восстановлена / устала) - между подходами.
// Первый подход после включения - эталон: средняя частота его первых 5 секунд
// (мышца отдохнувшая). В начале каждого следующего подхода с тем же грузом
// частота сравнивается с эталоном: если она ниже на 8% и больше - мышца не
// восстановилась, если меньше чем на 5% - восстановилась. Подход, который
// закончился усталостью 8% и больше, сразу переводит в "устали". Сравнение
// не делается, если усилие сильно отличается от эталонного (частота зависит
// от силы) или датчик был в упоре. Состояние меняет только замер, не таймер.
//
// Что показывать, выбирается буквой в строке "Type Message" плоттера:
//   r - сырой сигнал, f - после фильтров                     (все 3 датчика)
//   e - огибающая трёх датчиков и общая напряжённость (all)
//   n - средняя частота, Гц (0 - мышца расслаблена)          (общая)
//   k - индекс усталости: падение частоты от начала, %       (общий)
//   d - спад амплитуды от начала, %                          (общий)
//   1, 2, 3 - один канал, все этапы сразу: raw, filt, env
//   s - включить/выключить фиксированный масштаб графика
//   t - одна строка диагностики: потери отсчётов, очередь, память, дисплей
//   i - итог последнего измерения (то же, что на экране итога) и общее состояние
//   c - сбросить эталон: следующий подход станет новым эталоном
//
// Три датчика дают одно общее измерение: частота считается по их общим
// суммам, напряжённость - средняя огибающая, сокращение начинается, когда
// напряжение видит хотя бы один датчик.
#include "oled.h"

char view = 'e';

// Фиксированный масштаб. Serial Plotter сам подгоняет ось под данные и в покое
// растягивает шум на весь экран. Две постоянные линии min и max не дают ему
// сузить ось меньше заданных границ (галочки min/max в плоттере не снимать -
// скрытая линия перестаёт учитываться в масштабе).
bool fixedScale = true;

void printScale() {
  int lo, hi;
  switch (view) {
    case 'r': lo = 0;    hi = 700; break;  // сырой сигнал (смещение ~315)
    case 'f': lo = -100; hi = 100; break;  // после фильтров
    case 'n': lo = 0;    hi = 150; break;  // частота, Гц
    case 'k': lo = -10;  hi = 30;  break;  // индекс усталости, %
    case 'd': lo = -20;  hi = 80;  break;  // спад амплитуды, %
    default:  lo = 0;    hi = 100; break;  // огибающая
  }
  Serial.print(F("\tmin:")); Serial.print(lo);
  Serial.print(F("\tmax:")); Serial.print(hi);
}

const uint8_t PINS[3] = {A0, A1, A2};
const uint8_t LED = 13;

const float FS = 500.0;            // опрос 500 раз в секунду (задаёт Timer1)
const uint8_t TICK_SAMPLES = 10;   // "тик" = 10 отсчётов = 20 мс: вывод 50 раз в секунду

// ---------------------------------------------------------------- опрос по таймеру

// Timer1 каждые 2 мс запускает АЦП, прерывания АЦП снимают A0, A1, A2 и кладут
// тройку в очередь. loop() разбирает очередь. Даже если loop() на несколько
// миллисекунд занят дисплеем или Serial, шаг между отсчётами остаётся ровным -
// это нужно гребёнке (10 отсчётов = 20 мс) и формуле частоты.
const uint8_t QUEUE = 32;                  // запас 62 мс; степень двойки
volatile uint16_t queue[QUEUE][3];
volatile uint8_t  qHead;                   // куда пишет прерывание
volatile uint8_t  qTail;                   // откуда читает loop()
volatile uint16_t qLost;                   // потеряно отсчётов (очередь полна)
volatile uint8_t  adcCh;
uint8_t qMax;                              // наибольшее заполнение очереди

ISR(TIMER1_COMPA_vect) {
  adcCh = 0;
  ADMUX = _BV(REFS0);                      // A0, опора = питание платы (как analogRead)
  ADCSRA |= _BV(ADSC);
}

ISR(ADC_vect) {
  static uint16_t sample[3];
  sample[adcCh] = ADC;
  if (++adcCh < 3) {
    ADMUX = _BV(REFS0) | adcCh;            // A1, A2
    ADCSRA |= _BV(ADSC);
    return;
  }
  uint8_t next = (qHead + 1) & (QUEUE - 1);
  if (next == qTail) { qLost++; return; }
  for (uint8_t i = 0; i < 3; i++) queue[qHead][i] = sample[i];
  qHead = next;
}

void startSampling() {
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS11);         // CTC, 16 МГц / 8 = 2 МГц
  TCNT1  = 0;
  OCR1A  = 3999;                           // 2 МГц / 4000 = 500 Гц
  TIMSK1 = _BV(OCIE1A);
  ADCSRA |= _BV(ADIF) | _BV(ADIE);         // дальше analogRead() не вызывать
  interrupts();
}

// Сейчас АЦП молчит и до следующего замера ещё не меньше 0.5 мс. Порции на
// дисплей передаются только в это время: SDA/SCL - ножки того же порта, что и A0-A2.
bool adcQuiet() {
  uint16_t t = TCNT1;                      // 2 отсчёта таймера = 1 мкс
  return t >= 700 && t <= 3000;            // три преобразования занимают первые ~650
}

uint8_t queued() { return (qHead - qTail) & (QUEUE - 1); }

// ---------------------------------------------------------------- фильтры

// Звено второго порядка (биквад), транспонированная прямая форма II
struct Biquad {
  float b0, b1, b2, a1, a2;  // коэффициенты
  float z1, z2;              // память фильтра

  float step(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }

  // Выставить память так, будто на входе давно стоит постоянный уровень x0
  // (для ВЧ-фильтра выход тогда сразу 0, без всплеска при включении)
  void prime(float x0) {
    z1 = -b0 * x0;
    z2 = b2 * x0;
  }
};

// Коэффициенты рассчитаны для частоты опроса 500 Гц.
// ВЧ-фильтр - Баттерворт 4-го порядка (два звена подряд): ниже 20 Гц спадает
// вдвое круче, чем 2-й порядок (-24 дБ на 10 Гц вместо -12), и лучше давит
// артефакты движения проводов и кожи (5-20 Гц), которые тянули бы частоту вниз.
#define HP_20HZ_A {0.80039356, -1.60078712, 0.80039356, -1.57523998, 0.62633426, 0, 0}  // ВЧ 20 Гц, звено 1 (Q = 0.54)
#define HP_20HZ_B {0.89875730, -1.79751460, 0.89875730, -1.76882786, 0.82620133, 0, 0}  // ВЧ 20 Гц, звено 2 (Q = 1.31)
#define LP_4HZ    {0.00060131,  0.00120262, 0.00060131, -1.90191356, 0.90431880, 0, 0}  // НЧ 4 Гц без выброса (Q = 0.5)

Biquad highpassA[3] = {HP_20HZ_A, HP_20HZ_A, HP_20HZ_A};
Biquad highpassB[3] = {HP_20HZ_B, HP_20HZ_B, HP_20HZ_B};
Biquad lowpass[3]   = {LP_4HZ, LP_4HZ, LP_4HZ};

// Гребенчатый режектор: сравнивает сигнал с тем, каким он был один период сети назад
// (20 мс = 10 отсчётов). Всё, что повторяется каждые 20 мс, вычитается,
// поэтому гасятся и 50 Гц, и гармоники 100, 150, 200, 250 Гц.
const uint8_t MAINS_PERIOD = 10;
float combMem[3][MAINS_PERIOD];
uint8_t combPos;

float comb(uint8_t ch, float x) {
  float w = x + 0.5 * combMem[ch][combPos];
  float y = 0.75 * (w - combMem[ch][combPos]);
  combMem[ch][combPos] = w;
  return y;
}

int   raw[3];        // отсчёт АЦП
float filtered[3];   // ЭМГ после ВЧ-фильтра и режектора
float envelope[3];   // огибающая
float prevFilt[3];   // предыдущий отфильтрованный отсчёт (для производной)

// ---------------------------------------------------------------- усталость

// Начало и конец сокращения - по огибающей с задержкой по времени,
// чтобы короткие выбросы шума не считались сокращением.
// Пороги подобраны по записям: в покое огибающая ~1 (выбросы до 9 на доли секунды),
// при напряжении 10-90.
const float START_LEVEL = 6;    // выше - мышца напряжена...
const int   START_TICKS = 15;   // ...если держится 0.3 с
const float STOP_LEVEL  = 4;    // ниже - мышца расслаблена...
const int   STOP_TICKS  = 50;   // ...если держится 1 с

const int   WINDOW      = 500;  // окно расчёта: 1 с (500 отсчётов)
const float SMOOTH      = 0.2;  // сглаживание амплитуды по секундам (~5 с)
const float FATIGUE_LIMIT = 8;  // падение частоты, %, при котором горит светодиод
const float MIN_AMP     = 0.3;  // секунды слабее 30% текущей амплитуды в индекс не идут:
                                // это расслабление, оно ложно поднимало индекс в конце
const int   MIN_POINTS  = 9;    // прямую по меньшему числу секунд шум сильно качает:
                                // индекс считается с ~10-й секунды работы

// Оценка словами по падению частоты, %. Границы условные: по литературе
// к полному утомлению средняя частота ЭМГ падает примерно на 20-40%
const float LEVEL_MEDIUM = 15;
const float LEVEL_STRONG = 25;  // ниже FATIGUE_LIMIT - усталости нет

// Начало подхода для сравнения с эталоном: средняя частота и амплитуда первых
// CHECK_POINTS секунд в прямой (со 2-й по 6-ю секунду). Не начало прямой:
// на коротком проверочном подходе её сильно качает шум, а среднее устойчивее
// и одинаково считается в эталоне и в проверке.
const uint8_t CHECK_POINTS = 5;

int roundInt(float x) { return (int)(x < 0 ? x - 0.5 : x + 0.5); }

// Мышца целиком: три датчика дают одно измерение
struct Muscle {
  bool  active;        // мышца напряжена
  int   above, below;  // сколько тиков подряд огибающая выше START / ниже STOP
  float sumX2;         // сумма квадратов сигнала за окно (по всем датчикам)
  float sumD2;         // сумма квадратов приращений (производной) за окно
  float sumEnv;        // сумма напряжённости за окно
  int   count;         // отсчётов в окне
  int   seconds;       // сколько полных секунд длится текущее сокращение
  int   work;          // секунд, учтённых в измерении (это и есть ось времени)
  // Прямые "частота от времени" и "амплитуда от времени". Суммы копятся по
  // шагам (алгоритм Уэлфорда): во float так меньше ошибок округления
  int   n;                  // секунд в прямой
  float mx, mf, ma;         // средние время, частота, амплитуда
  float sxx, sxf, sxa;      // суммы произведений отклонений
  int   x0, x1;             // первая и последняя секунда в прямой
  float ampS;               // сглаженная амплитуда - отсекать расслабление
  float freq;               // средняя частота за последнюю секунду, Гц
  float fatigue;            // индекс усталости: падение частоты, %
  float drop;               // спад амплитуды, %
  bool  shortTry;           // было сокращение, но слишком короткое для оценки
  float startF, startA;     // суммы частоты и амплитуды первых CHECK_POINTS секунд
  bool  startSat;           // в эти секунды какой-то датчик был в упоре
  // Итог работы - показывается после расслабления
  bool  hasResult;
  int   resFatigue;         // индекс усталости, %
  int   resFreq0, resFreq1; // частота в начале и в конце, Гц
  int   resAmp;             // изменение амплитуды, %
  int   resWork;            // время работы, с

  bool ready() { return n >= MIN_POINTS; }

  void startWork() {
    work = n = 0;
    mx = mf = ma = sxx = sxf = sxa = 0;
    fatigue = drop = 0;
    shortTry = false;
    startF = startA = 0;
    startSat = false;
  }

  // Добавить секунду x с частотой f и амплитудой a
  void addPoint(int x, float f, float a) {
    if (n == 0) x0 = x;
    x1 = x;
    n++;
    if (n <= CHECK_POINTS) { startF += f; startA += a; }
    float dx = x - mx;
    mx  += dx / n;
    mf  += (f - mf) / n;
    ma  += (a - ma) / n;
    sxx += dx * (x - mx);
    sxf += dx * (f - mf);
    sxa += dx * (a - ma);
  }

  // Значения прямых в секунду x
  float lineF(int x) { return sxx > 0 ? mf + sxf / sxx * (x - mx) : mf; }
  float lineA(int x) { return sxx > 0 ? ma + sxa / sxx * (x - mx) : ma; }

  // Индекс усталости и спад амплитуды: прямая в конце против прямой в начале
  void updateIndex() {
    float f0 = lineF(x0), a0 = lineA(x0);
    if (f0 > 1)    fatigue = 100 * (1 - lineF(x1) / f0);
    if (a0 > 0.01) drop    = 100 * (1 - lineA(x1) / a0);
  }

  // Мышца расслабилась: запомнить итог работы
  void finishContraction() {
    if (ready()) {
      hasResult  = true;
      shortTry   = false;
      resFatigue = roundInt(fatigue);
      resFreq0   = roundInt(lineF(x0));
      resFreq1   = roundInt(lineF(x1));
      resAmp     = roundInt(-drop);
      resWork    = work;
    } else if (work >= 2 && n < CHECK_POINTS) {
      shortTry = true;            // ничего не измерено - подсказать держать дольше
    }
  }

  // Средняя частота по формуле Райса: для сигнала с частотой f отношение
  // "сила производной / сила сигнала" равно (2 sin(pi f / FS))^2.
  // Отсюда f = FS/pi * asin(sqrt(sumD2/sumX2) / 2). Без БПФ - хватает двух сумм.
  // Суммы общие для трёх датчиков, поэтому каждый входит с весом своей силы
  // сигнала: слабый или отключённый датчик на частоту почти не влияет.
  float meanFrequency() {
    if (sumX2 <= 0) return 0;
    float r = sqrt(sumD2 / sumX2) / 2;
    if (r > 1) r = 1;
    return FS / PI * asin(r);
  }

  void resetWindow() {
    sumX2 = sumD2 = sumEnv = 0;
    count = 0;
  }
};

Muscle mus;
float level;         // напряжённость: средняя огибающая датчиков

// Сигнал упирается в предел датчика: плохой контакт или велико усиление.
// По записям 12.11 датчик насыщается на 0 и на 625-633 (около 3.1 В).
// Такой датчик в расчёт не берётся, пока не придёт в норму.
const int SAT_LOW   = 2;
const int SAT_HIGH  = 620;
const int SAT_LIMIT = 25;       // больше 5% отсчётов за секунду
int  satCount[3], satTotal;
bool saturated[3];

// ---------------------------------------------------------------- общее состояние

// Мышца восстановлена или устала - между подходами, а не внутри одного.
// Эталон - начало первого подхода после включения (мышца отдохнувшая).
// "Отставание" - на сколько % частота ниже эталона по последнему замеру.
const float TIRED_LEVEL     = 8;    // отставание с этого % - мышцы устали (= FATIGUE_LIMIT)
const float RECOVERED_LEVEL = 5;    // меньше - восстановились. Между 5 и 8 состояние
                                    // не меняется: разброс среднего за 5 с ~2-3%
                                    // (по записи data/live_hold_2026-12-02.tsv)
// Частота зависит от силы, поэтому сравнивать можно только подходы с похожим
// усилием (тот же груз). Верхняя граница шире: у уставшей мышцы при том же грузе
// амплитуда выше (включаются новые двигательные единицы) - это не другой груз.
const float EFFORT_LOW  = 0.7;
const float EFFORT_HIGH = 1.5;

enum { ST_UNKNOWN, ST_RECOVERED, ST_TIRED };                  // состояние
enum { CHK_NONE, CHK_REF, CHK_START, CHK_END, CHK_EFFORT, CHK_SAT };  // чем оно получено

struct Condition {
  uint8_t state = ST_UNKNOWN;
  uint8_t check = CHK_NONE;  // последний замер
  float fRef, aRef;          // эталон: частота, Гц, и амплитуда начала подхода
  float startDef;            // отставание в начале текущего подхода, %
  bool  startOk;             // в начале текущего подхода сравнение удалось
  int   deficit;             // отставание по последнему удачному замеру, %
  bool  rested;              // был хоть один подход - идёт отдых
  unsigned long restFrom;    // когда закончился последний подход, мс

  // Решение по отставанию def, %, с запасом между границами (гистерезис)
  void judge(float def) {
    deficit = roundInt(def);
    if (def >= TIRED_LEVEL) state = ST_TIRED;
    else if (def < RECOVERED_LEVEL || state == ST_UNKNOWN) state = ST_RECOVERED;
  }

  // Набрались первые секунды подхода: частота f, амплитуда a
  void checkStart(float f, float a, bool sat) {
    startOk = false;
    if (sat) { check = CHK_SAT; return; }      // датчик в упоре - замер неверный
    if (fRef <= 0) {                           // первый подход - эталон
      fRef = f; aRef = a;
      startDef = 0; startOk = true;
      check = CHK_REF;
      judge(0);
      return;
    }
    float r = a / aRef;
    if (r < EFFORT_LOW || r > EFFORT_HIGH) { check = CHK_EFFORT; return; }
    float def = 100 * (1 - f / fRef);
    // Частота выше эталона: эталон был снят не совсем отдохнувшей мышцей.
    // Поднимаем его на половину разницы, а не до нового значения, чтобы один
    // случайно высокий замер не делал все следующие "уставшими".
    if (def < 0) {
      fRef += 0.5 * (f - fRef);
      aRef += 0.5 * (a - aRef);
      def = 100 * (1 - f / fRef);
    }
    startDef = def; startOk = true;
    check = CHK_START;
    judge(def);
  }

  // Подход закончился, индекс усталости внутри него fatigue, %.
  // Отставание в конце = начало подхода и падение за подход вместе:
  // f_конец / f_эталон = (1 - D/100) * (1 - F/100)
  void endOfHold(float fatigue) {
    float def = startOk ? 100 - (100 - startDef) * (100 - fatigue) / 100 : fatigue;
    // Без удачного сравнения в начале можно сказать только "устали"
    if (startOk || def >= TIRED_LEVEL) { check = CHK_END; judge(def); }
  }

  void reset() {
    state = ST_UNKNOWN;
    check = CHK_NONE;
    fRef = 0;
    startOk = false;
  }

  int restSeconds() { return rested ? (millis() - restFrom) / 1000 : 0; }
};

Condition cond;

// Вызывается каждый тик (20 мс)
void updateMuscle() {
  Muscle &c = mus;
  // Начало и конец сокращения - по самому сильному исправному датчику:
  // так хватает и одного датчика на мышце
  float e = 0;
  for (int i = 0; i < 3; i++)
    if (!saturated[i] && envelope[i] > e) e = envelope[i];

  if (!c.active) {
    c.above = (e > START_LEVEL) ? c.above + 1 : 0;
    if (c.above >= START_TICKS) {   // новое сокращение - новое измерение
      c.active = true;
      c.below = 0;
      c.seconds = 0;
      c.freq = 0;
      c.resetWindow();
      c.startWork();
    }
    return;
  }

  c.below = (e < STOP_LEVEL) ? c.below + 1 : 0;
  if (c.below >= STOP_TICKS) {
    c.active = false;
    c.above = 0;
    c.freq = 0;
    c.finishContraction();
    if (c.ready()) cond.endOfHold(c.fatigue);
    if (c.work >= 2) { cond.rested = true; cond.restFrom = millis(); }
    return;
  }
  if (c.n < CHECK_POINTS)                       // начало подхода - следим за упором
    for (int i = 0; i < 3; i++) if (saturated[i]) c.startSat = true;

  if (c.count < WINDOW) return;  // секунда ещё не набралась

  float f = c.meanFrequency();
  float a = c.sumEnv / c.count;
  c.resetWindow();
  c.seconds++;
  c.work++;
  c.freq = f;
  // Началась новая работа длиннее случайного всплеска - старый итог уже не нужен
  if (c.work == 2 && c.n == 0) c.hasResult = false;

  if (c.seconds == 1) return;                 // 1-я секунда сокращения - нарастание
  if (c.n == 0) c.ampS = a;
  else if (a < MIN_AMP * c.ampS) return;      // почти расслаблена - в прямую не берём
  else c.ampS += SMOOTH * (a - c.ampS);
  c.addPoint(c.work, f, a);
  if (c.n == CHECK_POINTS)                      // начало подхода набралось - сравнить с эталоном
    cond.checkStart(c.startF / CHECK_POINTS, c.startA / CHECK_POINTS, c.startSat);
  if (c.ready()) c.updateIndex();
}

// ---------------------------------------------------------------- дисплей

Oled oled;
const float LEVEL_FULL = 40;    // полоска напряжённости во всю ширину
                                // (в покое ~1, при удержании груза 10-25)

// Время мм:сс в правом углу строки
void printTime(uint8_t row, int s) {
  if (s > 5999) s = 5999;
  oled.print2(row, 16, s / 60);
  oled.print(row, 18, F(":"));
  oled.print2(row, 19, s % 60);
}

const __FlashStringHelper *verdict(int f) {
  if (f < FATIGUE_LIMIT) return F("УСТАЛОСТИ НЕТ");
  if (f < LEVEL_MEDIUM)  return F("ЛЕГКАЯ УСТАЛОСТЬ");
  if (f < LEVEL_STRONG)  return F("СРЕДНЯЯ УСТАЛОСТЬ");
  return F("СИЛЬНАЯ УСТАЛОСТЬ");
}

// Экран итога после работы:
//   ИТОГ            01:25
//          18%            (крупно)
//   СРЕДНЯЯ УСТАЛОСТЬ
//   ЧАСТОТА  92 > 75 ГЦ
//   АМПЛИТУДА -25%
//   НАПРЯГИТЕ ДЛЯ ПОВТОРА
void composeResult() {
  Muscle &c = mus;

  oled.print(0, 0, F("ИТОГ"));
  printTime(0, c.resWork);
  oled.inverse[0] = true;

  oled.printBig(1, c.resFatigue);
  oled.printCentered(4, verdict(c.resFatigue));
  oled.inverse[4] = c.resFatigue >= FATIGUE_LIMIT;

  oled.print(5, 0, F("ЧАСТОТА"));
  oled.printInt(5, 10, c.resFreq0);
  oled.print(5, 12, F(">"));
  oled.printInt(5, 16, c.resFreq1);
  oled.print(5, 18, F("ГЦ"));

  oled.print(6, 0, F("АМПЛИТУДА"));
  oled.printInt(6, 13, c.resAmp, true);
  oled.print(6, 14, F("%"));
  if (c.resAmp <= -30) oled.print(6, 16, F("!"));  // усилие ослабло - индекс менее надёжен

  // Внизу - общее состояние (подробно - на соседней странице)
  if (cond.state == ST_UNKNOWN)     oled.print(7, 0, F("НАПРЯГИТЕ ДЛЯ ПОВТОРА"));
  else if (cond.state == ST_TIRED)  oled.printCentered(7, F("МЫШЦЫ УСТАЛИ"));
  else                              oled.printCentered(7, F("МЫШЦЫ ВОССТАНОВЛЕНЫ"));
}

// Экран общего состояния между подходами:
//   СОСТОЯНИЕ МЫШЦ  03:10  (время отдыха после последнего подхода)
//          -12%            (крупно: частота ниже эталона на 12%)
//      МЫШЦЫ УСТАЛИ
//   ОТ ЭТАЛОНА  92 ГЦ
//   ПО НАЧАЛУ ПОДХОДА      (чем получена оценка)
//   ОТДЫХ, ПОТОМ ПРОВЕРКА
void composeCondition() {
  Condition &s = cond;
  Muscle &c = mus;

  oled.print(0, 0, F("СОСТОЯНИЕ МЫШЦ"));
  printTime(0, s.restSeconds());
  oled.inverse[0] = true;

  oled.printBig(1, -s.deficit, true);  // "+" - частота выше эталона
  bool tired = s.state == ST_TIRED;
  oled.printCentered(4, tired ? F("МЫШЦЫ УСТАЛИ") : F("МЫШЦЫ ВОССТАНОВЛЕНЫ"));
  oled.inverse[4] = tired;

  oled.print(5, 0, F("ОТ ЭТАЛОНА"));
  oled.printInt(5, 14, roundInt(s.fRef));
  oled.print(5, 16, F("ГЦ"));

  switch (s.check) {
    case CHK_REF:    oled.print(6, 0, F("ЭТАЛОН ЗАПИСАН"));        break;
    case CHK_START:  oled.print(6, 0, F("ПО НАЧАЛУ ПОДХОДА"));     break;
    case CHK_END:    oled.print(6, 0, F("ПО КОНЦУ ПОДХОДА"));      break;
    case CHK_EFFORT: oled.print(6, 0, F("ДРУГОЕ УСИЛИЕ: ПОВТОР")); break;
    case CHK_SAT:    oled.print(6, 0, F("УПОР ДАТЧИКА: ПОВТОР"));  break;
  }

  if (c.shortTry)  oled.print(7, 0, F("ДЕРЖИТЕ ДОЛЬШЕ 10 С"));
  else if (tired)  oled.print(7, 0, F("ОТДЫХ, ПОТОМ ПРОВЕРКА"));
  else             oled.print(7, 0, F("МОЖНО НАГРУЖАТЬ"));
}

// Экран во время работы и в покое:
//   УСТАЛОСТЬ МЫШЦ  00:26
//   НАПРЯЖЕНИЕ       95%  (от начала удержания)
//   ##########----------  (полоска напряжённости)
//          12%            (крупно, усталость - с ~10-й секунды)
//   ЧАСТОТА  84 ГЦ
//   ДЕРЖИТЕ УСИЛИЕ
void composeScreen() {
  oled.clear();
  Muscle &c = mus;

  // Мышца расслаблена: итог последнего подхода и общее состояние.
  // Если есть и то и другое - по очереди, по 4 с
  if (!c.active) {
    bool known = cond.state != ST_UNKNOWN;
    if (c.hasResult && (!known || (millis() / 4000) % 2 == 0)) { composeResult(); return; }
    if (known) { composeCondition(); return; }
  }

  bool ready = c.active && c.ready();
  oled.print(0, 0, F("УСТАЛОСТЬ МЫШЦ"));
  printTime(0, c.active ? c.work : 0);
  oled.inverse[0] = true;

  oled.print(1, 0, F("НАПРЯЖЕНИЕ"));
  int effort = 100;             // напряжённость в % от начала удержания
  if (ready) {
    float a0 = c.lineA(c.x0);
    if (a0 > 0.01) effort = roundInt(100 * level / a0);
    oled.printInt(1, 19, constrain(effort, 0, 999));
    oled.print(1, 20, F("%"));
  }
  oled.barMark = 255;           // на этой полоске отметки нет
  oled.bar[2] = constrain((int)(level * 128 / LEVEL_FULL), 0, 127);

  if (ready)            oled.printBig(3, roundInt(c.fatigue));
  else if (c.active)    oled.printCentered(4, F("ЗАМЕР"));
  else if (c.shortTry)  oled.printCentered(4, F("ДЕРЖИТЕ ДОЛЬШЕ 10 С"));
  else {
    oled.printCentered(4, F("НАПРЯГИТЕ МЫШЦУ"));
    oled.print(6, 0, F("ПЕРВЫЙ ПОДХОД: ЭТАЛОН"));  // эталона ещё нет
  }

  if (c.active) {
    oled.print(6, 0, F("ЧАСТОТА"));
    oled.printInt(6, 11, roundInt(c.freq));
    oled.print(6, 13, F("ГЦ"));
  }

  int8_t sat = -1;
  for (int8_t i = 2; i >= 0; i--) if (saturated[i]) sat = i;
  if (sat >= 0) {               // плохой контакт - этот датчик не учитывается
    oled.print(7, 0, F("УПОР! ДАТЧИК"));
    oled.printInt(7, 13, sat + 1);
  }
  else if (!c.active) return;
  // Если усилие сильно ослабло, частота меняется не только от усталости
  else if (ready && effort < 70)                 oled.print(7, 0, F("УСИЛИЕ УПАЛО"));
  else if (ready && c.fatigue >= FATIGUE_LIMIT)  oled.print(7, 0, F("ЧАСТОТА УПАЛА: ОТДЫХ"));
  else                                           oled.print(7, 0, F("ДЕРЖИТЕ УСИЛИЕ"));
}

// ---------------------------------------------------------------- основной цикл

unsigned long lastFrame, lastRetry;
uint8_t sampleInTick;
bool printDue;

// Свободная память между глобальными данными и стеком прямо сейчас, байт
extern int __heap_start;
int freeRam() {
  int v;
  return (int)&v - (int)&__heap_start;
}

void setup() {
  Serial.begin(38400);
  pinMode(LED, OUTPUT);
  oled.begin();
  for (int i = 0; i < 3; i++) highpassA[i].prime(analogRead(PINS[i]));  // звено B получает 0 - его не трогаем
  startSampling();
}

// Один отсчёт из очереди: фильтры и накопление сумм
void processSample() {
  for (int i = 0; i < 3; i++) raw[i] = queue[qTail][i];
  qTail = (qTail + 1) & (QUEUE - 1);

  bool collect = mus.active && mus.count < WINDOW;
  float env = 0;
  for (int i = 0; i < 3; i++) {
    filtered[i] = comb(i, highpassB[i].step(highpassA[i].step(raw[i])));
    envelope[i] = lowpass[i].step(fabs(filtered[i]));
    env += envelope[i];

    if (collect && !saturated[i]) {  // общие суммы по исправным датчикам
      float d = filtered[i] - prevFilt[i];
      mus.sumX2 += filtered[i] * filtered[i];
      mus.sumD2 += d * d;
    }
    prevFilt[i] = filtered[i];
    if (raw[i] <= SAT_LOW || raw[i] >= SAT_HIGH) satCount[i]++;
  }
  level = env / 3;
  if (collect) {
    mus.sumEnv += level;
    mus.count++;
  }
  combPos = (combPos + 1) % MAINS_PERIOD;

  if (++satTotal >= 500) {
    satTotal = 0;
    for (int i = 0; i < 3; i++) {
      saturated[i] = satCount[i] > SAT_LIMIT;
      satCount[i] = 0;
    }
  }
}

void updateTick() {
  updateMuscle();
  // Горит - устала во время подхода; мигает раз в 2 с - в покое мышцы не восстановились
  bool tired = mus.active && mus.ready() && mus.fatigue >= FATIGUE_LIMIT;
  bool notRecovered = !mus.active && cond.state == ST_TIRED && (millis() & 1024);
  digitalWrite(LED, tired || notRecovered ? HIGH : LOW);
  printDue = true;
}

void printDiagnostics() {
  noInterrupts();
  uint16_t lost = qLost;
  interrupts();
  Serial.print(F("# lost:"));  Serial.print(lost);
  Serial.print(F(" queue:"));  Serial.print(qMax);
  Serial.print(F(" ram:"));    Serial.print(freeRam());
  Serial.print(F(" oled:"));   Serial.println(oled.ok ? 1 : 0);
}

void printResults() {
  Muscle &c = mus;
  Serial.print(F("# result"));
  if (!c.hasResult) Serial.print(F(" -"));
  else {
    Serial.print(F(" fatigue:")); Serial.print(c.resFatigue);
    Serial.print(F("% freq:"));   Serial.print(c.resFreq0);
    Serial.print('>');            Serial.print(c.resFreq1);
    Serial.print(F(" amp:"));     Serial.print(c.resAmp);
    Serial.print(F("% work:"));   Serial.print(c.resWork);
  }
  // Общее состояние: recovered / tired / unknown, отставание от эталона,
  // эталон, чем получено (0 нет, 1 эталон, 2 начало, 3 конец, 4 усилие, 5 упор), отдых
  Condition &s = cond;
  Serial.print(F(" state:"));
  Serial.print(s.state == ST_TIRED ? F("tired") : s.state == ST_RECOVERED ? F("recovered") : F("unknown"));
  Serial.print(F(" def:"));   Serial.print(s.deficit);
  Serial.print(F("% ref:"));  Serial.print(roundInt(s.fRef));
  Serial.print(F(" check:")); Serial.print(s.check);
  Serial.print(F(" rest:"));  Serial.println(s.restSeconds());
}

void printLine() {
  if (view >= '1' && view <= '3') {
    int i = view - '1';
    Serial.print(F("raw:"));    Serial.print(raw[i]);
    Serial.print(F("\tfilt:")); Serial.print(filtered[i]);
    Serial.print(F("\tenv:"));  Serial.println(envelope[i]);
  } else if (view == 'n' || view == 'k' || view == 'd') {  // общие для мышцы
    if (view == 'n')      { Serial.print(F("freq:"));    Serial.print(mus.freq); }
    else if (view == 'k') { Serial.print(F("fatigue:")); Serial.print(mus.fatigue); }
    else                  { Serial.print(F("drop:"));    Serial.print(mus.drop); }
    if (fixedScale) printScale();
    Serial.println();
  } else {
    for (int i = 0; i < 3; i++) {
      Serial.print(F("ch")); Serial.print(i + 1); Serial.print(':');
      if (view == 'r')      Serial.print(raw[i]);
      else if (view == 'f') Serial.print(filtered[i]);
      else                  Serial.print(envelope[i]);
      if (i < 2) Serial.print('\t');
    }
    if (view == 'e') {         // и общая напряжённость - средняя огибающая
      Serial.print(F("\tall:"));
      Serial.print(level);
    }
    if (fixedScale) printScale();
    Serial.println();
  }
}

void updateDisplay() {
  if (!adcQuiet()) return;
  if (oled.busy()) { oled.step(); return; }
  unsigned long now = millis();
  if (!oled.ok) {
    if (now - lastRetry >= 2000) { lastRetry = now; oled.connect(); }
    return;
  }
  if (now - lastFrame >= 500) {  // 2 кадра в секунду
    lastFrame = now;
    composeScreen();
    oled.startFrame();
  }
}

void loop() {
  // Сигнал важнее всего: пока в очереди есть отсчёты, занимаемся только ими
  uint8_t n = queued();
  if (n) {
    if (n > qMax) qMax = n;
    processSample();
    if (++sampleInTick >= TICK_SAMPLES) { sampleInTick = 0; updateTick(); }
    return;
  }

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's') fixedScale = !fixedScale;
    else if (c == 't') printDiagnostics();
    else if (c == 'i') printResults();
    else if (c == 'c') { cond.reset(); Serial.println(F("# reference reset")); }
    else if (c == 'r' || c == 'f' || c == 'e' || c == 'n' || c == 'k' || c == 'd' || (c >= '1' && c <= '3')) view = c;
  }

  if (printDue) { printDue = false; printLine(); }
  else updateDisplay();
}
