/*
  ZeroCounter — частотомер для Waveshare RP2040-Zero
  Версия 0.3.2 — диагностическая копия

  Диагностика:
    - измерительный алгоритм и GPS-коррекция оставлены без изменений;
    - EEPROM сохраняется по тем же условиям, что и в штатной прошивке;
    - штатный сброс счётчиков после Flash-записи сохранён;
    - USB Serial выводит данные PPS и отмечает реальные сохранения.

  В версии 0.3.2 добавлено:
    - синхронное мигание CNT и SAT от общей фазы.

  В версии 0.3.0 добавлены:
    - приём NMEA по UART0 и контроль действительности GPS;
    - захват TCXO на фронтах GPS TIMEPULSE 1PPS;
    - накопительная GPS-коррекция опоры с точностью до микроГц;
    - сохранение поправки во Flash EEPROM RP2040;
    - строки CNT/SAT и скорректированная частота опоры на OLED;
    - обнаружение GPS по UBX-MON-VER и скрытие SAT при отсутствии приёмника.

  Реализованы ВЧ-вход B, GPS-калибровка TCXO по 1PPS
  и трёхстрочная индикация OLED.
  НЧ-вход A будет добавлен отдельно.

  Измерение:
    - Вход B: аппаратный счётчик фронтов PWM после внешнего прескалера.
    - Опора: отдельный аппаратный счётчик фронтов PWM от TCXO.
    - Частота рассчитывается по накопленным delta_B и delta_REF
      с текущей GPS-скорректированной частотой TCXO.
    - После первого обнаружения сигнала одно опорное окно
      GATE_REF_COUNTS отбрасывается как подготовительное.
    - Затем фиксируются начальные показания GP7 и GP9 и начинается
      накопительное измерение. Показания обновляются на границах
      следующих опорных окон.
    - Обнуление измерительной базы происходит только после
      пропадания входных импульсов.

  Требуется Arduino-Pico core by Earle F. Philhower.
*/

#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <string.h>

#include <hardware/gpio.h>
#include <hardware/irq.h>
#include <hardware/pwm.h>
#include <hardware/sync.h>
#include <hardware/timer.h>
#include <stdio.h>

// ============================================================
// ПОЛЬЗОВАТЕЛЬСКИЕ НАСТРОЙКИ
// ============================================================

// Номинальная частота внешнего TCXO, Гц.
// Для другого опорника меняется только этот define.
// GPS уточняет фактическую частоту отдельно, с дробной частью до микроГц.
#define REF_FREQ_HZ       13000000UL

// Коэффициент внешнего прескалера на входе B.
#define PRESCALER_K       1UL

// Высота OLED SSD1306: 32 или 64 пикселя.
#define OLED_HEIGHT        32

// Ориентировочная длительность опорного окна, мс.
#define GATE_MS           100UL

// GPS: NEO-6M, UART 9600 8N1 и выход TIMEPULSE 1PPS.
#define GPS_BAUD                 9600UL
#define GPS_VALID_TIMEOUT_MS     3000UL
#define GPS_POLL_RETRY_MS        2000UL
#define GPS_POLL_INTERVAL_MS     5000UL
#define GPS_POLL_TIMEOUT_MS      12000UL
#define GPS_UBX_MAX_PAYLOAD      512U
#define GPS_SAVE_MIN_SECONDS     120UL
#define GPS_SAVE_INTERVAL_MS     3600000UL
#define GPS_SAVE_MIN_CHANGE_UHZ  100000ULL
#define GPS_SAVE_IDLE_MS         1000UL

// Масштаб рабочей частоты опоры: 1 единица = 1 микроГц.
#define REF_FREQ_SCALE           1000000ULL
#define EEPROM_SIZE              256
#define EEPROM_CORRECTION_ADDR   0

// Окно счёта в импульсах опоры: REF_FREQ_HZ * GATE_MS / 1000.
// Приведение к uint64_t обязательно: произведение может
// достигать 4e10 и не помещается в 32-битный unsigned long.
// Каст допустим, потому что макрос используется только в
// рантайме — препроцессорных проверок с ним больше нет.
// Усечение деления (если REF_FREQ_HZ не кратен 1000) на точность
// не влияет: длина окна лишь чуть отличается от задуманной,
// а в формуле участвует фактическое число импульсов опоры.
#define GATE_REF_COUNTS   ((uint64_t)REF_FREQ_HZ * GATE_MS / 1000UL)

#if (REF_FREQ_HZ < 4000000UL) || (REF_FREQ_HZ > 40000000UL)
  #error "REF_FREQ_HZ must be in range 4000000...40000000 Hz"
#endif

#if (PRESCALER_K < 1UL) || (PRESCALER_K > 256UL)
  #error "PRESCALER_K must be in range 1...256"
#endif

#if (GATE_MS < 1UL)
  #error "GATE_MS must be at least 1 ms"
#endif

#if (OLED_HEIGHT != 32) && (OLED_HEIGHT != 64)
  #error "OLED_HEIGHT must be 32 or 64"
#endif


// ============================================================
// РАСПИНОВКА RP2040-ZERO
// ============================================================

// Шина дисплея: I2C1 (GP14/GP15).
#define OLED_WIRE          Wire1
#define PIN_OLED_SDA       14
#define PIN_OLED_SCL       15
#define OLED_I2C_ADDRESS   0x3C

// Вход B: выход внешнего ВЧ-прескалера.
// GPIO7 = PWM slice 3, канал B.
#define PIN_INPUT_B        7

// Опорный вход: цифровой сигнал TCXO.
// GPIO9 = PWM slice 4, канал B.
#define PIN_REFERENCE      9

// GPS NEO-6M: TIMEPULSE 1PPS и UART0.
#define PIN_GPS_PPS        26
#define PIN_GPS_UART_TX    28
#define PIN_GPS_UART_RX    29

// Период обновления индикации и тайм-аут пропадания импульсов.
#define DISPLAY_INTERVAL_MS  100UL
#define SIGNAL_TIMEOUT_MS    100UL
#define STATUS_BLINK_INTERVAL_MS 250UL // Общая фаза CNT/SAT: переключение каждые 250 мс.

static_assert((PIN_INPUT_B & 1u) == 1u,
              "PIN_INPUT_B must be a PWM channel B pin");
static_assert((PIN_REFERENCE & 1u) == 1u,
              "PIN_REFERENCE must be a PWM channel B pin");
static_assert(PIN_INPUT_B != PIN_REFERENCE,
              "Input and reference must use different pins");

// ============================================================
// АППАРАТНЫЕ СЧЁТЧИКИ PWM
// ============================================================

// PWM-счётчики имеют разрядность 16 бит.
// Переполнения расширяются программными счётчиками до 64 бит.
static uint gInputSlice = 0;
static uint gReferenceSlice = 0;

static volatile uint64_t gInputWraps = 0;
static volatile uint64_t gReferenceWraps = 0;

// Диагностические счётчики не участвуют в измерительной арифметике.
static volatile uint32_t gDiagReferenceWrapIsrCount = 0;
static volatile uint32_t gDiagReferenceWrapRecoveredCount = 0;

static void pwmWrapISR() {
  const uint32_t status = pwm_get_irq_status_mask();

  if (status & (1u << gInputSlice)) {
    pwm_clear_irq(gInputSlice);
    ++gInputWraps;
  }

  if (status & (1u << gReferenceSlice)) {
    pwm_clear_irq(gReferenceSlice);
    ++gReferenceWraps;
    ++gDiagReferenceWrapIsrCount;
  }
}

static uint initRisingEdgeCounter(uint gpioPin) {
  const uint slice = pwm_gpio_to_slice_num(gpioPin);

  pwm_config config = pwm_get_default_config();
  pwm_config_set_wrap(&config, 0xFFFFu);
  pwm_config_set_clkdiv_int(&config, 1u);
  pwm_config_set_clkdiv_mode(&config, PWM_DIV_B_RISING);

  // Сначала настраиваем PWM, не запуская его.
  pwm_init(slice, &config, false);

  // Вход должен быть подключён именно к каналу B.
  gpio_pull_down(gpioPin);
  gpio_set_function(gpioPin, GPIO_FUNC_PWM);

  pwm_set_counter(slice, 0);
  pwm_clear_irq(slice);

  return slice;
}

static void initFrequencyCounters() {
  gInputSlice = initRisingEdgeCounter(PIN_INPUT_B);
  gReferenceSlice = initRisingEdgeCounter(PIN_REFERENCE);

  // Общий обработчик переполнений двух PWM-срезов RP2040.
  irq_set_exclusive_handler(PWM_IRQ_WRAP, pwmWrapISR);

  pwm_set_irq_enabled(gInputSlice, true);
  pwm_set_irq_enabled(gReferenceSlice, true);
  irq_set_enabled(PWM_IRQ_WRAP, true);

  pwm_set_enabled(gInputSlice, true);
  pwm_set_enabled(gReferenceSlice, true);
}

// Снимок 16-битного PWM-счётчика вместе с числом переполнений.
// Проверка pending-флага закрывает гонку на границе переполнения.
static uint64_t readExtendedCounter(uint slice,
                                    volatile uint64_t &wrapCounter) {
  const uint32_t irqState = save_and_disable_interrupts();

  uint64_t wraps = wrapCounter;
  const uint16_t before = pwm_get_counter(slice);
  const uint32_t mask = 1u << slice;
  const bool wrapPending = (pwm_get_irq_status_mask() & mask) != 0;
  const uint16_t after = pwm_get_counter(slice);

  if (wrapPending || (after < before)) {
    ++wraps;
    wrapCounter = wraps;
    if (slice == gReferenceSlice) {
      ++gDiagReferenceWrapRecoveredCount;
    }
    pwm_clear_irq(slice);
  }

  restore_interrupts(irqState);

  return (wraps << 16) | after;
}

// Захват TCXO и независимой временной метки RP2040 на фронте GPS 1PPS.
static volatile uint64_t gGpsPpsReferenceCount = 0;
static volatile uint32_t gGpsPpsMicros = 0;
static volatile uint32_t gGpsPpsSequence = 0;
static volatile uint32_t gGpsPpsWrapIsrSnapshot = 0;
static volatile uint32_t gGpsPpsWrapRecoveredSnapshot = 0;

static void gpsPpsISR() {
  gGpsPpsReferenceCount =
      readExtendedCounter(gReferenceSlice, gReferenceWraps);
  // Только диагностическая метка. В расчёт частоты не подставляется.
  gGpsPpsMicros = time_us_32();
  gGpsPpsWrapIsrSnapshot = gDiagReferenceWrapIsrCount;
  gGpsPpsWrapRecoveredSnapshot = gDiagReferenceWrapRecoveredCount;
  ++gGpsPpsSequence;
}

static void readGpsPpsSnapshot(uint32_t &sequence,
                              uint64_t &referenceCount,
                              uint32_t &ppsMicros,
                              uint32_t &wrapIsrCount,
                              uint32_t &wrapRecoveredCount) {
  const uint32_t irqState = save_and_disable_interrupts();
  sequence = gGpsPpsSequence;
  referenceCount = gGpsPpsReferenceCount;
  ppsMicros = gGpsPpsMicros;
  wrapIsrCount = gGpsPpsWrapIsrSnapshot;
  wrapRecoveredCount = gGpsPpsWrapRecoveredSnapshot;
  restore_interrupts(irqState);
}

// ============================================================
// ЦЕЛОЧИСЛЕННЫЙ РАСЧЁТ ЧАСТОТЫ
// ============================================================

// Вычисляет floor(a * b / divisor) и остаток.
// Предполагается: a < divisor. Промежуточные значения не переполняются.
static void multiplyFractionDivide(uint64_t a,
                                   uint64_t b,
                                   uint64_t divisor,
                                   uint64_t &quotient,
                                   uint64_t &remainder) {
  uint64_t q = 0;
  uint64_t r = 0;

  // Двоичное умножение с делением по ходу вычисления.
  for (int bit = 63; bit >= 0; --bit) {
    q <<= 1;

    const uint64_t twiceLimit = divisor - r;
    if (r >= twiceLimit) {
      r -= twiceLimit;
      ++q;
    } else {
      r += r;
    }

    if ((b >> bit) & 1ULL) {
      const uint64_t addLimit = divisor - a;
      if (r >= addLimit) {
        r -= addLimit;
        ++q;
      } else {
        r += a;
      }
    }
  }

  quotient = q;
  remainder = r;
}

// Округление (a * b / divisor) / scale до ближайшего целого.
// b содержит рабочую частоту опоры в микроГц; float/double не используются.
static uint64_t multiplyDivideRoundScaled(uint64_t a,
                                          uint64_t b,
                                          uint64_t divisor,
                                          uint64_t scale) {
  if (divisor == 0 || scale == 0) {
    return 0;
  }

  const uint64_t whole = a / divisor;
  const uint64_t part = a % divisor;

  uint64_t fractionalQuotient = 0;
  uint64_t fractionalRemainder = 0;
  multiplyFractionDivide(part, b, divisor,
                         fractionalQuotient,
                         fractionalRemainder);

  const uint64_t scaledResult =
      whole * b + fractionalQuotient;

  uint64_t result = scaledResult / scale;
  const uint64_t remainder = scaledResult % scale;
  const uint64_t roundThreshold = (scale >> 1) + (scale & 1ULL);

  if (remainder >= roundThreshold) {
    ++result;
  }

  return result;
}

// Оценка частоты TCXO: totalTicks * REF_FREQ_SCALE / elapsedSeconds.
static uint64_t calculateReferenceMicroHz(uint64_t totalTicks,
                                          uint32_t elapsedSeconds) {
  if (elapsedSeconds == 0) {
    return (uint64_t)REF_FREQ_HZ * REF_FREQ_SCALE;
  }

  const uint64_t whole = totalTicks / elapsedSeconds;
  const uint64_t part = totalTicks % elapsedSeconds;

  uint64_t fractionalQuotient = 0;
  uint64_t fractionalRemainder = 0;
  multiplyFractionDivide(part, REF_FREQ_SCALE, elapsedSeconds,
                         fractionalQuotient,
                         fractionalRemainder);

  uint64_t result = whole * REF_FREQ_SCALE + fractionalQuotient;
  const uint64_t threshold =
      ((uint64_t)elapsedSeconds >> 1) +
      ((uint64_t)elapsedSeconds & 1ULL);

  if (fractionalRemainder >= threshold) {
    ++result;
  }

  return result;
}

// ============================================================
// МИНИМАЛЬНЫЙ ДРАЙВЕР OLED SSD1306
// Без Adafruit_GFX и дополнительных библиотек.
// ============================================================

static uint8_t oledBuffer[128 * OLED_HEIGHT / 8];

static const uint8_t digitFont[10][5] = {
  {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 0
  {0x00, 0x42, 0x7F, 0x40, 0x00}, // 1
  {0x42, 0x61, 0x51, 0x49, 0x46}, // 2
  {0x21, 0x41, 0x45, 0x4B, 0x31}, // 3
  {0x18, 0x14, 0x12, 0x7F, 0x10}, // 4
  {0x27, 0x45, 0x45, 0x45, 0x39}, // 5
  {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 6
  {0x01, 0x71, 0x09, 0x05, 0x03}, // 7
  {0x36, 0x49, 0x49, 0x49, 0x36}, // 8
  {0x06, 0x49, 0x49, 0x29, 0x1E}  // 9
};

static const uint8_t glyphH[5] = {0x7F, 0x08, 0x08, 0x08, 0x7F};
// Z: верхняя и нижняя перекладины прямые, диагональ без скругления.
static const uint8_t glyphZ[5] = {0x61, 0x51, 0x49, 0x45, 0x43};
static const uint8_t glyphC[5] = {0x3E, 0x41, 0x41, 0x41, 0x22};
static const uint8_t glyphN[5] = {0x7F, 0x04, 0x08, 0x10, 0x7F};
static const uint8_t glyphT[5] = {0x01, 0x01, 0x7F, 0x01, 0x01};
static const uint8_t glyphS[5] = {0x26, 0x49, 0x49, 0x49, 0x32};
static const uint8_t glyphA[5] = {0x7E, 0x11, 0x11, 0x11, 0x7E};

static void oledCommandList(const uint8_t *commands, size_t count) {
  OLED_WIRE.beginTransmission(OLED_I2C_ADDRESS);
  OLED_WIRE.write(0x00);

  for (size_t i = 0; i < count; ++i) {
    OLED_WIRE.write(commands[i]);
  }

  OLED_WIRE.endTransmission();
}

static void oledBegin() {
  OLED_WIRE.setSDA(PIN_OLED_SDA);
  OLED_WIRE.setSCL(PIN_OLED_SCL);
  OLED_WIRE.begin();
  OLED_WIRE.setClock(100000);

  const uint8_t initCommands[] = {
    0xAE,       // Display OFF
    0xD5, 0x80, // Clock divide
    0xA8, OLED_HEIGHT - 1, // Multiplex: 1/32 или 1/64
    0xD3, 0x00, // Display offset
    0x40,       // Start line 0
    0x8D, 0x14, // Charge pump ON
    0x20, 0x00, // Horizontal addressing mode
    0xA1,       // Segment remap
    0xC8,       // COM scan direction
    0xDA, (OLED_HEIGHT == 32 ? 0x02 : 0x12), // COM pins
    0x81, 0x7F, // Contrast
    0xD9, 0xF1, // Pre-charge
    0xDB, 0x40, // VCOMH
    0xA4,       // Display follows RAM
    0xA6,       // Normal display
    0xAF        // Display ON
  };

  oledCommandList(initCommands, sizeof(initCommands));
}

static void oledClear() {
  memset(oledBuffer, 0, sizeof(oledBuffer));
}

static void oledPixel(int x, int y) {
  if (x < 0 || x >= 128 || y < 0 || y >= OLED_HEIGHT) {
    return;
  }

  oledBuffer[x + (y >> 3) * 128] |= (uint8_t)(1u << (y & 7));
}

static void oledFillRect(int x, int y, int width, int height) {
  for (int yy = 0; yy < height; ++yy) {
    for (int xx = 0; xx < width; ++xx) {
      oledPixel(x + xx, y + yy);
    }
  }
}

static void oledDrawDigit(uint8_t digit, int x, int y, uint8_t scale) {
  if (digit > 9) {
    return;
  }

  for (uint8_t column = 0; column < 5; ++column) {
    const uint8_t bits = digitFont[digit][column];

    for (uint8_t row = 0; row < 7; ++row) {
      if (bits & (1u << row)) {
        oledFillRect(x + column * scale,
                     y + row * scale,
                     scale,
                     scale);
      }
    }
  }
}

static const uint8_t *oledGlyph(char c) {
  if (c >= '0' && c <= '9') {
    return digitFont[(uint8_t)(c - '0')];
  }

  switch (c) {
    case 'H': return glyphH;
    case 'Z': return glyphZ;
    case 'C': return glyphC;
    case 'N': return glyphN;
    case 'T': return glyphT;
    case 'S': return glyphS;
    case 'A': return glyphA;
    default:  return nullptr;
  }
}

static void oledClearPixel(int x, int y) {
  if (x < 0 || x >= 128 || y < 0 || y >= OLED_HEIGHT) {
    return;
  }

  oledBuffer[x + (y >> 3) * 128] &=
      (uint8_t)~(1u << (y & 7));
}

static void oledDrawText(const char *text, int x, int y,
                         bool inverted = false) {
  const size_t length = strlen(text);

  if (inverted && length > 0) {
    oledFillRect(x, y, (int)(length * 6 - 1), 7);
  }

  while (*text) {
    const uint8_t *glyph = oledGlyph(*text++);

    if (glyph) {
      for (uint8_t column = 0; column < 5; ++column) {
        for (uint8_t row = 0; row < 7; ++row) {
          if (glyph[column] & (1u << row)) {
            if (inverted) {
              oledClearPixel(x + column, y + row);
            } else {
              oledPixel(x + column, y + row);
            }
          }
        }
      }
    }

    x += 6;
  }
}

static void oledFlush() {
  const uint8_t addressCommands[] = {
    0x21, 0x00, 0x7F, // Column address 0..127
    0x22, 0x00, (OLED_HEIGHT / 8) - 1 // Page address
  };

  oledCommandList(addressCommands, sizeof(addressCommands));

  // 31 байт данных + управляющий байт помещаются даже
  // в стандартный 32-байтовый буфер Wire.
  for (size_t offset = 0; offset < sizeof(oledBuffer); offset += 31) {
    const size_t remaining = sizeof(oledBuffer) - offset;
    const size_t chunk = (remaining > 31) ? 31 : remaining;

    OLED_WIRE.beginTransmission(OLED_I2C_ADDRESS);
    OLED_WIRE.write(0x40);

    for (size_t i = 0; i < chunk; ++i) {
      OLED_WIRE.write(oledBuffer[offset + i]);
    }

    OLED_WIRE.endTransmission();
  }
}

static void oledShowFrequency(uint32_t frequencyHz,
                              bool countInverted,
                              bool gpsPresent,
                              bool gpsInverted,
                              uint64_t referenceMicroHz) {
  oledClear();

#if OLED_HEIGHT == 32
  const int frequencyY = 0;
  const int statusY = 16;
  const int referenceY = 25;
#else
  const int frequencyY = 5;
  const int statusY = 34;
  const int referenceY = 48;
#endif

  // Девять цифр основной частоты всегда остаются на одном месте.
  char digits[10];

  for (int i = 8; i >= 0; --i) {
    digits[i] = (char)('0' + (frequencyHz % 10u));
    frequencyHz /= 10u;
  }
  digits[9] = '\0';

  int x = 5;

  for (uint8_t i = 0; i < 9; ++i) {
    oledDrawDigit((uint8_t)(digits[i] - '0'), x, frequencyY, 2);
    x += 12;

    if (i == 2 || i == 5) {
      x += 6;
    }
  }

  // CNT и SAT используют одну фазу мигания, но включаются независимо.
  oledDrawText("CNT", 4, statusY, countInverted);
  if (gpsPresent) {
    oledDrawText("SAT", 34, statusY, gpsInverted);
  }

  // Нижняя строка показывает скорректированную частоту опоры
  // с шестью знаками после точки. Значение берётся напрямую в микроГц.
  const uint64_t referenceHz = referenceMicroHz / REF_FREQ_SCALE;
  uint32_t referenceFraction =
      (uint32_t)(referenceMicroHz % REF_FREQ_SCALE);

  // Сохраняем цифры целой части в обратном порядке.
  char reversed[12];
  uint8_t digitCount = 0;
  uint64_t integerPart = referenceHz;

  do {
    reversed[digitCount++] = (char)('0' + (integerPart % 10ULL));
    integerPart /= 10ULL;
  } while (integerPart && digitCount < sizeof(reversed));

  // Ширина: цифры с обычными интервалами, небольшие
  // дополнительные промежутки между группами тысяч,
  // плюс место для точки размером 2x2 пикселя.
  const uint8_t groupCount = (digitCount - 1) / 3;
  const int textWidth =
      (int)(6 * (digitCount + 6) - 1 + groupCount * 2 + 2);
  int referenceX = (128 - textWidth) / 2;

  // Целая часть с разделением троек разрядов.
  for (int i = (int)digitCount - 1; i >= 0; --i) {
    if (i < (int)digitCount - 1 && ((i + 1) % 3) == 0) {
      referenceX += 2;
    }

    oledDrawDigit((uint8_t)(reversed[i] - '0'),
                  referenceX, referenceY, 1);
    referenceX += 6;
  }

  // Десятичная точка в нижней части строки.
  oledFillRect(referenceX - 1, referenceY + 5, 2, 2);
  referenceX += 2;

  // Ровно шесть цифр дробной части, включая ведущие нули.
  uint32_t fractionalDivisor = 100000UL;

  for (uint8_t i = 0; i < 6; ++i) {
    const uint8_t digit =
        (uint8_t)(referenceFraction / fractionalDivisor);

    referenceFraction %= fractionalDivisor;
    oledDrawDigit(digit, referenceX, referenceY, 1);
    referenceX += 6;
    fractionalDivisor /= 10UL;
  }
  oledFlush();
}

// ============================================================
// СОСТОЯНИЕ ИЗМЕРЕНИЯ И GPS
// ============================================================

static uint64_t previousInputCount = 0;
static uint64_t previousReferenceCount = 0;

static uint64_t measurementStartInput = 0;
static uint64_t measurementStartReference = 0;
static uint64_t lastUpdateReference = 0;

static uint32_t lastPulseMs = 0;
static uint32_t lastDisplayMs = 0;

static bool measurementPending = false;
static uint64_t measurementPendingReference = 0;

static bool measuring = false;
static bool blinkPhaseOn = true;
static bool blinkPhaseActive = false;
static uint32_t lastBlinkMs = 0;

static uint32_t displayedFrequencyHz = 0;

// Рабочая частота хранится в микроГц. REF_FREQ_HZ остаётся
// единственным номинальным значением, задаваемым пользователем.
static uint64_t gWorkingReferenceMicroHz =
    (uint64_t)REF_FREQ_HZ * REF_FREQ_SCALE;
static int64_t gSavedCorrectionMicroHz = 0;
static bool gHasSavedCorrectionThisBoot = false;
static uint32_t gLastSaveMs = 0;

// Состояние GPS-приёмника и NMEA.
static char gpsLine[128];
static size_t gpsLineLength = 0;
static bool gpsGgaSeen = false;
static bool gpsRmcSeen = false;
static bool gpsGgaValid = false;
static bool gpsRmcValid = false;
static uint32_t gpsGgaLastMs = 0;
static uint32_t gpsRmcLastMs = 0;
static bool gpsDataValid = false;

static bool gpsReceiverPresent = false;
static uint32_t gpsLastResponseMs = 0;
static uint32_t gpsLastPollMs = 0;

// Запрос UBX-MON-VER (проверка присутствия без ожидания спутников).
static const uint8_t gpsVersionPollPacket[8] = {
  0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34
};
static uint8_t gpsPollTxIndex = 0;
static bool gpsPollTxActive = false;

// Общий потоковый разбор NMEA и UBX без выделения большого буфера.
enum GpsParserState : uint8_t {
  GPS_PARSER_IDLE,
  GPS_PARSER_NMEA,
  GPS_PARSER_UBX_SYNC2,
  GPS_PARSER_UBX_HEADER,
  GPS_PARSER_UBX_PAYLOAD,
  GPS_PARSER_UBX_CKA,
  GPS_PARSER_UBX_CKB
};

static GpsParserState gpsParserState = GPS_PARSER_IDLE;
static uint8_t gpsUbxHeaderIndex = 0;
static uint8_t gpsUbxClass = 0;
static uint8_t gpsUbxId = 0;
static uint16_t gpsUbxPayloadLength = 0;
static uint16_t gpsUbxPayloadRemaining = 0;
static uint8_t gpsUbxChecksumA = 0;
static uint8_t gpsUbxChecksumB = 0;
static uint8_t gpsUbxReceivedChecksumA = 0;

// Накопительная GPS-калибровка TCXO между фронтами 1PPS.
static uint32_t gpsProcessedPpsSequence = 0;
static bool gpsCalibrationActive = false;
static uint64_t gpsCalibrationStartReference = 0;
static uint64_t gpsCalibrationLastReference = 0;
static uint32_t gpsCalibrationStartSequence = 0;
static uint32_t gpsCalibrationSeconds = 0;

// Диагностические данные. Они только читают снимки счётчиков и не
// участвуют в расчёте gWorkingReferenceMicroHz.
static bool gDiagPpsBaselineReady = false;
static uint32_t gDiagLastPpsSequence = 0;
static uint64_t gDiagLastPpsReference = 0;
static uint32_t gDiagLastPpsMicros = 0;
static uint32_t gDiagLastWrapIsrCount = 0;
static uint32_t gDiagLastWrapRecoveredCount = 0;
static uint32_t gDiagLastWrapTotal = 0;
static uint32_t gDiagLastLoopMs = 0;
static uint32_t gDiagMaxLoopGapMs = 0;

static void diagWriteLine(const char *line) {
  const size_t length = strlen(line);
  if (length == 0) return;

  // Если USB-передатчик не готов, строка пропускается.
  // Никакого ожидания, flush или вывода из прерывания.
  if (Serial.availableForWrite() >= (int)length) {
    Serial.write((const uint8_t *)line, length);
  }
}

static void diagLogReset(const char *reason,
                         uint32_t now,
                         uint32_t sequence,
                         uint32_t sequenceGap,
                         uint32_t intervalTicks) {
  char line[96];
  const int length = snprintf(
      line, sizeof(line), "R,%lu,%s,%lu,%lu,%lu\n",
      (unsigned long)now,
      reason,
      (unsigned long)sequence,
      (unsigned long)sequenceGap,
      (unsigned long)intervalTicks);

  if (length > 0 && length < (int)sizeof(line)) {
    diagWriteLine(line);
  }
}

static void diagLogValidity(uint32_t now) {
  char line[96];
  const int length = snprintf(
      line, sizeof(line), "V,%lu,%u,%u,%u,%u,%lu,%lu\n",
      (unsigned long)now,
      gpsDataValid ? 1u : 0u,
      gpsReceiverPresent ? 1u : 0u,
      gpsGgaValid ? 1u : 0u,
      gpsRmcValid ? 1u : 0u,
      (unsigned long)(now - gpsGgaLastMs),
      (unsigned long)(now - gpsRmcLastMs));

  if (length > 0 && length < (int)sizeof(line)) {
    diagWriteLine(line);
  }
}

static void diagLogFlashSave(uint32_t now,
                               uint32_t calibrationSeconds,
                               int64_t correction) {
  const uint64_t absCorrection =
      (correction >= 0) ? (uint64_t)correction : (uint64_t)(-correction);
  char line[80];
  const int length = snprintf(
      line, sizeof(line), "F,%lu,%lu,%c%lu.%06lu\n",
      (unsigned long)now,
      (unsigned long)calibrationSeconds,
      (correction >= 0) ? '+' : '-',
      (unsigned long)(absCorrection / REF_FREQ_SCALE),
      (unsigned long)(absCorrection % REF_FREQ_SCALE));

  if (length > 0 && length < (int)sizeof(line)) {
    diagWriteLine(line);
  }
}

static void diagTrackLoop(uint32_t now) {
  if (gDiagLastLoopMs != 0) {
    const uint32_t gap = now - gDiagLastLoopMs;
    if (gap > gDiagMaxLoopGapMs) {
      gDiagMaxLoopGapMs = gap;
    }
  }
  gDiagLastLoopMs = now;
}

static void diagLogPpsSnapshot(uint32_t sequence,
                                  uint64_t referenceCount,
                                  uint32_t ppsMicros,
                                  uint32_t wrapIsrCount,
                                  uint32_t wrapRecoveredCount) {
  if (gDiagPpsBaselineReady && sequence == gDiagLastPpsSequence) {
    return;
  }

  if (!gDiagPpsBaselineReady) {
    gDiagPpsBaselineReady = true;
    gDiagLastPpsSequence = sequence;
    gDiagLastPpsReference = referenceCount;
    gDiagLastPpsMicros = ppsMicros;
    gDiagLastWrapIsrCount = wrapIsrCount;
    gDiagLastWrapRecoveredCount = wrapRecoveredCount;
    gDiagLastWrapTotal = (uint32_t)(referenceCount >> 16);

    char line[32];
    const int length = snprintf(
        line, sizeof(line), "B,%lu\n", (unsigned long)sequence);
    if (length > 0 && length < (int)sizeof(line)) {
      diagWriteLine(line);
    }
    return;
  }

  const uint32_t sequenceGap = sequence - gDiagLastPpsSequence;
  const uint32_t deltaMicros = ppsMicros - gDiagLastPpsMicros;
  const uint64_t deltaTicks = referenceCount - gDiagLastPpsReference;
  const uint64_t expectedTicks =
      (uint64_t)REF_FREQ_HZ * deltaMicros / 1000000ULL;
  const int64_t error64 =
      (int64_t)deltaTicks - (int64_t)expectedTicks;

  int32_t errorTicks;
  if (error64 > 2147483647LL) {
    errorTicks = 2147483647L;
  } else if (error64 < (-2147483647LL - 1LL)) {
    errorTicks = (-2147483647L - 1L);
  } else {
    errorTicks = (int32_t)error64;
  }

  const uint32_t deltaTicks32 =
      (deltaTicks > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)deltaTicks;
  const uint32_t wrapTotal = (uint32_t)(referenceCount >> 16);
  const uint32_t wrapDelta = wrapTotal - gDiagLastWrapTotal;
  const uint32_t wrapIsrDelta = wrapIsrCount - gDiagLastWrapIsrCount;
  const uint32_t wrapRecoveredDelta =
      wrapRecoveredCount - gDiagLastWrapRecoveredCount;

  // Одна короткая строка на PPS — помещается в небольшой USB CDC буфер.
  // P,seq,gap,dt_us,delta_ticks,error_ticks,cal_s,gps_valid,
  //   wrap_delta,wrap_isr,wrap_recovered,max_loop_ms
  char line[96];
  const int length = snprintf(
      line, sizeof(line), "P,%lu,%lu,%lu,%lu,%ld,%lu,%u,%lu,%lu,%lu,%lu\n",
      (unsigned long)sequence,
      (unsigned long)sequenceGap,
      (unsigned long)deltaMicros,
      (unsigned long)deltaTicks32,
      (long)errorTicks,
      (unsigned long)gpsCalibrationSeconds,
      gpsDataValid ? 1u : 0u,
      (unsigned long)wrapDelta,
      (unsigned long)wrapIsrDelta,
      (unsigned long)wrapRecoveredDelta,
      (unsigned long)gDiagMaxLoopGapMs);

  if (length > 0 && length < (int)sizeof(line)) {
    diagWriteLine(line);
  }

  gDiagLastPpsSequence = sequence;
  gDiagLastPpsReference = referenceCount;
  gDiagLastPpsMicros = ppsMicros;
  gDiagLastWrapIsrCount = wrapIsrCount;
  gDiagLastWrapRecoveredCount = wrapRecoveredCount;
  gDiagLastWrapTotal = wrapTotal;
  gDiagMaxLoopGapMs = 0;
}
// ------------------------------------------------------------
// EEPROM: сохраняется поправка относительно REF_FREQ_HZ.
// Поэтому при изменении номинала достаточно изменить один define.
// ------------------------------------------------------------

static int64_t getReferenceCorrectionMicroHz(uint64_t referenceMicroHz) {
  const uint64_t nominalMicroHz =
      (uint64_t)REF_FREQ_HZ * REF_FREQ_SCALE;

  if (referenceMicroHz >= nominalMicroHz) {
    return (int64_t)(referenceMicroHz - nominalMicroHz);
  }

  return -(int64_t)(nominalMicroHz - referenceMicroHz);
}

static uint64_t absoluteDifferenceInt64(int64_t a, int64_t b) {
  return (a >= b) ? (uint64_t)(a - b) : (uint64_t)(b - a);
}

static void applySavedReferenceCorrection() {
  const uint64_t nominalMicroHz =
      (uint64_t)REF_FREQ_HZ * REF_FREQ_SCALE;

  const int64_t correctionLimit =
      (int64_t)(nominalMicroHz / 20ULL); // Допуск сохранённой поправки ±5%.

  int64_t correction = 0;
  EEPROM.get(EEPROM_CORRECTION_ADDR, correction);

  // Проверка диапазона также отбрасывает незаписанную/стёртую EEPROM.
  if (correction == -1 ||
      correction < -correctionLimit || correction > correctionLimit) {
    correction = 0;
  }

  gSavedCorrectionMicroHz = correction;

  if (correction >= 0) {
    gWorkingReferenceMicroHz =
        nominalMicroHz + (uint64_t)correction;
  } else {
    gWorkingReferenceMicroHz =
        nominalMicroHz - (uint64_t)(-correction);
  }
}

static void resetCountersAfterFlashWrite() {
  // На время записи Flash останавливаем счётчики и их IRQ:
  // после перезапуска начинаем новые чистые измерительные базы.
  gpio_set_irq_enabled(PIN_GPS_PPS, GPIO_IRQ_EDGE_RISE, false);

  pwm_set_enabled(gInputSlice, false);
  pwm_set_enabled(gReferenceSlice, false);
  pwm_set_irq_enabled(gInputSlice, false);
  pwm_set_irq_enabled(gReferenceSlice, false);
  irq_set_enabled(PWM_IRQ_WRAP, false);

  gInputWraps = 0;
  gReferenceWraps = 0;

  pwm_set_counter(gInputSlice, 0);
  pwm_set_counter(gReferenceSlice, 0);
  pwm_clear_irq(gInputSlice);
  pwm_clear_irq(gReferenceSlice);

  pwm_set_irq_enabled(gInputSlice, true);
  pwm_set_irq_enabled(gReferenceSlice, true);
  irq_set_enabled(PWM_IRQ_WRAP, true);
  pwm_set_enabled(gInputSlice, true);
  pwm_set_enabled(gReferenceSlice, true);

  gpio_acknowledge_irq(PIN_GPS_PPS, GPIO_IRQ_EDGE_RISE);
  gpio_set_irq_enabled(PIN_GPS_PPS, GPIO_IRQ_EDGE_RISE, true);

  previousInputCount =
      readExtendedCounter(gInputSlice, gInputWraps);
  previousReferenceCount =
      readExtendedCounter(gReferenceSlice, gReferenceWraps);

  measurementPending = false;
  measuring = false;
  displayedFrequencyHz = 0;

  lastPulseMs = millis();
  lastDisplayMs = lastPulseMs;

  // PPS-интервал, в который попала запись Flash, не используем.
  uint32_t sequence;
  uint64_t referenceCount;
  uint32_t ppsMicros;
  uint32_t wrapIsrCount;
  uint32_t wrapRecoveredCount;
  readGpsPpsSnapshot(sequence, referenceCount, ppsMicros,
                     wrapIsrCount, wrapRecoveredCount);
  gpsProcessedPpsSequence = sequence;

  // Аппаратные счётчики только что сброшены штатной процедурой.
  // Обновляем диагностическую базу, чтобы не вычитать новое значение
  // из снимка, сделанного до намеренного обнуления.
  gDiagPpsBaselineReady = true;
  gDiagLastPpsSequence = sequence;
  gDiagLastPpsReference = referenceCount;
  gDiagLastPpsMicros = ppsMicros;
  gDiagLastWrapIsrCount = wrapIsrCount;
  gDiagLastWrapRecoveredCount = wrapRecoveredCount;
  gDiagLastWrapTotal = (uint32_t)(referenceCount >> 16);
  gpsCalibrationActive = false;
  gpsCalibrationSeconds = 0;
}

static void gpsTrySaveCorrection(uint32_t now) {
  if (!gpsDataValid ||
      gpsCalibrationSeconds < GPS_SAVE_MIN_SECONDS) {
    return;
  }

  // EEPROM RP2040 — эмуляция во Flash. Не выполнять запись
  // во время измерения и пока на GP7 недавно были импульсы.
  if (measuring || measurementPending ||
      (uint32_t)(now - lastPulseMs) < GPS_SAVE_IDLE_MS) {
    return;
  }

  if (gHasSavedCorrectionThisBoot &&
      (uint32_t)(now - gLastSaveMs) < GPS_SAVE_INTERVAL_MS) {
    return;
  }

  const int64_t correction =
      getReferenceCorrectionMicroHz(gWorkingReferenceMicroHz);

  if (absoluteDifferenceInt64(correction,
                              gSavedCorrectionMicroHz) <
      GPS_SAVE_MIN_CHANGE_UHZ) {
    return;
  }

  const uint32_t calibrationSecondsBeforeSave = gpsCalibrationSeconds;

  EEPROM.put(EEPROM_CORRECTION_ADDR, correction);
  EEPROM.commit();

  gSavedCorrectionMicroHz = correction;
  gHasSavedCorrectionThisBoot = true;
  gLastSaveMs = now;

  resetCountersAfterFlashWrite();

  // Отметка о фактической записи выводится после штатной процедуры сброса.
  diagLogFlashSave(now, calibrationSecondsBeforeSave, correction);
}

// ------------------------------------------------------------
// NMEA: контрольная сумма, время UTC, дата, GGA и RMC.
// ------------------------------------------------------------

static void gpsMarkReceiverResponse(uint32_t now) {
  gpsReceiverPresent = true;
  gpsLastResponseMs = now;
}

static int gpsHexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

static bool gpsValidUtcTime(const char *value) {
  if (!value || strlen(value) < 6) return false;

  for (uint8_t i = 0; i < 6; ++i) {
    if (value[i] < '0' || value[i] > '9') return false;
  }

  const uint8_t hours =
      (uint8_t)((value[0] - '0') * 10 + value[1] - '0');
  const uint8_t minutes =
      (uint8_t)((value[2] - '0') * 10 + value[3] - '0');
  const uint8_t seconds =
      (uint8_t)((value[4] - '0') * 10 + value[5] - '0');

  return hours < 24 && minutes < 60 && seconds <= 60;
}

static bool gpsValidDate(const char *value) {
  if (!value || strlen(value) < 6) return false;

  for (uint8_t i = 0; i < 6; ++i) {
    if (value[i] < '0' || value[i] > '9') return false;
  }

  const uint8_t day =
      (uint8_t)((value[0] - '0') * 10 + value[1] - '0');
  const uint8_t month =
      (uint8_t)((value[2] - '0') * 10 + value[3] - '0');

  return day >= 1 && day <= 31 && month >= 1 && month <= 12;
}

static bool gpsPositiveInteger(const char *value) {
  if (!value || !*value) return false;

  uint32_t number = 0;
  while (*value) {
    if (*value < '0' || *value > '9') return false;
    number = number * 10UL + (uint32_t)(*value - '0');
    ++value;
  }

  return number > 0;
}

static void gpsParseSentence(char *sentence, uint32_t now) {
  if (!sentence || sentence[0] != '$') return;

  char *star = strchr(sentence, '*');
  if (!star || !star[1] || !star[2]) return;

  const int high = gpsHexValue(star[1]);
  const int low = gpsHexValue(star[2]);
  if (high < 0 || low < 0) return;

  uint8_t checksum = 0;
  for (char *p = sentence + 1; p < star; ++p) {
    checksum ^= (uint8_t)*p;
  }

  if (checksum != (uint8_t)((high << 4) | low)) return;

  gpsMarkReceiverResponse(now);
  *star = '\0';

  char *fields[20];
  uint8_t fieldCount = 0;
  fields[fieldCount++] = sentence;

  for (char *p = sentence; *p && fieldCount < 20; ++p) {
    if (*p == ',') {
      *p = '\0';
      fields[fieldCount++] = p + 1;
    }
  }

  if (strlen(fields[0]) < 6) return;

  // GP/GN и другие двухсимвольные talker ID поддерживаются одинаково.
  const char *type = fields[0] + 3;

  if (strcmp(type, "GGA") == 0 && fieldCount > 6) {
    gpsGgaSeen = true;
    gpsGgaLastMs = now;
    gpsGgaValid =
        gpsValidUtcTime(fields[1]) &&
        gpsPositiveInteger(fields[6]);
  } else if (strcmp(type, "RMC") == 0 && fieldCount > 9) {
    gpsRmcSeen = true;
    gpsRmcLastMs = now;
    gpsRmcValid =
        gpsValidUtcTime(fields[1]) &&
        strcmp(fields[2], "A") == 0 &&
        gpsValidDate(fields[9]);
  }
}

static void gpsUbxAddChecksum(uint8_t value) {
  gpsUbxChecksumA = (uint8_t)(gpsUbxChecksumA + value);
  gpsUbxChecksumB = (uint8_t)(gpsUbxChecksumB + gpsUbxChecksumA);
}

static void gpsStartNmeaSentence() {
  gpsLineLength = 0;
  gpsLine[gpsLineLength++] = '$';
  gpsParserState = GPS_PARSER_NMEA;
}

static void gpsProcessSerialByte(uint8_t value, uint32_t now) {
  switch (gpsParserState) {
    case GPS_PARSER_IDLE:
      if (value == '$') {
        gpsStartNmeaSentence();
      } else if (value == 0xB5) {
        gpsParserState = GPS_PARSER_UBX_SYNC2;
        gpsLineLength = 0;
      }
      break;

    case GPS_PARSER_NMEA:
      if (value == 0xB5) {
        // UBX-пакет может идти между NMEA-строками.
        gpsLineLength = 0;
        gpsParserState = GPS_PARSER_UBX_SYNC2;
      } else if (value == '$') {
        gpsStartNmeaSentence();
      } else if (value == '\n') {
        if (gpsLineLength > 0) {
          gpsLine[gpsLineLength] = '\0';
          gpsParseSentence(gpsLine, now);
        }
        gpsLineLength = 0;
        gpsParserState = GPS_PARSER_IDLE;
      } else if (value != '\r') {
        if (gpsLineLength < sizeof(gpsLine) - 1) {
          gpsLine[gpsLineLength++] = (char)value;
        } else {
          gpsLineLength = 0;
          gpsParserState = GPS_PARSER_IDLE;
        }
      }
      break;

    case GPS_PARSER_UBX_SYNC2:
      if (value == 0x62) {
        gpsUbxHeaderIndex = 0;
        gpsUbxClass = 0;
        gpsUbxId = 0;
        gpsUbxPayloadLength = 0;
        gpsUbxChecksumA = 0;
        gpsUbxChecksumB = 0;
        gpsParserState = GPS_PARSER_UBX_HEADER;
      } else if (value == 0xB5) {
        // Повторный первый байт синхропоследовательности.
        gpsParserState = GPS_PARSER_UBX_SYNC2;
      } else if (value == '$') {
        gpsStartNmeaSentence();
      } else {
        gpsParserState = GPS_PARSER_IDLE;
      }
      break;

    case GPS_PARSER_UBX_HEADER:
      gpsUbxAddChecksum(value);

      if (gpsUbxHeaderIndex == 0) {
        gpsUbxClass = value;
      } else if (gpsUbxHeaderIndex == 1) {
        gpsUbxId = value;
      } else if (gpsUbxHeaderIndex == 2) {
        gpsUbxPayloadLength = value;
      } else {
        gpsUbxPayloadLength |= (uint16_t)value << 8;
      }

      ++gpsUbxHeaderIndex;

      if (gpsUbxHeaderIndex >= 4) {
        if (gpsUbxPayloadLength > GPS_UBX_MAX_PAYLOAD) {
          gpsParserState = GPS_PARSER_IDLE;
        } else if (gpsUbxPayloadLength == 0) {
          gpsParserState = GPS_PARSER_UBX_CKA;
        } else {
          gpsUbxPayloadRemaining = gpsUbxPayloadLength;
          gpsParserState = GPS_PARSER_UBX_PAYLOAD;
        }
      }
      break;

    case GPS_PARSER_UBX_PAYLOAD:
      gpsUbxAddChecksum(value);
      if (--gpsUbxPayloadRemaining == 0) {
        gpsParserState = GPS_PARSER_UBX_CKA;
      }
      break;

    case GPS_PARSER_UBX_CKA:
      gpsUbxReceivedChecksumA = value;
      gpsParserState = GPS_PARSER_UBX_CKB;
      break;

    case GPS_PARSER_UBX_CKB:
      if (gpsUbxReceivedChecksumA == gpsUbxChecksumA &&
          value == gpsUbxChecksumB &&
          gpsUbxClass == 0x0A &&
          gpsUbxId == 0x04 &&
          gpsUbxPayloadLength >= 40 &&
          ((gpsUbxPayloadLength - 40) % 30) == 0) {
        // MON-VER: базовый блок 40 или 70 байт, расширения по 30 байт.
        gpsMarkReceiverResponse(now);
      }

      gpsParserState = GPS_PARSER_IDLE;
      break;
  }
}

static void gpsReadSerial(uint32_t now) {
  while (Serial1.available() > 0) {
    const int value = Serial1.read();
    if (value >= 0) {
      gpsProcessSerialByte((uint8_t)value, now);
    }
  }
}

static void gpsUpdateReceiverPresence(uint32_t now) {
  if (gpsReceiverPresent &&
      (uint32_t)(now - gpsLastResponseMs) > GPS_POLL_TIMEOUT_MS) {
    diagLogReset("GPS_RX_TIMEOUT", now, gpsProcessedPpsSequence, 0, 0);
    gpsReceiverPresent = false;
    gpsDataValid = false;
    gpsGgaSeen = false;
    gpsRmcSeen = false;
    gpsGgaValid = false;
    gpsRmcValid = false;
    gpsCalibrationActive = false;
    gpsCalibrationSeconds = 0;
  }
}

static void gpsSendVersionPoll(uint32_t now) {
  if (!gpsPollTxActive) {
    const uint32_t pollInterval =
        gpsReceiverPresent ? GPS_POLL_INTERVAL_MS : GPS_POLL_RETRY_MS;

    if ((uint32_t)(now - gpsLastPollMs) < pollInterval) {
      return;
    }

    gpsPollTxIndex = 0;
    gpsPollTxActive = true;
  }

  // Serial1.availableForWrite() на Arduino-Pico сообщает, готов ли
  // аппаратный UART принять ещё один байт. Не ждём освобождения FIFO.
  while (gpsPollTxActive &&
         gpsPollTxIndex < sizeof(gpsVersionPollPacket) &&
         Serial1.availableForWrite() > 0) {
    Serial1.write(gpsVersionPollPacket[gpsPollTxIndex]);
    ++gpsPollTxIndex;
  }

  if (gpsPollTxIndex >= sizeof(gpsVersionPollPacket)) {
    gpsPollTxActive = false;
    gpsLastPollMs = now;
  }
}

static void gpsUpdateValidity(uint32_t now) {
  const bool wasValid = gpsDataValid;

  gpsDataValid =
      gpsReceiverPresent &&
      gpsGgaSeen && gpsRmcSeen &&
      gpsGgaValid && gpsRmcValid &&
      (uint32_t)(now - gpsGgaLastMs) <= GPS_VALID_TIMEOUT_MS &&
      (uint32_t)(now - gpsRmcLastMs) <= GPS_VALID_TIMEOUT_MS;

  if (gpsDataValid != wasValid) {
    diagLogValidity(now);
  }

  if (!gpsDataValid) {
    if (gpsCalibrationActive) {
      diagLogReset("NMEA_INVALID", now, gpsProcessedPpsSequence, 0, 0);
    }
    gpsCalibrationActive = false;
    gpsCalibrationSeconds = 0;
  }
}

// Обрабатываем каждый принятый фронт 1PPS.
// Первый фронт — только начальная метка; оценка появляется
// после первого полного секундного интервала и уточняется далее.
static void gpsProcessPps(uint32_t now) {
  uint32_t sequence;
  uint64_t referenceCount;
  uint32_t ppsMicros;
  uint32_t wrapIsrCount;
  uint32_t wrapRecoveredCount;
  readGpsPpsSnapshot(sequence, referenceCount, ppsMicros,
                     wrapIsrCount, wrapRecoveredCount);

  if (sequence == gpsProcessedPpsSequence) return;

  const uint32_t sequenceGap =
      sequence - gpsProcessedPpsSequence;
  gpsProcessedPpsSequence = sequence;

  if (!gpsDataValid) {
    if (gpsCalibrationActive) {
      diagLogReset("GPS_INVALID", now, sequence, sequenceGap, 0);
    }
    gpsCalibrationActive = false;
    gpsCalibrationSeconds = 0;
    diagLogPpsSnapshot(sequence, referenceCount, ppsMicros,
                       wrapIsrCount, wrapRecoveredCount);
    return;
  }

  if (!gpsCalibrationActive || sequenceGap != 1) {
    if (gpsCalibrationActive && sequenceGap != 1) {
      diagLogReset("PPS_SEQUENCE_GAP", now, sequence, sequenceGap, 0);
    } else {
      diagLogReset("BASELINE", now, sequence, sequenceGap, 0);
    }
    gpsCalibrationActive = true;
    gpsCalibrationStartReference = referenceCount;
    gpsCalibrationLastReference = referenceCount;
    gpsCalibrationStartSequence = sequence;
    gpsCalibrationSeconds = 0;
    diagLogPpsSnapshot(sequence, referenceCount, ppsMicros,
                       wrapIsrCount, wrapRecoveredCount);
    return;
  }

  const uint64_t intervalTicks =
      referenceCount - gpsCalibrationLastReference;

  const uint64_t nominalTicks = (uint64_t)REF_FREQ_HZ;
  const uint64_t minimumTicks = nominalTicks - nominalTicks / 20ULL;
  const uint64_t maximumTicks = nominalTicks + nominalTicks / 20ULL;

  // Защита от ложного фронта/потери импульса. При нарушении
  // интервала начинаем новую базу, не включая плохой интервал.
  if (intervalTicks < minimumTicks ||
      intervalTicks > maximumTicks) {
    diagLogReset("INTERVAL_RANGE", now, sequence, sequenceGap,
                 (intervalTicks > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL :
                                                   (uint32_t)intervalTicks);
    gpsCalibrationStartReference = referenceCount;
    gpsCalibrationLastReference = referenceCount;
    gpsCalibrationStartSequence = sequence;
    gpsCalibrationSeconds = 0;
    diagLogPpsSnapshot(sequence, referenceCount, ppsMicros,
                       wrapIsrCount, wrapRecoveredCount);
    return;
  }

  gpsCalibrationLastReference = referenceCount;

  const uint32_t elapsedSeconds =
      sequence - gpsCalibrationStartSequence;
  const uint64_t totalTicks =
      referenceCount - gpsCalibrationStartReference;

  if (elapsedSeconds > 0) {
    gWorkingReferenceMicroHz =
        calculateReferenceMicroHz(totalTicks, elapsedSeconds);
    gpsCalibrationSeconds = elapsedSeconds;
  }

  diagLogPpsSnapshot(sequence, referenceCount, ppsMicros,
                     wrapIsrCount, wrapRecoveredCount);
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  // USB CDC: никаких ожиданий подключения компьютера.
  Serial.begin(115200);
  diagWriteLine("# ZeroCounter DIAG: EEPROM read-only; non-blocking PPS log\n");

  // Считываем последнюю сохранённую поправку только для того,
  // чтобы стартовое состояние совпадало со штатной прошивкой.
  EEPROM.begin(EEPROM_SIZE);
  applySavedReferenceCorrection();

  oledBegin();
  initFrequencyCounters();

  // GPS UART0: GP28 TX -> GPS RX, GPS TX -> GP29 RX.
  // Доступны приём NMEA и передача команд настройки GPS.
  Serial1.setTX(PIN_GPS_UART_TX);
  Serial1.setRX(PIN_GPS_UART_RX);
  Serial1.setFIFOSize(128);
  Serial1.begin(GPS_BAUD);
  gpsLastPollMs = millis() - GPS_POLL_RETRY_MS;

  pinMode(PIN_GPS_PPS, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_GPS_PPS),
                  gpsPpsISR, RISING);

  previousInputCount =
      readExtendedCounter(gInputSlice, gInputWraps);
  previousReferenceCount =
      readExtendedCounter(gReferenceSlice, gReferenceWraps);

  const uint32_t now = millis();
  lastPulseMs = now;
  lastDisplayMs = now;
  lastBlinkMs = now;

  uint64_t initialPpsReferenceCount;
  uint32_t initialPpsMicros;
  uint32_t initialWrapIsrCount;
  uint32_t initialWrapRecoveredCount;
  readGpsPpsSnapshot(gpsProcessedPpsSequence,
                     initialPpsReferenceCount,
                     initialPpsMicros,
                     initialWrapIsrCount,
                     initialWrapRecoveredCount);

  gDiagLastLoopMs = now;

  oledShowFrequency(0, false, false, false, gWorkingReferenceMicroHz);
}

// ============================================================
// LOOP
// ============================================================

void loop() {
  const uint32_t now = millis();
  diagTrackLoop(now);

  // NMEA и UBX разбираются потоково, без ожидания и динамической памяти.
  gpsReadSerial(now);
  gpsUpdateReceiverPresence(now);
  gpsUpdateValidity(now);
  gpsSendVersionPoll(now);

  // Аппаратные PWM-счётчики продолжают считать независимо от loop().
  const uint64_t inputNow =
      readExtendedCounter(gInputSlice, gInputWraps);

  const uint64_t referenceNow =
      readExtendedCounter(gReferenceSlice, gReferenceWraps);

  // Обнаружили новые импульсы на входе B.
  if (inputNow != previousInputCount) {
    lastPulseMs = now;

    // Первое обнаружение сигнала запускает подготовительное окно.
    if (!measuring && !measurementPending) {
      measurementPending = true;
      measurementPendingReference = referenceNow;
      displayedFrequencyHz = 0;
    }
  }

  previousInputCount = inputNow;
  previousReferenceCount = referenceNow;

  // Сигнал пропал — отменяем подготовку или завершаем измерение.
  if ((measuring || measurementPending) &&
      (uint32_t)(now - lastPulseMs) >= SIGNAL_TIMEOUT_MS) {
    measuring = false;
    measurementPending = false;
    displayedFrequencyHz = 0;
  }

  // Общая фаза мигания CNT и SAT переключается каждые 250 мс.
  // Каждый индикатор использует её только при своём активном условии.
  const bool blinkNeeded =
      measuring || measurementPending || gpsDataValid;

  if (blinkNeeded) {
    if (!blinkPhaseActive) {
      blinkPhaseActive = true;
      blinkPhaseOn = true;
      lastBlinkMs = now;
    }

    while ((uint32_t)(now - lastBlinkMs) >= STATUS_BLINK_INTERVAL_MS) {
      lastBlinkMs += STATUS_BLINK_INTERVAL_MS;
      blinkPhaseOn = !blinkPhaseOn;
    }
  } else {
    blinkPhaseActive = false;
    blinkPhaseOn = true;
    lastBlinkMs = now;
  }

  // GPS-калибровка использует PPS-снимок; диагностика журналирует
  // именно тот же снимок, не считывая и не меняя расчётное значение.
  gpsProcessPps(now);

  // Первое окно после обнаружения сигнала полностью отбрасываем.
  if (measurementPending &&
      referenceNow - measurementPendingReference >= GATE_REF_COUNTS) {
    measurementStartInput = inputNow;
    measurementStartReference = referenceNow;
    lastUpdateReference = referenceNow;
    measurementPending = false;
    measuring = true;
  }

  // Накопительное измерение с текущей GPS-коррекцией опоры.
  if (measuring) {
    if (referenceNow - lastUpdateReference >= GATE_REF_COUNTS) {
      const uint64_t deltaInput =
          inputNow - measurementStartInput;

      const uint64_t deltaReference =
          referenceNow - measurementStartReference;

      if (deltaInput > 0 && deltaReference > 0) {
        const uint64_t correctedInput =
            deltaInput * (uint64_t)PRESCALER_K;

        uint64_t resultHz =
            multiplyDivideRoundScaled(correctedInput,
                                      gWorkingReferenceMicroHz,
                                      deltaReference,
                                      REF_FREQ_SCALE);

        if (resultHz > 999999999ULL) {
          resultHz = 999999999ULL;
        }

        displayedFrequencyHz = (uint32_t)resultHz;
      } else {
        displayedFrequencyHz = 0;
      }

      lastUpdateReference = referenceNow;
    }
  }

  // Сохраняем поправку только после 120 секунд непрерывной GPS-калибровки,
  // при отсутствии сигнала на входе B; запись не чаще одного раза в час.
  gpsTrySaveCorrection(now);

  if ((uint32_t)(now - lastDisplayMs) >= DISPLAY_INTERVAL_MS) {
    lastDisplayMs += DISPLAY_INTERVAL_MS;

    oledShowFrequency(displayedFrequencyHz,
                      (measuring || measurementPending) && blinkPhaseOn,
                      gpsReceiverPresent,
                      gpsDataValid && blinkPhaseOn,
                      gWorkingReferenceMicroHz);
  }
}
