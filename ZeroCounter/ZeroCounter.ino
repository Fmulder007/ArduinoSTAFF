/*
  ZeroCounter — частотомер для Waveshare RP2040-Zero
  Версия 0.6.0

  В версии 0.6.0 добавлено:
    - меню 0: частотомер, меню 1: управление генератором CLK0;
    - настройка частоты CLK0 и мощности энкодером;
    - восстановление и отложенное сохранение настроек CLK0 в EEPROM.

  В версии 0.5.2 добавлено:
    - настройка допуска медианной отбраковки в тиках секундного интервала.

  29.12.2026, 02:29 (CET) — UD0DAB и Котик:
    - добавлен исходящий USB CDC-поток NMEA через Serial;
    - GPS по-прежнему принимается через Serial1;
    - передача выполняется по завершении строки, до её разбора;
    - строки пропускаются без ожидания, если USB не открыт или буфер занят.

  29.12.2026, 01:18 (UTC+10) — UD0DAB и Котик:
    - CLK2 работает от XTAL через PLL_B ×26 и MultiSynth2 ÷26;
    - CLK2 математически повторяет частоту кварца без прямого XTAL bypass;
    - PLL_B и MultiSynth2 настраиваются регистрами из si5351init();
    - CLK0 остаётся на PLL_A и корректируется через update_freq(0);
    - CLK6/CLK7 переведены в Power Down для корпуса Si5351 10-MSOP.

  В версии 0.5.1 добавлено:
    - расчёт длительности измерительного окна от фактической частоты опоры;
    - вычисление индексов медианы из размера калибровочного буфера.

  В версии 0.5.0 добавлено:
    - автоматическое определение частоты TCXO по GPS 1PPS без заданного номинала;
    - сохранение абсолютной измеренной частоты TCXO в EEPROM;
    - условия записи EEPROM по количеству PPS с начала сеанса и после записи.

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
      измерительное окно отбрасывается как подготовительное.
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

#include "si5351a.h"

#include <hardware/gpio.h>
#include <hardware/irq.h>
#include <hardware/pwm.h>
#include <hardware/sync.h>

// ============================================================
// ПОЛЬЗОВАТЕЛЬСКИЕ НАСТРОЙКИ
// ============================================================

// Частота по умолчанию, если EEPROM не содержит допустимого значения.
// GPS самостоятельно определяет фактическую частоту TCXO.
#define REF_DEFAULT_HZ    13000000UL
#define REF_MIN_HZ         4000000UL
#define REF_MAX_HZ        40000000UL

// Настройки генератора Si5351 на CLK0.
#define SI5351_CLK0_DEFAULT_HZ  7175000UL
#define SI5351_CLK0_MIN_HZ       100000UL
#define SI5351_CLK0_MAX_HZ   300000000UL
#define SI5351_CLK0_DEFAULT_POWER 3U
#define EEPROM_CLK0_FREQUENCY_ADDR 8
#define EEPROM_CLK0_POWER_ADDR     12
#define EEPROM_CLK0_POSITION_ADDR  13
#define CLK0_DEFAULT_EDIT_POSITION 4U
#define CLK0_SETTINGS_SAVE_DELAY_MS 10000UL
#define ENCODER_LONG_PRESS_MS       1000UL

// Номера экранов: новые меню добавляются сюда и в обработчики switch.
enum MenuId : uint8_t {
  MENU_COUNTER = 0,
  MENU_CLK0 = 1,
  MENU_GPS = 2,
  MENU_REF_CAL = 3,
  MENU_COUNT = 4
};

// Коэффициент внешнего прескалера на входе B.
#define PRESCALER_K       1UL

// Высота OLED SSD1306: 32 или 64 пикселя.
#define OLED_HEIGHT        32

// EC-11: число квадратурных переходов на один механический щелчок.
#define ENCODER_STEPS_PER_CLICK       4
#define ENCODER_BUTTON_DEBOUNCE_MS   25UL

#if (ENCODER_STEPS_PER_CLICK < 1) || (ENCODER_STEPS_PER_CLICK > 32767)
  #error "ENCODER_STEPS_PER_CLICK must be in range 1...32767"
#endif

// Ориентировочная длительность опорного окна, мс.
#define GATE_MS           100UL

// GPS: NEO-6M, UART 9600 8N1 и выход TIMEPULSE 1PPS.
#define GPS_BAUD                 9600UL
#define GPS_VALID_TIMEOUT_MS     3000UL
#define GPS_POLL_RETRY_MS        2000UL
#define GPS_POLL_INTERVAL_MS     5000UL
#define GPS_POLL_TIMEOUT_MS      12000UL
#define GPS_UBX_MAX_PAYLOAD      512U

// GPS-калибровка: Длинна буфера PPS1.
#define GPS_CALIBRATION_BUFFER_SIZE 600U

// Условия записи измеренной частоты в EEPROM.
#define GPS_SAVE_MIN_CHANGE_UHZ  50000ULL
#define GPS_SAVE_BOOT_PPS        (GPS_CALIBRATION_BUFFER_SIZE * 2UL)
#define GPS_SAVE_INTERVAL_PPS    3600UL
#define GPS_SAVE_IDLE_MS         1000UL


// Максимальное отклонение образца от медианы, тиков за 1 PPS.
// Для секундного интервала разница в тиках численно равна отклонению в Гц.
#define GPS_MEDIAN_REJECT_TICKS        10UL

// Масштаб рабочей частоты опоры: 1 единица = 1 микроГц.
#define REF_FREQ_SCALE           1000000ULL
#define EEPROM_SIZE              256
#define EEPROM_REFERENCE_ADDR   0

// Число тиков измерительного окна пересчитывается по рабочей частоте опоры.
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
static Si5351 si(OLED_WIRE);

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

// Энкодер EC-11: A, B и кнопка; общий контакт подключается к GND.
#define PIN_ENCODER_A      10
#define PIN_ENCODER_B      11
#define PIN_ENCODER_SW     12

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
// ЭНКОДЕР EC-11
// ============================================================

// Таблица квадратурных переходов: +1 для последовательности
// 00 -> 01 -> 11 -> 10 -> 00, -1 для обратного направления.
static const int8_t encoderTransitionTable[16] = {
   0,  1, -1,  0,
  -1,  0,  0,  1,
   1,  0,  0, -1,
   0, -1,  1,  0
};

static uint8_t encoderPreviousAB = 0;
static int16_t encoderTransitionCount = 0;
static int8_t encoderPendingSteps = 0;

static bool encoderButtonRawPressed = false;
static bool encoderButtonStablePressed = false;
static bool encoderButtonPressEvent = false;
static bool encoderButtonLongPressEvent = false;
static bool encoderButtonLongPressHandled = true;
static uint32_t encoderButtonRawChangeMs = 0;
static uint32_t encoderButtonPressStartMs = 0;

static void encoderInit() {
  pinMode(PIN_ENCODER_A, INPUT_PULLUP);
  pinMode(PIN_ENCODER_B, INPUT_PULLUP);
  pinMode(PIN_ENCODER_SW, INPUT_PULLUP);

  encoderPreviousAB =
      ((uint8_t)digitalRead(PIN_ENCODER_A) << 1) |
      (uint8_t)digitalRead(PIN_ENCODER_B);

  encoderTransitionCount = 0;
  encoderPendingSteps = 0;

  encoderButtonRawPressed = (digitalRead(PIN_ENCODER_SW) == LOW);
  encoderButtonStablePressed = encoderButtonRawPressed;
  encoderButtonPressEvent = false;
  encoderButtonLongPressEvent = false;
  encoderButtonLongPressHandled = true;
  encoderButtonRawChangeMs = millis();
  encoderButtonPressStartMs = encoderButtonRawChangeMs;
}

// Вызывается из loop(): без delay(), ожиданий и прерываний.
static void encoderUpdate(uint32_t now) {
  const uint8_t currentAB =
      ((uint8_t)digitalRead(PIN_ENCODER_A) << 1) |
      (uint8_t)digitalRead(PIN_ENCODER_B);

  if (currentAB != encoderPreviousAB) {
    const uint8_t transition =
        (uint8_t)((encoderPreviousAB << 2) | currentAB);
    const int8_t direction = encoderTransitionTable[transition];

    if (direction != 0) {
      encoderTransitionCount += direction;

      if (encoderTransitionCount >= ENCODER_STEPS_PER_CLICK) {
        encoderTransitionCount -= ENCODER_STEPS_PER_CLICK;
        if (encoderPendingSteps < 127) ++encoderPendingSteps;
      } else if (encoderTransitionCount <= -ENCODER_STEPS_PER_CLICK) {
        encoderTransitionCount += ENCODER_STEPS_PER_CLICK;
        if (encoderPendingSteps > -127) --encoderPendingSteps;
      }
    } else {
      encoderTransitionCount = 0;
    }

    encoderPreviousAB = currentAB;
  }

  const bool rawPressed = (digitalRead(PIN_ENCODER_SW) == LOW);

  if (rawPressed != encoderButtonRawPressed) {
    encoderButtonRawPressed = rawPressed;
    encoderButtonRawChangeMs = now;
  }

  if (rawPressed != encoderButtonStablePressed &&
      (uint32_t)(now - encoderButtonRawChangeMs) >=
          ENCODER_BUTTON_DEBOUNCE_MS) {
    encoderButtonStablePressed = rawPressed;

    if (encoderButtonStablePressed) {
      encoderButtonPressStartMs = now;
      encoderButtonLongPressHandled = false;
    } else if (!encoderButtonLongPressHandled) {
      encoderButtonPressEvent = true;
    }
  }

  if (encoderButtonStablePressed && encoderButtonRawPressed &&
      !encoderButtonLongPressHandled &&
      (uint32_t)(now - encoderButtonPressStartMs) >=
          ENCODER_LONG_PRESS_MS) {
    encoderButtonLongPressEvent = true;
    encoderButtonLongPressHandled = true;
  }
}

// Забирает накопленное число щелчков: отрицательное/положительное направление.
static int8_t encoderTakeSteps() {
  const int8_t steps = encoderPendingSteps;
  encoderPendingSteps = 0;
  return steps;
}

// Забирает событие короткого нажатия, сформированное после отпускания.
static bool encoderTakeButtonPress() {
  const bool pressed = encoderButtonPressEvent;
  encoderButtonPressEvent = false;
  return pressed;
}

// Забирает событие длинного нажатия (один раз после 1 секунды).
static bool encoderTakeLongPress() {
  const bool pressed = encoderButtonLongPressEvent;
  encoderButtonLongPressEvent = false;
  return pressed;
}

// ============================================================
// АППАРАТНЫЕ СЧЁТЧИКИ PWM
// ============================================================

// PWM-счётчики имеют разрядность 16 бит.
// Переполнения расширяются программными счётчиками до 64 бит.
static uint gInputSlice = 0;
static uint gReferenceSlice = 0;

static volatile uint64_t gInputWraps = 0;
static volatile uint64_t gReferenceWraps = 0;

static void pwmWrapISR() {
  const uint32_t status = pwm_get_irq_status_mask();

  if (status & (1u << gInputSlice)) {
    pwm_clear_irq(gInputSlice);
    ++gInputWraps;
  }

  if (status & (1u << gReferenceSlice)) {
    pwm_clear_irq(gReferenceSlice);
    ++gReferenceWraps;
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

// Чтение одного PWM-счётчика без самостоятельного управления IRQ.
// Вызывать только внутри критического блока с отключёнными прерываниями.
static uint64_t readExtendedCounterUnlocked(
    uint slice, volatile uint64_t &wrapCounter) {
  uint64_t wraps = wrapCounter;
  const uint16_t before = pwm_get_counter(slice);
  const uint32_t mask = 1u << slice;
  const bool wrapPending = (pwm_get_irq_status_mask() & mask) != 0;
  const uint16_t after = pwm_get_counter(slice);

  if (wrapPending || (after < before)) {
    ++wraps;
    wrapCounter = wraps;
    pwm_clear_irq(slice);
  }

  return (wraps << 16) | after;
}

// Снимок одного счётчика с защитой от обработчика переполнения.
static uint64_t readExtendedCounter(uint slice,
                                    volatile uint64_t &wrapCounter) {
  const uint32_t irqState = save_and_disable_interrupts();
  const uint64_t value =
      readExtendedCounterUnlocked(slice, wrapCounter);
  restore_interrupts(irqState);
  return value;
}

// Совместный снимок входного и опорного счётчиков.
// Между чтениями двух каналов обработчик прерывания вклиниться не может.
static void readExtendedCounters(uint64_t &inputCount,
                                 uint64_t &referenceCount) {
  const uint32_t irqState = save_and_disable_interrupts();

  inputCount =
      readExtendedCounterUnlocked(gInputSlice, gInputWraps);
  referenceCount =
      readExtendedCounterUnlocked(gReferenceSlice, gReferenceWraps);

  restore_interrupts(irqState);
}

// Захват значения счётчика TCXO непосредственно на фронте GPS 1PPS.
static volatile uint64_t gGpsPpsReferenceCount = 0;
static volatile uint32_t gGpsPpsSequence = 0;

static void gpsPpsISR() {
  gGpsPpsReferenceCount =
      readExtendedCounter(gReferenceSlice, gReferenceWraps);
  ++gGpsPpsSequence;
}

static void readGpsPpsSnapshot(uint32_t &sequence, uint64_t &referenceCount) {
  const uint32_t irqState = save_and_disable_interrupts();
  sequence = gGpsPpsSequence;
  referenceCount = gGpsPpsReferenceCount;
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
static const uint8_t glyphL[5] = {0x7F, 0x40, 0x40, 0x40, 0x40};
static const uint8_t glyphK[5] = {0x7F, 0x08, 0x14, 0x22, 0x41};
static const uint8_t glyphP[5] = {0x7F, 0x09, 0x09, 0x09, 0x06};
static const uint8_t glyphO[5] = {0x3E, 0x41, 0x41, 0x41, 0x3E};
static const uint8_t glyphW[5] = {0x7F, 0x20, 0x18, 0x20, 0x7F};
static const uint8_t glyphE[5] = {0x7F, 0x49, 0x49, 0x49, 0x41};
static const uint8_t glyphR[5] = {0x7F, 0x09, 0x19, 0x29, 0x46};
static const uint8_t glyphV[5] = {0x07, 0x18, 0x60, 0x18, 0x07};
static const uint8_t glyphU[5] = {0x3F, 0x40, 0x40, 0x40, 0x3F};
static const uint8_t glyphDot[5] = {0x00, 0x60, 0x60, 0x00, 0x00};
static const uint8_t glyphDash[5] = {0x08, 0x08, 0x08, 0x08, 0x08};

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
  if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');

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
    case 'L': return glyphL;
    case 'K': return glyphK;
    case 'P': return glyphP;
    case 'O': return glyphO;
    case 'W': return glyphW;
    case 'E': return glyphE;
    case 'R': return glyphR;
    case 'V': return glyphV;
    case 'U': return glyphU;
    case '.': return glyphDot;
    case '-': return glyphDash;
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

static void oledDrawLargeDigit(uint8_t digit, int x, int y,
                                  uint8_t scale, bool inverted) {
  if (digit > 9) return;

  if (inverted) {
    oledFillRect(x, y, 5 * scale, 7 * scale);
  }

  for (uint8_t column = 0; column < 5; ++column) {
    const uint8_t bits = digitFont[digit][column];

    for (uint8_t row = 0; row < 7; ++row) {
      if (bits & (1u << row)) {
        if (inverted) {
          for (uint8_t sx = 0; sx < scale; ++sx) {
            for (uint8_t sy = 0; sy < scale; ++sy) {
              oledClearPixel(x + column * scale + sx,
                             y + row * scale + sy);
            }
          }
        } else {
          oledFillRect(x + column * scale,
                       y + row * scale,
                       scale,
                       scale);
        }
      }
    }
  }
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

static void oledDrawLargeFrequency(uint32_t frequencyHz,
                                   int8_t selectedDigit,
                                   bool selectedInverted,
                                   int frequencyY) {
  char digits[10];

  for (int i = 8; i >= 0; --i) {
    digits[i] = (char)('0' + (frequencyHz % 10u));
    frequencyHz /= 10u;
  }
  digits[9] = '\0';

  int x = 5;

  for (uint8_t i = 0; i < 9; ++i) {
    const uint8_t digit = (uint8_t)(digits[i] - '0');

    if ((int8_t)i == selectedDigit && selectedInverted) {
      oledDrawLargeDigit(digit, x, frequencyY, 2, true);
    } else {
      oledDrawDigit(digit, x, frequencyY, 2);
    }

    x += 12;
    if (i == 2 || i == 5) x += 6;
  }
}

static void oledDrawReference(uint64_t referenceMicroHz, int referenceY) {
  const uint64_t referenceHz = referenceMicroHz / REF_FREQ_SCALE;
  uint32_t referenceFraction =
      (uint32_t)(referenceMicroHz % REF_FREQ_SCALE);

  char reversed[12];
  uint8_t digitCount = 0;
  uint64_t integerPart = referenceHz;

  do {
    reversed[digitCount++] = (char)('0' + (integerPart % 10ULL));
    integerPart /= 10ULL;
  } while (integerPart && digitCount < sizeof(reversed));

  const uint8_t groupCount = (digitCount - 1) / 3;
  const int textWidth =
      (int)(6 * (digitCount + 6) - 1 + groupCount * 2 + 2);
  int referenceX = (128 - textWidth) / 2;

  for (int i = (int)digitCount - 1; i >= 0; --i) {
    if (i < (int)digitCount - 1 && ((i + 1) % 3) == 0) {
      referenceX += 2;
    }

    oledDrawDigit((uint8_t)(reversed[i] - '0'),
                  referenceX, referenceY, 1);
    referenceX += 6;
  }

  referenceX += 1;
  oledFillRect(referenceX - 1, referenceY + 5, 2, 2);
  referenceX += 2;

  uint32_t fractionalDivisor = 100000UL;

  for (uint8_t i = 0; i < 6; ++i) {
    const uint8_t digit =
        (uint8_t)(referenceFraction / fractionalDivisor);

    referenceFraction %= fractionalDivisor;
    oledDrawDigit(digit, referenceX, referenceY, 1);
    referenceX += 6;
    fractionalDivisor /= 10UL;
  }
}

static void oledShowMenu(MenuId menuId,
                         uint32_t frequencyHz,
                         int8_t selectedDigit,
                         bool selectedInverted,
                         uint8_t powerLevel,
                         bool powerInverted,
                         bool countInverted,
                         bool gpsPresent,
                         bool gpsInverted,
                         uint64_t referenceMicroHz,
                         bool showSaveDot) {
  oledClear();

#if OLED_HEIGHT == 32
  const int frequencyY = 0;
  const int middleY = 16;
  const int bottomY = 25;
#else
  const int frequencyY = 5;
  const int middleY = 34;
  const int bottomY = 48;
#endif

  oledDrawLargeFrequency(frequencyHz, selectedDigit,
                         selectedInverted, frequencyY);

  switch (menuId) {
    case MENU_CLK0: {
      oledDrawText("CLK0 Power Level", 13, middleY);
      const char levelText[2] = {(char)('0' + powerLevel), '\0'};
      oledDrawText(levelText, 109, middleY, powerInverted);
      break;
    }

    case MENU_REF_CAL:
      oledDrawText("REF CAL", 33, middleY);
      oledFillRect(78, middleY + 3, 2, 2);
      oledDrawText("HZ", 84, middleY);
      break;

    case MENU_COUNTER:
    default:
      oledDrawReference(referenceMicroHz, middleY);
      break;
  }

  const char menuText[2] = {(char)('0' + menuId), '\0'};
  oledDrawText(menuText, 4, bottomY);

  if (showSaveDot) {
    oledFillRect(10, bottomY + 5, 2, 2);
  }

  oledDrawText("CNT", 20, bottomY, countInverted);
  if (gpsPresent) {
    oledDrawText("SAT", 50, bottomY, gpsInverted);
  }

  oledFlush();
}

static void oledShowGpsMenu(bool coordinatesValid,
                            uint32_t latitudeE6,
                            char latitudeHemisphere,
                            uint32_t longitudeE6,
                            char longitudeHemisphere,
                            uint8_t satellitesVisible,
                            uint8_t satellitesUsed,
                            bool gpsPresent,
                            bool gpsInverted,
                            bool countInverted,
                            bool showSaveDot) {
  oledClear();

  char latitudeText[16] = "LAT --.------";
  char longitudeText[16] = "LON ---.------";

  if (coordinatesValid) {
    const uint32_t latitudeDegrees = latitudeE6 / 1000000UL;
    uint32_t latitudeFraction = latitudeE6 % 1000000UL;
    const uint32_t longitudeDegrees = longitudeE6 / 1000000UL;
    uint32_t longitudeFraction = longitudeE6 % 1000000UL;

    latitudeText[4] = (char)('0' + (latitudeDegrees / 10U) % 10U);
    latitudeText[5] = (char)('0' + latitudeDegrees % 10U);
    latitudeText[6] = '.';
    for (int8_t i = 12; i >= 7; --i) {
      latitudeText[i] = (char)('0' + latitudeFraction % 10U);
      latitudeFraction /= 10U;
    }
    latitudeText[13] = latitudeHemisphere;
    latitudeText[14] = '\0';

    longitudeText[4] = (char)('0' + (longitudeDegrees / 100U) % 10U);
    longitudeText[5] = (char)('0' + (longitudeDegrees / 10U) % 10U);
    longitudeText[6] = (char)('0' + longitudeDegrees % 10U);
    longitudeText[7] = '.';
    for (int8_t i = 13; i >= 8; --i) {
      longitudeText[i] = (char)('0' + longitudeFraction % 10U);
      longitudeFraction /= 10U;
    }
    longitudeText[14] = longitudeHemisphere;
    longitudeText[15] = '\0';
  }

  oledDrawText(latitudeText, 16, 0);
  oledDrawText(longitudeText, 16, 9);

  // Нижняя строка: 2. CNT SAT Vxx Uxx.
  oledDrawText("2", 4, 25);
  if (showSaveDot) {
    oledFillRect(10, 30, 2, 2);
  }

  oledDrawText("CNT", 20, 25, countInverted);
  if (gpsPresent) {
    oledDrawText("SAT", 50, 25, gpsInverted);
  }

  oledDrawText("V", 74, 25);
  oledDrawDigit((uint8_t)(satellitesVisible / 10U), 80, 25, 1);
  oledDrawDigit((uint8_t)(satellitesVisible % 10U), 86, 25, 1);

  oledDrawText("U", 94, 25);
  oledDrawDigit((uint8_t)(satellitesUsed / 10U), 100, 25, 1);
  oledDrawDigit((uint8_t)(satellitesUsed % 10U), 106, 25, 1);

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

// Рабочая и сохранённая частоты хранятся непосредственно в микроГц.
static uint64_t gWorkingReferenceMicroHz =
    (uint64_t)REF_DEFAULT_HZ * REF_FREQ_SCALE;
static uint64_t gSavedReferenceMicroHz =
    (uint64_t)REF_DEFAULT_HZ * REF_FREQ_SCALE;

static MenuId gCurrentMenu = MENU_COUNTER;
static bool gClk0EditMode = false;
static uint32_t gClk0EditLastActivityMs = 0;
static uint8_t gClk0EditPosition = CLK0_DEFAULT_EDIT_POSITION; // 0...7 — разряды, 8 — мощность.

static uint32_t gClk0FrequencyHz = SI5351_CLK0_DEFAULT_HZ;
static uint8_t gClk0PowerLevel = SI5351_CLK0_DEFAULT_POWER;
static uint32_t gSavedClk0FrequencyHz = SI5351_CLK0_DEFAULT_HZ;
static uint8_t gSavedClk0PowerLevel = SI5351_CLK0_DEFAULT_POWER;
static uint8_t gSavedClk0EditPosition = CLK0_DEFAULT_EDIT_POSITION;
static bool gClk0SettingsSaved = false;
static bool gClk0SettingsDirty = false;
static uint32_t gClk0SettingsLastChangeMs = 0;
static uint64_t gGateReferenceCounts =
    ((uint64_t)REF_DEFAULT_HZ * REF_FREQ_SCALE * GATE_MS +
     500000000ULL) / 1000000000ULL;

// Номер PPS при запуске и при последней записи в текущем сеансе.
static uint32_t gGpsPpsSequenceAtBoot = 0;
static uint32_t gGpsPpsSequenceAtLastSave = 0;
static bool gHasSavedReferenceThisSession = false;

// Длительность окна остаётся GATE_MS миллисекунд при любой частоте TCXO.
// Вычисление выполняется только при изменении рабочей частоты опоры.
static void updateGateReferenceCounts() {
  gGateReferenceCounts =
      (gWorkingReferenceMicroHz * GATE_MS + 500000000ULL) /
      1000000000ULL;
}

/*
 * 28.12.2026 — UD0DAB и Котик: интеграция Si5351.
 * Частота кварца для расчёта PLL_A берётся из рабочей опоры частотомера.
 * GP9 продолжает измерять прямой сигнал кварца с CLK2.
 */
static uint32_t si5351ReferenceHz() {
  return (uint32_t)((gWorkingReferenceMicroHz + REF_FREQ_SCALE / 2) /
                    REF_FREQ_SCALE);
}

static uint32_t si5351AppliedXtalHz = 0;

// Настройка CLK2: XTAL через PLLB и MultiSynth2 с одинаковым коэффициентом.
static void si5351clk2init(uint8_t multiplier) {
  const uint16_t p1 = ((uint16_t)multiplier << 7) - 512;
  const uint8_t p1High = (uint8_t)(p1 >> 8);
  const uint8_t p1Low = (uint8_t)p1;

  // PLLB: XTAL * multiplier.
  OLED_WIRE.beginTransmission(0x60);
  OLED_WIRE.write(34);             // PLLB: P3[15:8], P3[7:0], P1[17:16].
  OLED_WIRE.write(0x00);
  OLED_WIRE.write(0x01);
  OLED_WIRE.write(0x00);
  OLED_WIRE.write(p1High);         // P1[15:8].
  OLED_WIRE.write(p1Low);          // P1[7:0].
  OLED_WIRE.write(0x00);           // P2[19:16].
  OLED_WIRE.write(0x00);           // P2[15:8].
  OLED_WIRE.write(0x00);           // P2[7:0].
  OLED_WIRE.endTransmission();

  // MultiSynth2: деление на multiplier.
  OLED_WIRE.beginTransmission(0x60);
  OLED_WIRE.write(58);
  OLED_WIRE.write(0x00);
  OLED_WIRE.write(0x01);
  OLED_WIRE.write(0x00);
  OLED_WIRE.write(p1High);
  OLED_WIRE.write(p1Low);
  OLED_WIRE.write(0x00);
  OLED_WIRE.write(0x00);
  OLED_WIRE.write(0x00);
  OLED_WIRE.endTransmission();

  // Si5351A в корпусе 10-MSOP: отключаем невыведенные CLK6 и CLK7.
  OLED_WIRE.beginTransmission(0x60);
  OLED_WIRE.write(22);
  OLED_WIRE.write(0x80);           // CLK6_PDN = 1, FBA_INT = 0.
  OLED_WIRE.endTransmission();

  OLED_WIRE.beginTransmission(0x60);
  OLED_WIRE.write(23);
  OLED_WIRE.write(0xC0);           // CLK7_PDN = 1, FBB_INT = 1.
  OLED_WIRE.endTransmission();

  OLED_WIRE.beginTransmission(0x60);
  OLED_WIRE.write(18);
  OLED_WIRE.write(0x6F);           // CLK2: MS2 integer, PLLB, MS2, 8 mA.
  OLED_WIRE.endTransmission();

  OLED_WIRE.beginTransmission(0x60);
  OLED_WIRE.write(177);
  OLED_WIRE.write(0x80);           // Сброс только PLLB.
  OLED_WIRE.endTransmission();
}

static void si5351init() {
  si.setup(gClk0PowerLevel, 3, 3);
  si.cload(SI5351_CRYSTAL_LOAD_10PF);

  const uint32_t xtalHz = si5351ReferenceHz();
  si.set_xtal_freq(xtalHz);

  // PLLA и PLLB используют XTAL как вход, не CLKIN.
  OLED_WIRE.beginTransmission(0x60);
  OLED_WIRE.write(15);
  OLED_WIRE.write(0x00);
  OLED_WIRE.endTransmission();

  // Сначала настраиваем PLL_A и CLK0 через библиотеку.
  si.set_freq(gClk0FrequencyHz);

  si5351clk2init(26);

  si.out_enable(1, 0, 1);          // CLK0 и CLK2 включены, CLK1 выключен.
  si5351AppliedXtalHz = xtalHz;
}
static void si5351correction() {
  if (gCurrentMenu == MENU_REF_CAL) return;

  const uint32_t xtalHz = si5351ReferenceHz();
  if (xtalHz == si5351AppliedXtalHz) return;

  si.set_xtal_freq(xtalHz);
  si.update_freq(0);

  si5351AppliedXtalHz = xtalHz;
}

static const uint32_t clk0EditSteps[8] = {
  10000000UL, 1000000UL, 100000UL, 10000UL,
  1000UL, 100UL, 10UL, 1UL
};

static void clk0MarkSettingsChanged(uint32_t now) {
  gClk0SettingsDirty =
      (gClk0FrequencyHz != gSavedClk0FrequencyHz) ||
      (gClk0PowerLevel != gSavedClk0PowerLevel) ||
      (gClk0EditPosition != gSavedClk0EditPosition) ||
      (gWorkingReferenceMicroHz != gSavedReferenceMicroHz);

  if (gClk0SettingsDirty) {
    gClk0SettingsLastChangeMs = now;
  }
}

static uint32_t menuStepFrequency(uint32_t frequency, uint32_t step,
                                   int8_t direction,
                                   uint32_t minimumFrequency,
                                   uint32_t maximumFrequency) {
  uint64_t nextFrequency;

  if (direction > 0) {
    nextFrequency = ((uint64_t)frequency / step + 1ULL) * step;
    if (nextFrequency > maximumFrequency) {
      nextFrequency = maximumFrequency;
    }
  } else {
    if (frequency <= minimumFrequency) {
      return minimumFrequency;
    }

    nextFrequency = ((uint64_t)(frequency - 1UL) / step) * step;
    if (nextFrequency < minimumFrequency) {
      nextFrequency = minimumFrequency;
    }
  }

  return (uint32_t)nextFrequency;
}

static void menuProcessInput(uint32_t now) {
  const bool longPress = encoderTakeLongPress();
  const bool shortPress = encoderTakeButtonPress();
  const int8_t steps = encoderTakeSteps();

  if (longPress) {
    if (gCurrentMenu == MENU_REF_CAL) {
      gWorkingReferenceMicroHz =
          (uint64_t)si5351AppliedXtalHz * REF_FREQ_SCALE;
      updateGateReferenceCounts();
      clk0MarkSettingsChanged(now);
    }

    gCurrentMenu =
        (MenuId)(((uint8_t)gCurrentMenu + 1U) % MENU_COUNT);

    if (gCurrentMenu == MENU_REF_CAL && gClk0EditPosition >= 8U) {
      gClk0EditPosition = 7U;
    }

    gClk0EditMode = false;
    return;
  }

  const bool clk0Menu = (gCurrentMenu == MENU_CLK0);
  const bool refCalMenu = (gCurrentMenu == MENU_REF_CAL);

  if (!clk0Menu && !refCalMenu) {
    return;
  }

  // В режиме просмотра вращение игнорируется.
  // Первое короткое нажатие только включает редактирование.
  if (!gClk0EditMode) {
    if (shortPress) {
      gClk0EditMode = true;
      gClk0EditLastActivityMs = now;
    }
    return;
  }

  if (shortPress) {
    const uint8_t positionCount = refCalMenu ? 8U : 9U;
    gClk0EditPosition =
        (uint8_t)((gClk0EditPosition + 1U) % positionCount);
    gClk0EditLastActivityMs = now;

    if (clk0Menu) {
      clk0MarkSettingsChanged(now);
    }
  }

  if (steps != 0) {
    gClk0EditLastActivityMs = now;

    if (gClk0EditPosition < 8U) {
      const uint32_t currentFrequency =
          clk0Menu ? gClk0FrequencyHz : si5351AppliedXtalHz;
      uint32_t newFrequency = currentFrequency;
      const uint32_t minimumFrequency =
          clk0Menu ? SI5351_CLK0_MIN_HZ : REF_MIN_HZ;
      const uint32_t maximumFrequency =
          clk0Menu ? SI5351_CLK0_MAX_HZ : REF_MAX_HZ;
      const int8_t direction = (steps > 0) ? 1 : -1;
      const int16_t count = (steps > 0) ? steps : -(int16_t)steps;

      for (int16_t i = 0; i < count; ++i) {
        newFrequency = menuStepFrequency(
            newFrequency, clk0EditSteps[gClk0EditPosition], direction,
            minimumFrequency, maximumFrequency);
      }

      if (newFrequency != currentFrequency) {
        if (clk0Menu) {
          gClk0FrequencyHz = newFrequency;
          si.set_freq(gClk0FrequencyHz);
          clk0MarkSettingsChanged(now);
        } else {
          si5351AppliedXtalHz = newFrequency;
          si.set_xtal_freq(si5351AppliedXtalHz);
          si.update_freq(0);
        }
      }
    } else {
      int16_t newPower = (int16_t)gClk0PowerLevel + steps;

      if (newPower < 0) newPower = 0;
      if (newPower > 3) newPower = 3;

      if ((uint8_t)newPower != gClk0PowerLevel) {
        gClk0PowerLevel = (uint8_t)newPower;
        si.set_power(0, gClk0PowerLevel);
        si.set_freq(gClk0FrequencyHz);
        clk0MarkSettingsChanged(now);
      }
    }
  }

  // По десятисекундному таймауту снова показываем только значения.
  // Незавершённое сохранение продолжит ждать безопасного простоя GP7.
  if (gClk0EditMode &&
      (uint32_t)(now - gClk0EditLastActivityMs) >=
          CLK0_SETTINGS_SAVE_DELAY_MS) {
    gClk0EditMode = false;
  }
}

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

// Данные GPS для информационного меню 2.
static bool gpsCoordinatesValid = false;
static uint32_t gpsLatitudeE6 = 0;
static uint32_t gpsLongitudeE6 = 0;
static char gpsLatitudeHemisphere = 'N';
static char gpsLongitudeHemisphere = 'E';
static uint8_t gpsSatellitesVisible = 0;
static uint8_t gpsSatellitesUsed = 0;
static uint32_t gpsGsvLastMs = 0;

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

// GPS-калибровка TCXO по отдельным секундным интервалам PPS.
static uint32_t gpsProcessedPpsSequence = 0;
static bool gpsCalibrationActive = false;
static uint64_t gpsCalibrationLastReference = 0;
static uint32_t gpsCalibrationSamples[GPS_CALIBRATION_BUFFER_SIZE];
static uint32_t gpsCalibrationSortBuffer[GPS_CALIBRATION_BUFFER_SIZE];
static uint16_t gpsCalibrationSampleCount = 0;
static uint16_t gpsCalibrationWriteIndex = 0;

static void resetGpsCalibration() {
  gpsCalibrationActive = false;
  gpsCalibrationSampleCount = 0;
  gpsCalibrationWriteIndex = 0;
}

// Сортировка копии буфера методом Шелла. Выполняется только после
// заполнения окна и затем один раз на каждый новый секундный образец.
static void sortGpsCalibrationSamples() {
  for (uint16_t gap = GPS_CALIBRATION_BUFFER_SIZE / 2U;
       gap > 0;
       gap /= 2U) {
    for (uint16_t i = gap; i < GPS_CALIBRATION_BUFFER_SIZE; ++i) {
      const uint32_t value = gpsCalibrationSortBuffer[i];
      uint16_t j = i;

      while (j >= gap &&
             gpsCalibrationSortBuffer[j - gap] > value) {
        gpsCalibrationSortBuffer[j] =
            gpsCalibrationSortBuffer[j - gap];
        j -= gap;
      }

      gpsCalibrationSortBuffer[j] = value;
    }
  }
}

// Добавляет один полноценный секундный интервал.
// До заполнения буфера рабочая частота остаётся прежней.
static void addGpsCalibrationSample(uint32_t intervalTicks) {
  gpsCalibrationSamples[gpsCalibrationWriteIndex] = intervalTicks;

  ++gpsCalibrationWriteIndex;
  if (gpsCalibrationWriteIndex >= GPS_CALIBRATION_BUFFER_SIZE) {
    gpsCalibrationWriteIndex = 0;
  }

  if (gpsCalibrationSampleCount < GPS_CALIBRATION_BUFFER_SIZE) {
    ++gpsCalibrationSampleCount;
  }

  if (gpsCalibrationSampleCount < GPS_CALIBRATION_BUFFER_SIZE) {
    return;
  }

  memcpy(gpsCalibrationSortBuffer,
         gpsCalibrationSamples,
         sizeof(gpsCalibrationSamples));
  sortGpsCalibrationSamples();

  // Медиана определяется по размеру буфера.
  // Храним её удвоенной, чтобы не терять половину тика.
  const uint16_t medianCenter = GPS_CALIBRATION_BUFFER_SIZE / 2U;
  uint64_t medianTwice;

  if ((GPS_CALIBRATION_BUFFER_SIZE & 1U) == 0) {
    // Для чётного размера медиана — среднее двух центральных элементов.
    medianTwice =
        (uint64_t)gpsCalibrationSortBuffer[medianCenter - 1U] +
        (uint64_t)gpsCalibrationSortBuffer[medianCenter];
  } else {
    // Для нечётного размера медиана совпадает с центральным элементом.
    medianTwice =
        (uint64_t)gpsCalibrationSortBuffer[medianCenter] * 2ULL;
  }
  const uint64_t rejectDistanceTwice =
      (uint64_t)GPS_MEDIAN_REJECT_TICKS * 2ULL;

  uint64_t acceptedTicksSum = 0;
  uint16_t acceptedCount = 0;

  for (uint16_t i = 0; i < GPS_CALIBRATION_BUFFER_SIZE; ++i) {
    const uint64_t sampleTwice =
        (uint64_t)gpsCalibrationSamples[i] * 2ULL;
    const uint64_t distanceTwice =
        (sampleTwice >= medianTwice) ?
            (sampleTwice - medianTwice) :
            (medianTwice - sampleTwice);

    if (distanceTwice <= rejectDistanceTwice) {
      acceptedTicksSum += gpsCalibrationSamples[i];
      ++acceptedCount;
    }
  }

  if (acceptedCount > 0) {
    // Среднее оставшихся образцов с округлением до ближайшего микроГц.
    // GPS_CALIBRATION_BUFFER_SIZE * 40,000,000 * 1,000,000 укладывается в uint64_t.
    gWorkingReferenceMicroHz =
        (acceptedTicksSum * REF_FREQ_SCALE + acceptedCount / 2U) /
        acceptedCount;
    updateGateReferenceCounts();
  }
}

// ------------------------------------------------------------
// EEPROM: хранится абсолютная измеренная частота TCXO в микроГц.
// Старый формат (поправка относительно 13 МГц) не попадает в допустимый
// диапазон и автоматически заменяется частотой по умолчанию.
// ------------------------------------------------------------

static uint64_t absoluteDifferenceUint64(uint64_t a, uint64_t b) {
  return (a >= b) ? (a - b) : (b - a);
}

static void applySavedReference() {
  const uint64_t minimumReferenceMicroHz =
      (uint64_t)REF_MIN_HZ * REF_FREQ_SCALE;
  const uint64_t maximumReferenceMicroHz =
      (uint64_t)REF_MAX_HZ * REF_FREQ_SCALE;

  uint64_t savedReferenceMicroHz = 0;
  EEPROM.get(EEPROM_REFERENCE_ADDR, savedReferenceMicroHz);

  // Диапазон 4...40 МГц также отбрасывает пустую EEPROM и старый формат.
  if (savedReferenceMicroHz < minimumReferenceMicroHz ||
      savedReferenceMicroHz > maximumReferenceMicroHz) {
    savedReferenceMicroHz =
        (uint64_t)REF_DEFAULT_HZ * REF_FREQ_SCALE;
  }

  gSavedReferenceMicroHz = savedReferenceMicroHz;
  gWorkingReferenceMicroHz = savedReferenceMicroHz;
  updateGateReferenceCounts();
}

static void loadClk0Settings() {
  uint32_t savedFrequency = SI5351_CLK0_DEFAULT_HZ;
  uint8_t savedPower = SI5351_CLK0_DEFAULT_POWER;
  uint8_t savedPosition = 0xFF;
  bool settingsValid = true;

  EEPROM.get(EEPROM_CLK0_FREQUENCY_ADDR, savedFrequency);
  EEPROM.get(EEPROM_CLK0_POWER_ADDR, savedPower);
  EEPROM.get(EEPROM_CLK0_POSITION_ADDR, savedPosition);

  if (savedFrequency < SI5351_CLK0_MIN_HZ ||
      savedFrequency > SI5351_CLK0_MAX_HZ) {
    savedFrequency = SI5351_CLK0_DEFAULT_HZ;
    settingsValid = false;
  }

  if (savedPower > 3U) {
    savedPower = SI5351_CLK0_DEFAULT_POWER;
    settingsValid = false;
  }

  if (savedPosition <= 8U) {
    gClk0EditPosition = savedPosition;
  } else {
    // Новая/стёртая ячейка EEPROM: заводской разряд 1 кГц.
    gClk0EditPosition = CLK0_DEFAULT_EDIT_POSITION;
    settingsValid = false;
  }

  gClk0FrequencyHz = savedFrequency;
  gClk0PowerLevel = savedPower;

  gSavedClk0FrequencyHz = gClk0FrequencyHz;
  gSavedClk0PowerLevel = gClk0PowerLevel;
  gSavedClk0EditPosition =
      (savedPosition <= 8U) ? savedPosition : 0xFF;

  gClk0SettingsSaved = settingsValid;
  gClk0SettingsDirty = !settingsValid;
  gClk0SettingsLastChangeMs = millis();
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

  readExtendedCounters(previousInputCount, previousReferenceCount);

  measurementPending = false;
  measuring = false;
  displayedFrequencyHz = 0;

  lastPulseMs = millis();
  lastDisplayMs = lastPulseMs;

  // PPS-интервал, в который попала запись Flash, не используем.
  uint32_t sequence;
  uint64_t referenceCount;
  readGpsPpsSnapshot(sequence, referenceCount);
  gpsProcessedPpsSequence = sequence;
  gpsCalibrationActive = false;
}

static void gpsTrySaveReference(uint32_t now) {
  if (gCurrentMenu == MENU_REF_CAL || gClk0SettingsDirty) {
    return;
  }

  if (!gpsDataValid ||
      gpsCalibrationSampleCount < GPS_CALIBRATION_BUFFER_SIZE) {
    return;
  }

  // EEPROM RP2040 — эмуляция во Flash. Не выполнять запись
  // во время измерения и пока на GP7 недавно были импульсы.
  if (measuring || measurementPending ||
      (uint32_t)(now - lastPulseMs) < GPS_SAVE_IDLE_MS) {
    return;
  }

  uint32_t currentPpsSequence;
  uint64_t ignoredReferenceCount;
  readGpsPpsSnapshot(currentPpsSequence, ignoredReferenceCount);

  // Первая запись разрешается после 1200 PPS с момента включения.
  if ((uint32_t)(currentPpsSequence - gGpsPpsSequenceAtBoot) <
      GPS_SAVE_BOOT_PPS) {
    return;
  }

  // После первой записи в этом сеансе выдерживаем ещё 3600 PPS.
  if (gHasSavedReferenceThisSession &&
      (uint32_t)(currentPpsSequence - gGpsPpsSequenceAtLastSave) <
      GPS_SAVE_INTERVAL_PPS) {
    return;
  }

  // Сохраняем только при отличии строго больше 0,05 Гц.
  if (absoluteDifferenceUint64(gWorkingReferenceMicroHz,
                               gSavedReferenceMicroHz) <=
      GPS_SAVE_MIN_CHANGE_UHZ) {
    return;
  }

  EEPROM.put(EEPROM_REFERENCE_ADDR, gWorkingReferenceMicroHz);
  EEPROM.commit();
  gSavedReferenceMicroHz = gWorkingReferenceMicroHz;

  // Запись Flash временно останавливает счётчики. Начинаем отсчёт
  // интервала до следующей записи с номера PPS после этой операции.
  resetCountersAfterFlashWrite();
  readGpsPpsSnapshot(gGpsPpsSequenceAtLastSave, ignoredReferenceCount);
  gHasSavedReferenceThisSession = true;
}

static void clk0TrySaveSettings(uint32_t now) {
  if (gCurrentMenu == MENU_REF_CAL || !gClk0SettingsDirty ||
      (uint32_t)(now - gClk0SettingsLastChangeMs) <
          CLK0_SETTINGS_SAVE_DELAY_MS) {
    return;
  }

  // Как и GPS-калибровка, пользовательские настройки записываются
  // только при остановленном измерении и простое входа GP7.
  if (measuring || measurementPending ||
      (uint32_t)(now - lastPulseMs) < GPS_SAVE_IDLE_MS) {
    return;
  }

  EEPROM.put(EEPROM_CLK0_FREQUENCY_ADDR, gClk0FrequencyHz);
  EEPROM.put(EEPROM_CLK0_POWER_ADDR, gClk0PowerLevel);
  EEPROM.put(EEPROM_CLK0_POSITION_ADDR, gClk0EditPosition);
  if (gWorkingReferenceMicroHz != gSavedReferenceMicroHz) {
    EEPROM.put(EEPROM_REFERENCE_ADDR, gWorkingReferenceMicroHz);
  }
  EEPROM.commit();

  gSavedReferenceMicroHz = gWorkingReferenceMicroHz;
  gSavedClk0FrequencyHz = gClk0FrequencyHz;
  gSavedClk0PowerLevel = gClk0PowerLevel;
  gSavedClk0EditPosition = gClk0EditPosition;
  gClk0SettingsDirty = false;
  gClk0SettingsSaved = true;

  resetCountersAfterFlashWrite();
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

static bool gpsParseUnsigned8(const char *value, uint8_t &result) {
  if (!value || !*value) return false;

  uint16_t number = 0;
  while (*value) {
    if (*value < '0' || *value > '9') return false;
    number = number * 10U + (uint16_t)(*value - '0');
    if (number > 99U) return false;
    ++value;
  }

  result = (uint8_t)number;
  return true;
}

// Преобразует NMEA ddmm.mmm... или dddmm.mmm... в градусы * 1e6.
static bool gpsParseCoordinateE6(const char *value,
                                 uint8_t degreeDigits,
                                 uint32_t &coordinateE6) {
  if (!value || degreeDigits < 2 || degreeDigits > 3) return false;

  uint32_t degrees = 0;
  const char *p = value;

  for (uint8_t i = 0; i < degreeDigits; ++i) {
    if (*p < '0' || *p > '9') return false;
    degrees = degrees * 10UL + (uint32_t)(*p - '0');
    ++p;
  }

  if (p[0] < '0' || p[0] > '9' ||
      p[1] < '0' || p[1] > '9') {
    return false;
  }

  uint32_t minutes = (uint32_t)(p[0] - '0') * 10UL +
                     (uint32_t)(p[1] - '0');
  p += 2;

  uint32_t fraction = 0;
  uint8_t fractionDigits = 0;

  if (*p == '.') {
    ++p;
    while (*p >= '0' && *p <= '9') {
      if (fractionDigits < 6U) {
        fraction = fraction * 10UL + (uint32_t)(*p - '0');
        ++fractionDigits;
      }
      ++p;
    }
  }

  if (*p != '\0') return false;

  while (fractionDigits < 6U) {
    fraction *= 10UL;
    ++fractionDigits;
  }

  const uint32_t minutesE6 = minutes * 1000000UL + fraction;
  const uint32_t degreeLimit = (degreeDigits == 2U) ? 90UL : 180UL;

  if (minutesE6 >= 60000000UL ||
      degrees > degreeLimit ||
      (degrees == degreeLimit && minutesE6 != 0)) {
    return false;
  }

  coordinateE6 =
      degrees * 1000000UL + (minutesE6 + 30UL) / 60UL;
  return true;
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

  if (strcmp(type, "GGA") == 0 && fieldCount > 7) {
    gpsGgaSeen = true;
    gpsGgaLastMs = now;
    gpsGgaValid =
        gpsValidUtcTime(fields[1]) &&
        gpsPositiveInteger(fields[6]);

    gpsCoordinatesValid = false;
    gpsSatellitesUsed = 0;

    uint8_t satellitesUsed = 0;
    if (gpsParseUnsigned8(fields[7], satellitesUsed)) {
      gpsSatellitesUsed = satellitesUsed;
    }

    if (gpsGgaValid &&
        gpsParseCoordinateE6(fields[2], 2, gpsLatitudeE6) &&
        gpsParseCoordinateE6(fields[4], 3, gpsLongitudeE6) &&
        (strcmp(fields[3], "N") == 0 ||
         strcmp(fields[3], "S") == 0) &&
        (strcmp(fields[5], "E") == 0 ||
         strcmp(fields[5], "W") == 0)) {
      gpsLatitudeHemisphere = fields[3][0];
      gpsLongitudeHemisphere = fields[5][0];
      gpsCoordinatesValid = true;
    }
  } else if (strcmp(type, "RMC") == 0 && fieldCount > 9) {
    gpsRmcSeen = true;
    gpsRmcLastMs = now;
    gpsRmcValid =
        gpsValidUtcTime(fields[1]) &&
        strcmp(fields[2], "A") == 0 &&
        gpsValidDate(fields[9]);
  } else if (strcmp(type, "GSV") == 0 && fieldCount > 3) {
    uint8_t visible = 0;
    if (gpsParseUnsigned8(fields[3], visible)) {
      gpsSatellitesVisible = visible;
      gpsGsvLastMs = now;
    }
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

static void gpsUsbNmeaWrite(const char *line, size_t len) {
  if (!Serial.dtr()) return;
  if (Serial.availableForWrite() < (int)(len + 2)) return;

  Serial.write((const uint8_t *)line, len);
  Serial.write('\r');
  Serial.write('\n');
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
          gpsUsbNmeaWrite(gpsLine, gpsLineLength);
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
    gpsReceiverPresent = false;
    gpsDataValid = false;
    gpsGgaSeen = false;
    gpsRmcSeen = false;
    gpsGgaValid = false;
    gpsRmcValid = false;
    gpsCoordinatesValid = false;
    gpsSatellitesVisible = 0;
    gpsSatellitesUsed = 0;
    gpsGsvLastMs = 0;
    resetGpsCalibration();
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
  if (gpsGsvLastMs != 0 &&
      (uint32_t)(now - gpsGsvLastMs) > GPS_POLL_TIMEOUT_MS) {
    gpsSatellitesVisible = 0;
    gpsGsvLastMs = 0;
  }

  if (gpsGgaSeen &&
      (uint32_t)(now - gpsGgaLastMs) > GPS_VALID_TIMEOUT_MS) {
    gpsCoordinatesValid = false;
    gpsSatellitesUsed = 0;
  }

  gpsDataValid =
      gpsReceiverPresent &&
      gpsGgaSeen && gpsRmcSeen &&
      gpsGgaValid && gpsRmcValid &&
      (uint32_t)(now - gpsGgaLastMs) <= GPS_VALID_TIMEOUT_MS &&
      (uint32_t)(now - gpsRmcLastMs) <= GPS_VALID_TIMEOUT_MS;

  if (!gpsDataValid) {
    resetGpsCalibration();
  }
}

// Обрабатываем каждый принятый фронт 1PPS.
// Первый фронт задаёт начальную отметку. Каждый следующий корректный
// секундный интервал добавляется в кольцевой буфер.
static void gpsProcessPps() {
  uint32_t sequence;
  uint64_t referenceCount;
  readGpsPpsSnapshot(sequence, referenceCount);

  if (sequence == gpsProcessedPpsSequence) return;

  const uint32_t sequenceGap =
      sequence - gpsProcessedPpsSequence;
  gpsProcessedPpsSequence = sequence;

  if (!gpsDataValid) {
    resetGpsCalibration();
    return;
  }

  if (!gpsCalibrationActive) {
    gpsCalibrationActive = true;
    gpsCalibrationLastReference = referenceCount;
    return;
  }

  // Пропущенные PPS не превращаем в один длинный образец.
  // Берём текущую точку как новую базу, старые данные буфера сохраняем.
  if (sequenceGap != 1) {
    gpsCalibrationLastReference = referenceCount;
    return;
  }

  const uint64_t intervalTicks =
      referenceCount - gpsCalibrationLastReference;
  gpsCalibrationLastReference = referenceCount;

  const uint64_t minimumTicks = (uint64_t)REF_MIN_HZ;
  const uint64_t maximumTicks = (uint64_t)REF_MAX_HZ;

  // Принимаем любую опору в поддерживаемом диапазоне 4...40 МГц.
  // Проверка не привязана к прежнему номиналу 13 МГц.
  if (intervalTicks < minimumTicks ||
      intervalTicks > maximumTicks) {
    return;
  }

  addGpsCalibrationSample((uint32_t)intervalTicks);
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  // USB CDC: исходящий диагностический поток NMEA.
  Serial.begin(115200);

  encoderInit();

  // Считываем последнюю непосредственно измеренную частоту TCXO.
  EEPROM.begin(EEPROM_SIZE);
  applySavedReference();
  loadClk0Settings();

  oledBegin();
  initFrequencyCounters();
  si5351init();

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

  readExtendedCounters(previousInputCount, previousReferenceCount);

  const uint32_t now = millis();
  lastPulseMs = now;
  lastDisplayMs = now;
  lastBlinkMs = now;

  uint64_t initialPpsReferenceCount;
  readGpsPpsSnapshot(gpsProcessedPpsSequence,
                     initialPpsReferenceCount);
  // Счётчик PPS начинается с нуля при каждом включении RP2040.
  gGpsPpsSequenceAtBoot = 0;
  gGpsPpsSequenceAtLastSave = gGpsPpsSequenceAtBoot;

  oledShowMenu(MENU_COUNTER, 0, -1, false,
               gClk0PowerLevel, false,
               false, false, false,
               gWorkingReferenceMicroHz,
               gClk0SettingsSaved && !gClk0SettingsDirty);
}

// ============================================================
// LOOP
// ============================================================

void loop() {
  const uint32_t now = millis();

  encoderUpdate(now);
  menuProcessInput(now);

  // NMEA и UBX разбираются потоково, без ожидания и динамической памяти.
  gpsReadSerial(now);
  gpsUpdateReceiverPresence(now);
  gpsUpdateValidity(now);
  gpsSendVersionPoll(now);

  // Совместный снимок обоих аппаратных PWM-счётчиков.
  uint64_t inputNow;
  uint64_t referenceNow;
  readExtendedCounters(inputNow, referenceNow);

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
      measuring || measurementPending || gpsDataValid ||
      gClk0EditMode;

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

  // GPS-калибровка приостанавливается на время ручной настройки опоры.
  // Буфер сохраняется; после выхода пропущенные PPS будут учтены как разрыв.
  if (gCurrentMenu != MENU_REF_CAL) {
    gpsProcessPps();
  }
  si5351correction();

  // Первое окно после обнаружения сигнала полностью отбрасываем.
  if (measurementPending &&
      referenceNow - measurementPendingReference >= gGateReferenceCounts) {
    measurementStartInput = inputNow;
    measurementStartReference = referenceNow;
    lastUpdateReference = referenceNow;
    measurementPending = false;
    measuring = true;
  }

  // Накопительное измерение с текущей GPS-коррекцией опоры.
  if (measuring) {
    if (referenceNow - lastUpdateReference >= gGateReferenceCounts) {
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

  // Сохраняем абсолютную частоту при выполнении PPS-порогов,
  // наличии валидного GPS и отсутствии активности на входе B.
  gpsTrySaveReference(now);
  clk0TrySaveSettings(millis());

  if ((uint32_t)(now - lastDisplayMs) >= DISPLAY_INTERVAL_MS) {
    lastDisplayMs += DISPLAY_INTERVAL_MS;

    const bool clk0Menu = (gCurrentMenu == MENU_CLK0);
    const bool refCalMenu = (gCurrentMenu == MENU_REF_CAL);
    const bool frequencyEditMenu = clk0Menu || refCalMenu;
    const uint32_t menuFrequency =
        clk0Menu ? gClk0FrequencyHz :
        refCalMenu ? si5351AppliedXtalHz : displayedFrequencyHz;
    const int8_t selectedDigit =
        (frequencyEditMenu && gClk0EditMode && gClk0EditPosition < 8U) ?
            (int8_t)(gClk0EditPosition + 1U) : -1;

    if (gCurrentMenu == MENU_GPS) {
      oledShowGpsMenu(gpsDataValid && gpsCoordinatesValid,
                      gpsLatitudeE6,
                      gpsLatitudeHemisphere,
                      gpsLongitudeE6,
                      gpsLongitudeHemisphere,
                      gpsSatellitesVisible,
                      gpsDataValid ? gpsSatellitesUsed : 0,
                      gpsReceiverPresent,
                      gpsDataValid && blinkPhaseOn,
                      (measuring || measurementPending) && blinkPhaseOn,
                      gClk0SettingsSaved && !gClk0SettingsDirty);
    } else {
      oledShowMenu(gCurrentMenu,
                   menuFrequency,
                   selectedDigit,
                   frequencyEditMenu && gClk0EditMode &&
                       gClk0EditPosition < 8U && !blinkPhaseOn,
                   gClk0PowerLevel,
                   clk0Menu && gClk0EditMode &&
                       gClk0EditPosition == 8U && !blinkPhaseOn,
                   (measuring || measurementPending) && blinkPhaseOn,
                   gpsReceiverPresent,
                   gpsDataValid && blinkPhaseOn,
                   gWorkingReferenceMicroHz,
                   gClk0SettingsSaved && !gClk0SettingsDirty &&
                       (!refCalMenu ||
                        si5351AppliedXtalHz == si5351ReferenceHz()));
    }
  }
}
