/*
  ESP32-DevKitC V4 / ESP32-WROOM-32U

  Прямой ВЧ clock-out через I2S0_CLK -> CLK_OUT1 -> GPIO0.
  Источник I2S clock: PLL_F160M_CLK = 160 MHz.
  Никакого SPI, DMA, PIO-подобного программного toggling или внешнего синтезатора.

  Развёртка: 1...30 MHz за 60 секунд, затем повтор.
  Частота задаётся аппаратным делителем I2S: 160 MHz / (N + B/A).
  В первой проверке B/A выбирается из доступной 6-битной дробной сетки.
  Это проверка самого прямого clock-out; тонкий частотный шаг добавим
  следующим этапом программным дробным накопителем.

  RF OUT: GPIO0 (CLK_OUT1).
  GPIO0 — boot-strap pin: внешняя схема не должна тянуть его вниз при RESET.
  На первом тесте подключать только высокоомный щуп осциллографа.
*/

#include <Arduino.h>
#include "driver/periph_ctrl.h"
#include "soc/i2s_struct.h"
#include "soc/io_mux_reg.h"
#include "soc/soc.h"

static const uint32_t I2S_CLOCK_HZ = 160000000UL;
static const uint32_t RF_MIN_HZ = 7175000UL;
static const uint32_t RF_MAX_HZ = 7177000UL;
static const uint32_t SWEEP_TIME_MS = 1000UL;

static uint32_t sweepStartMs;

// Выбираем ближайший доступный делитель N + B/A, A и B — 6 бит.
// Ошибка сравнивается как |Fsrc*A - Ftarget*(N*A+B)| / (N*A+B).
static void setCarrier(uint32_t targetHz) {
  uint32_t n = I2S_CLOCK_HZ / targetHz;
  uint32_t rem = I2S_CLOCK_HZ - n * targetHz;

  uint32_t bestN = n;
  uint32_t bestA = 0;
  uint32_t bestB = 0;

  uint64_t d0 = I2S_CLOCK_HZ;
  uint64_t t0 = (uint64_t)targetHz * n;
  uint64_t bestErr = (d0 >= t0) ? (d0 - t0) : (t0 - d0);
  uint64_t bestDen = n;

  // Проверяем также соседний целый делитель N+1.
  uint64_t den1 = (uint64_t)n + 1;
  uint64_t t1 = (uint64_t)targetHz * den1;
  uint64_t err1 = (d0 >= t1) ? (d0 - t1) : (t1 - d0);
  if (err1 * bestDen < bestErr * den1) {
    bestN = n + 1;
    bestErr = err1;
    bestDen = den1;
  }

  for (uint32_t a = 1; a <= 63; ++a) {
    uint32_t b = (uint32_t)(((uint64_t)rem * a + targetHz / 2) / targetHz);
    if (b >= a) continue;

    uint64_t den = (uint64_t)n * a + b;
    uint64_t src = (uint64_t)I2S_CLOCK_HZ * a;
    uint64_t dst = (uint64_t)targetHz * den;
    uint64_t err = (src >= dst) ? (src - dst) : (dst - src);

    if (err * bestDen < bestErr * den) {
      bestErr = err;
      bestDen = den;
      bestN = n;
      bestA = a;
      bestB = b;
    }
  }

  // CLK_EN=1, CLKA_EN=0 (PLL_F160M), далее N, B, A.
  // Все параметры записываются одним 32-битным обращением к регистру.
  I2S0.clkm_conf.val = (1UL << 20) |
                       (bestA << 14) |
                       (bestB << 8) |
                       bestN;
}

static void startClockOut() {
  setCpuFrequencyMhz(240);

  periph_module_enable(PERIPH_I2S0_MODULE);
  periph_module_reset(PERIPH_I2S0_MODULE);

  // CLK_OUT1 source = I2S0_CLK.
  REG_SET_FIELD(PIN_CTRL, CLK_OUT1, 0);
  PIN_FUNC_SELECT(PERIPHS_IO_MUX_GPIO0_U, FUNC_GPIO0_CLK_OUT1);

  // Enable I2S clock generator. No TX/RX channel and no DMA are started.
  I2S0.conf2.val = 0;
  setCarrier(RF_MIN_HZ);
}

void setup() {
  Serial.begin(115200);
  delay(300);

  startClockOut();

  Serial.println();
  Serial.println("ESP32 I2S0 direct clock-out sweep");
  Serial.println("GPIO0 / CLK_OUT1, source PLL_F160M = 160 MHz");
  Serial.println("1 MHz -> 30 MHz in 60 seconds, repeating");

  sweepStartMs = millis();
  //setCarrier(7175000);
}

void loop() {
  uint32_t elapsed = millis() - sweepStartMs;
  if (elapsed >= SWEEP_TIME_MS) {
    sweepStartMs += SWEEP_TIME_MS;
    elapsed -= SWEEP_TIME_MS;
  }

  uint32_t targetHz = RF_MIN_HZ +
                      (uint32_t)(((uint64_t)(RF_MAX_HZ - RF_MIN_HZ) * elapsed) / SWEEP_TIME_MS);

  setCarrier(targetHz);
  delay(1);
}
