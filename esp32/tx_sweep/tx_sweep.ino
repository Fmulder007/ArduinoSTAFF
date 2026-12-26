/*
  ESP32-DevKitC V4 / ESP32-WROOM-32U
  Непрерывная однобитная DDS-развёртка 1...30 МГц за 60 секунд.

  GPIO23 — MOSI, здесь формируется ВЧ-последовательность.
  GPIO18 — SCLK, тактовая частота SPI 40 МГц.

  Это контрольный sign(phase) DDS-поток для проверки SPI3 + DMA.
  Q13 sigma-delta подключим вместо renderBuffer(), когда подтвердим
  непрерывность и реальную форму сигнала на выходе.

  Для диапазона выше 20 МГц используется зеркальный спектральный образ
  ZOH-потока: fDigital = 40 МГц - fRF.
*/

#include <Arduino.h>
#include "driver/spi_common.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_intr_alloc.h"
#include "freertos/FreeRTOS.h"
#include "soc/interrupts.h"
#include "soc/lldesc.h"
#include "soc/spi_struct.h"

// Выводы штатного IO_MUX для SPI3 / VSPI.
static const int PIN_SPI_CLK  = 18;
static const int PIN_SPI_MOSI = 23;

// Один DMA-дескриптор передаёт 4080 байт = 32640 отсчётов.
static const uint32_t DMA_BUF_BYTES = 4080;
static const uint32_t DMA_DESC_COUNT = 8;

// Частоту перестраиваем каждые 255 байт = 2040 отсчётов (~51 мкс).
static const uint32_t CHUNK_BYTES = 255;
static const uint32_t CHUNK_SAMPLES = CHUNK_BYTES * 8;
static const uint32_t CHUNKS_PER_BUFFER = DMA_BUF_BYTES / CHUNK_BYTES;

static const uint32_t SAMPLE_RATE_HZ = 40000000UL;
static const uint32_t SWEEP_SAMPLES = 2400000000UL; // 40 МГц * 60 секунд

// Внутренняя DMA-память ESP32.
static DRAM_ATTR uint8_t dmaBuffers[DMA_DESC_COUNT][DMA_BUF_BYTES]
    __attribute__((aligned(4)));
static DRAM_ATTR uint8_t primeBuffer[DMA_BUF_BYTES]
    __attribute__((aligned(4)));
static DRAM_ATTR lldesc_t dmaDesc[DMA_DESC_COUNT]
    __attribute__((aligned(4)));

static uint32_t phaseAccumulator = 0;
static uint32_t nextSample = 0;
static intr_handle_t dmaInterrupt = nullptr;

static void stopWithError(const char *where, esp_err_t err) {
  Serial.printf("%s: %s (%d)\n", where, esp_err_to_name(err), (int)err);
  while (true) {
    delay(1000);
  }
}

// Линейная развёртка 1...30 МГц за 60 секунд.
// SAMPLE_RATE=40 МГц, поэтому 29 МГц / 60 с = 29 отсчётов
// частоты на каждые 2400 выходных отсчётов.
static inline __attribute__((always_inline))
uint32_t phaseStepAt(uint32_t sample) {
  uint32_t rfFreq;

  if (sample >= SWEEP_SAMPLES) {
    rfFreq = 30000000UL;
  } else {
    uint32_t q = sample / 2400UL;
    uint32_t r = sample - q * 2400UL;
    rfFreq = 1000000UL + q * 29UL + (r * 29UL) / 2400UL;
  }

  // До 20 МГц используем прямую цифровую частоту.
  // Выше 20 МГц — зеркальный образ относительно 40 МГц.
  uint32_t digitalFreq = (rfFreq <= 20000000UL)
                       ? rfFreq
                       : SAMPLE_RATE_HZ - rfFreq;

  // phaseStep = digitalFreq * 2^32 / 40 000 000.
  // Константа — округлённое (2^56 / 40 000 000).
  return (uint32_t)(((uint64_t)digitalFreq * 1801439851ULL
                    + 8388608ULL) >> 24);
}

// Заполняет один DMA-буфер. Внутри байта первый отсчёт
// записывается в старший бит: SPI передаёт MSB первым.
static void IRAM_ATTR renderBuffer(uint8_t *dst) {
  uint32_t phase = phaseAccumulator;
  uint32_t sample = nextSample;
  uint32_t pos = 0;

  for (uint32_t chunk = 0; chunk < CHUNKS_PER_BUFFER; ++chunk) {
    const uint32_t step = phaseStepAt(sample);

    for (uint32_t i = 0; i < CHUNK_BYTES; ++i) {
      uint8_t value = 0;

      phase += step; value = (uint8_t)((value << 1) | (phase >> 31));
      phase += step; value = (uint8_t)((value << 1) | (phase >> 31));
      phase += step; value = (uint8_t)((value << 1) | (phase >> 31));
      phase += step; value = (uint8_t)((value << 1) | (phase >> 31));
      phase += step; value = (uint8_t)((value << 1) | (phase >> 31));
      phase += step; value = (uint8_t)((value << 1) | (phase >> 31));
      phase += step; value = (uint8_t)((value << 1) | (phase >> 31));
      phase += step; value = (uint8_t)((value << 1) | (phase >> 31));

      dst[pos++] = value;
    }

    if (sample < SWEEP_SAMPLES) {
      sample += CHUNK_SAMPLES;
      if (sample > SWEEP_SAMPLES) {
        sample = SWEEP_SAMPLES;
      }
    }
  }

  phaseAccumulator = phase;
  nextSample = sample;
}

// EOF приходит после того, как SPI закончил выдавать данные
// соответствующего дескриптора. Этот буфер можно заполнить заново.
static void IRAM_ATTR spiDmaIsr(void *arg) {
  const uint32_t doneDesc =
      SPI3.dma_out_eof_des_addr & 0x000FFFFFUL;
  const uint32_t doneBuffer =
      SPI3.dma_out_eof_bfr_des_addr & 0x000FFFFFUL;

  SPI3.dma_int_clr.out_eof = 1;

  for (uint32_t i = 0; i < DMA_DESC_COUNT; ++i) {
    const uint32_t descAddress =
        (uint32_t)(uintptr_t)&dmaDesc[i] & 0x000FFFFFUL;
    const uint32_t bufferAddress =
        (uint32_t)(uintptr_t)dmaBuffers[i] & 0x000FFFFFUL;

    if (descAddress == doneDesc || bufferAddress == doneBuffer) {
      renderBuffer(dmaBuffers[i]);
      return;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(100);

  setCpuFrequencyMhz(240);

  // Инициализируем SPI3 на его штатных IO_MUX выводах.
  spi_bus_config_t busCfg = {};
  busCfg.mosi_io_num = PIN_SPI_MOSI;
  busCfg.miso_io_num = -1;
  busCfg.sclk_io_num = PIN_SPI_CLK;
  busCfg.quadwp_io_num = -1;
  busCfg.quadhd_io_num = -1;
  busCfg.max_transfer_sz = DMA_BUF_BYTES;
  busCfg.flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_IOMUX_PINS;

  esp_err_t err = spi_bus_initialize(SPI3_HOST, &busCfg, SPI_DMA_CH_AUTO);
  if (err != ESP_OK) {
    stopWithError("spi_bus_initialize", err);
  }

  // Одной короткой штатной транзакцией настраиваем SPI master.
  // После неё передача полностью переходит под управление DMA ring.
  spi_device_interface_config_t devCfg = {};
  devCfg.clock_speed_hz = SAMPLE_RATE_HZ;
  devCfg.mode = 0;
  devCfg.duty_cycle_pos = 128;
  devCfg.spics_io_num = -1;
  devCfg.flags = SPI_DEVICE_NO_DUMMY | SPI_DEVICE_HALFDUPLEX;
  devCfg.queue_size = 1;

  spi_device_handle_t device = nullptr;
  err = spi_bus_add_device(SPI3_HOST, &devCfg, &device);
  if (err != ESP_OK) {
    stopWithError("spi_bus_add_device", err);
  }

  spi_transaction_t prime = {};
  prime.length = DMA_BUF_BYTES * 8;
  prime.tx_buffer = primeBuffer;

  err = spi_device_queue_trans(device, &prime, portMAX_DELAY);
  if (err != ESP_OK) {
    stopWithError("spi_device_queue_trans", err);
  }

  spi_transaction_t *completed = nullptr;
  err = spi_device_get_trans_result(device, &completed, portMAX_DELAY);
  if (err != ESP_OK) {
    stopWithError("spi_device_get_trans_result", err);
  }

  // Сразу готовим все буферы в правильной временной последовательности.
  for (uint32_t i = 0; i < DMA_DESC_COUNT; ++i) {
    renderBuffer(dmaBuffers[i]);

    dmaDesc[i].size = DMA_BUF_BYTES;
    dmaDesc[i].length = DMA_BUF_BYTES;
    dmaDesc[i].offset = 0;
    dmaDesc[i].sosf = 0;
    dmaDesc[i].eof = 1;
    dmaDesc[i].owner = 1;
    dmaDesc[i].buf = dmaBuffers[i];
    dmaDesc[i].qe.stqe_next = &dmaDesc[(i + 1) % DMA_DESC_COUNT];
  }

  // Подготавливаем бесконечную циклическую DMA-передачу.
  SPI3.dma_int_ena.val = 0;
  SPI3.dma_int_clr.val = 0xFFFFFFFFUL;

  SPI3.dma_conf.out_eof_mode = 1;  // EOF после выдачи буфера из FIFO
  SPI3.dma_conf.dma_tx_stop = 0;
  SPI3.dma_conf.dma_continue = 1;

  SPI3.dma_out_link.addr =
      (uint32_t)(uintptr_t)dmaDesc & 0x000FFFFFUL;

  err = esp_intr_alloc(ETS_SPI3_DMA_INTR_SOURCE,
                       ESP_INTR_FLAG_IRAM,
                       spiDmaIsr,
                       nullptr,
                       &dmaInterrupt);
  if (err != ESP_OK) {
    stopWithError("esp_intr_alloc", err);
  }

  SPI3.dma_int_ena.out_eof = 1;
  SPI3.dma_out_link.start = 1;
  SPI3.cmd.usr = 1;

  Serial.println("SPI3 DMA carrier sweep started.");
  Serial.println("MOSI: GPIO23, SCLK: GPIO18 / 40 MHz.");
  Serial.println("1 MHz -> 30 MHz in 60 seconds, then hold at 30 MHz.");
}

void loop() {
  delay(1000);
}
