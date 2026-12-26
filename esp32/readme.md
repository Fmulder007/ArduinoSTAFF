# ESP32 — RF DDS / Climate Beacon

Рабочая область переноса RF DDS из [RU0AOG RP2040 Climate Beacon](https://github.com/ru0aog/RP2040_Climate_Beacon) на ESP32-DevKitC V4 (ESP32-WROOM-32U).

Текущий анализ аппаратного DDS: [climate_beacon_esp32_port.md](climate_beacon_esp32_port.md).

Практическая архитектура общего передающего тракта: [tx_architecture.md](tx_architecture.md).

План реализации и критерии проверки: [plan.md](plan.md).

Исходный обзор режимов другого проекта RP2040 CW Beacon: [original.md](original.md).

## Первый аппаратный тест

Скетч `tx_sweep/tx_sweep.ino` выдаёт однобитную DDS-развёртку 1–30 МГц за 60 секунд через SPI3 + циклическую DMA. Это контрольный sign(phase) вариант для проверки непрерывного потока; Q13 sigma-delta будет следующим renderer-ом после проверки аппаратного тракта. GPIO23 — MOSI/сигнал, GPIO18 — SCLK/40 МГц.
