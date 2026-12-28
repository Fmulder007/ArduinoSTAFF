# ESP32 — RF DDS / Climate Beacon

Рабочая область переноса RF DDS из [RU0AOG RP2040 Climate Beacon](https://github.com/ru0aog/RP2040_Climate_Beacon) на ESP32-DevKitC V4 (ESP32-WROOM-32U).

Текущий анализ аппаратного DDS: [climate_beacon_esp32_port.md](climate_beacon_esp32_port.md).

Практическая архитектура общего передающего тракта: [tx_architecture.md](tx_architecture.md).

План реализации и критерии проверки: [plan.md](plan.md).

Исходный обзор режимов другого проекта RP2040 CW Beacon: [original.md](original.md).

## Первый аппаратный тест

Скетч `tx_sweep/tx_sweep.ino` выводит прямой тактовый сигнал I2S0 через CLK_OUT1 на GPIO0. Источник — PLL_F160M 160 МГц, частота меняется аппаратным делителем `N+B/A`; развёртка 1–30 МГц за 60 секунд. Это новый основной кандидат на прямой RF clock-out, без SPI и DMA. На первом этапе проверяем сам выход и диапазон; тонкий дробный DDS с программным накопителем добавим после проверки платы.

**Важно:** GPIO0 — boot-strap pin. Внешняя нагрузка не должна притягивать его к земле во время RESET/загрузки. Для первого опыта использовать только высокоомный щуп осциллографа.