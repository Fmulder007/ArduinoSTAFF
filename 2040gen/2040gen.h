/*
 * 2040gen.h — простой генератор частоты для RP2040.
 *
 * Производная реализация vfo_1tone из RP2040_Climate_Beacon.
 * Изменено 2026-12-13: выделен односигнальный генератор, удалены VFO/FSK
 * и зависимости от прикладного кода исходного проекта.
 *
 * Лицензия: GNU AGPL-3.0. См. LICENSE в этом каталоге.
 */
#pragma once

#include <Arduino.h>

class RP2040Gen {
public:
    // Первый вызов сам инициализирует тактирование и запускает генератор.
    // По умолчанию выход GP21; доступны GP21, GP23, GP24 и GP25.
    bool setFrequency(uint32_t frequency_hz, uint8_t pin = 21);

    // Выключить выход. Настройка тактовых доменов RP2040 остаётся активной.
    void stop();

    // Расчётная фактическая частота последней установки, Гц.
    uint32_t actualFrequency() const;

    bool isRunning() const;
};

extern RP2040Gen gen2040;
