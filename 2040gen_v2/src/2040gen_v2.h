/*
 * 2040gen_v2.h — многочастотный генератор для RP2040.
 *
 * Производная реализация vfo_1tone из RP2040_Climate_Beacon.
 * Изменено 2026-12-13: добавлены предварительный расчёт частот и PLL-группы; удалены VFO/FSK
 * и зависимости от прикладного кода исходного проекта.
 *
 * Лицензия: GNU AGPL-3.0. См. LICENSE в этом каталоге.
 */
#pragma once

#include <Arduino.h>

// По умолчанию MASH-дизеринг включён. Для отключения задайте
// DDS_DITHER_EN = 0 в скетче до подключения этого заголовка.
#if defined(DDS_DITHER_EN)
extern "C" {
const volatile bool dds_v2_dither_enabled = (DDS_DITHER_EN != 0);
}
#else
extern "C" {
extern const volatile bool dds_v2_dither_enabled;
}
#endif

// Частота кварцевого генератора RP2040 в герцах.
// Значение по умолчанию задаёт опорную частоту для расчётов.
// Переопределяется через build_flags для всех единиц трансляции.
#ifndef RP2040GEN_XOSC_HZ
#define RP2040GEN_XOSC_HZ 12000183UL
#endif

class class_2040_gen_v2 {
public:
    // Выбор физического выхода: 0=GP21, 1=GP23, 2=GP24, 3=GP25.
    bool out(uint8_t output_index);

    // Предварительный расчёт массива из 1..10 частот; количество определяется автоматически.
    template <size_t N>
    bool setFrequency(const uint32_t (&frequencies_hz)[N]) {
        if (N == 0 || N > 10) return false;
        return setFrequencyImpl(frequencies_hz, static_cast<uint8_t>(N));
    }

    // Включить частоту по исходному индексу массива.
    // Повторный вызов переключает частоту без повторного расчёта.
    bool start(uint8_t index);
    void stop();

private:
    bool setFrequencyImpl(const uint32_t* frequencies_hz, uint8_t count);
};

extern class_2040_gen_v2 i2040gen_v2;
