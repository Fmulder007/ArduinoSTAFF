/*
 * 2040gen_v3.h — многочастотный генератор RP2040.
 *
 * Режимы DDS_DITHER_EN:
 * 0 — CLEAN, статический DIV;
 * 1 — MASH 1-1;
 * 2 — MASH 1-1 + PRBS (первая разность);
 * 3 — MASH 1-1 + shaped PRBS (вторая разность).
 *
 * Лицензия: GNU AGPL-3.0. См. LICENSE в этом каталоге.
 */
#pragma once

#include <Arduino.h>
#include <stdint.h>

struct DdsV3MashState {
    uint32_t acc1;
    uint32_t acc2;
    uint32_t carry2_prev;
    uint32_t prbs31;
    uint8_t prbs_prev1;
    uint8_t prbs_prev2;
};

typedef int32_t (*DdsV3DitherSource)(DdsV3MashState* state);

extern "C" {
void dds_v3_register_mash_config(
    bool enabled, DdsV3DitherSource source,
    int8_t min_corr, int8_t max_corr);

int32_t dds_v3_mash_11_tick(
    DdsV3MashState* state, uint32_t step, int32_t phase_dither);
}

// Пользователь задаёт DDS_DITHER_EN в главном .ino до этого include.
// Если макрос не задан, библиотека сохраняет режим MASH 1-1 (режим 1).
#if !defined(DDS_V3_LIBRARY_BUILD) && defined(DDS_DITHER_EN)

#if DDS_DITHER_EN < 0 || DDS_DITHER_EN > 3
#error "DDS_DITHER_EN must be 0, 1, 2 or 3"
#endif

#if DDS_DITHER_EN == 2 || DDS_DITHER_EN == 3

#ifndef DDS_DITHER_LEVEL
#define DDS_DITHER_LEVEL 2
#endif

#if DDS_DITHER_LEVEL == 1
enum { DDS_V3_DITHER_AMPLITUDE = (1u << 12) };
#elif DDS_DITHER_LEVEL == 2
enum { DDS_V3_DITHER_AMPLITUDE = (1u << 16) };
#elif DDS_DITHER_LEVEL == 3
enum { DDS_V3_DITHER_AMPLITUDE = (1u << 20) };
#else
#error "DDS_DITHER_LEVEL must be 1, 2 or 3"
#endif

namespace dds_v3_detail {

static inline uint8_t prbs31_next(DdsV3MashState* state) {
    uint32_t lfsr = state->prbs31 & 0x7FFFFFFFu;
    if (!lfsr) lfsr = 1u;

    const uint8_t bit = (uint8_t)((lfsr >> 30) & 1u);
    const uint32_t feedback = ((lfsr >> 30) ^ (lfsr >> 27)) & 1u;
    state->prbs31 = ((lfsr << 1) | feedback) & 0x7FFFFFFFu;
    return bit;
}

#if DDS_DITHER_EN == 2
// Первая разность PRBS: b[n] - b[n-1]. Среднее за полный период равно нулю.
static inline int32_t prbs_dither(DdsV3MashState* state) {
    const int32_t bit = (int32_t)prbs31_next(state);
    const int32_t diff = bit - (int32_t)state->prbs_prev1;
    state->prbs_prev1 = (uint8_t)bit;
    return diff * (int32_t)DDS_V3_DITHER_AMPLITUDE;
}
#else
// Вторая разность PRBS: b[n] - 2*b[n-1] + b[n-2].
static inline int32_t shaped_prbs_dither(DdsV3MashState* state) {
    const int32_t bit = (int32_t)prbs31_next(state);
    const int32_t diff =
        bit - 2 * (int32_t)state->prbs_prev1 +
        (int32_t)state->prbs_prev2;
    state->prbs_prev2 = state->prbs_prev1;
    state->prbs_prev1 = (uint8_t)bit;
    return diff * (int32_t)DDS_V3_DITHER_AMPLITUDE;
}
#endif

} // namespace dds_v3_detail
#endif // DDS_DITHER_EN == 2 || DDS_DITHER_EN == 3

namespace {
class DdsV3DitherRegistration {
public:
    DdsV3DitherRegistration() {
#if DDS_DITHER_EN == 0
        dds_v3_register_mash_config(false, nullptr, 0, 0);
#elif DDS_DITHER_EN == 1
        dds_v3_register_mash_config(true, nullptr, -1, 2);
#elif DDS_DITHER_EN == 2
        dds_v3_register_mash_config(
            true, &dds_v3_detail::prbs_dither, -2, 3);
#elif DDS_DITHER_EN == 3
        dds_v3_register_mash_config(
            true, &dds_v3_detail::shaped_prbs_dither, -2, 3);
#endif
    }
};
static DdsV3DitherRegistration dds_v3_dither_registration;
}
#endif // user compile-time selection

// Частота кварцевого генератора RP2040 в герцах.
// Переопределяется через build_flags для всех единиц трансляции.
#ifndef RP2040GEN_XOSC_HZ
#define RP2040GEN_XOSC_HZ 12000183UL
#endif

class class_2040_gen_v3 {
public:
    // Выбор физического выхода: 0=GP21, 1=GP23, 2=GP24, 3=GP25.
    bool out(uint8_t output_index);

    // Предварительный расчёт массива из 1..10 частот; количество определяется автоматически.
    template <size_t N>
    bool setFrequency(const uint32_t (&frequencies_hz)[N]) {
        if (N == 0 || N > 10) return false;
        return setFrequencyImpl(frequencies_hz, static_cast<uint8_t>(N));
    }

    bool start(uint8_t index);
    void stop();

private:
    bool setFrequencyImpl(const uint32_t* frequencies_hz, uint8_t count);
};

extern class_2040_gen_v3 i2040gen_v3;
