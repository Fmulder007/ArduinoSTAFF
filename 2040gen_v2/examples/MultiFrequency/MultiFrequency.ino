/*
 * Многочастотный генератор: частоты рассчитываются заранее.
 * Выход GPOUT0 = GP21.
 */
#include "2040gen_v2.h"

const uint32_t frequencies[] = {
    7000000UL,
    10000000UL,
    14000000UL,
    28000000UL,
    50000000UL
};

void setup() {
    i2040gen_v2.out(0);

    if (!i2040gen_v2.setFrequency(
            frequencies,
            sizeof(frequencies) / sizeof(frequencies[0]))) {
        while (true) {
            delay(1000);
        }
    }

    i2040gen_v2.start(0);
}

void loop() {
    for (uint8_t i = 0; i < sizeof(frequencies) / sizeof(frequencies[0]); ++i) {
        i2040gen_v2.start(i);
        delay(1000);
    }

    i2040gen_v2.stop();
    delay(500);
}
