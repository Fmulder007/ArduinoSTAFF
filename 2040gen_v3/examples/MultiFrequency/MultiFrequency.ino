// 0=CLEAN, 1=MASH 1-1, 2=MASH + PRBS, 3=MASH + shaped PRBS.
#define DDS_DITHER_EN     2
#define DDS_DITHER_LEVEL  2

#include "2040gen_v3.h"

const uint32_t frequencies[] = {
    7000000UL,
    10000000UL,
    14000000UL,
    28000000UL,
    50000000UL
};

void setup() {
    i2040gen_v3.out(0);                 // GP21 / GPOUT0
    i2040gen_v3.setFrequency(frequencies);
    i2040gen_v3.start(0);
}

void loop() {
    for (uint8_t i = 0; i < 5; ++i) {
        i2040gen_v3.start(i);
        delay(1000);
    }
}
