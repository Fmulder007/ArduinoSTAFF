/*
 * Один тон на аппаратном выходе GPOUT0 (GP21).
 * Библиотека сама инициализирует PLL и фоновый MASH-сервис Core 1.
 */
#include "2040gen.h"

void setup() {
    if (!gen2040.setFrequency(10000000UL, 0)) {
        // Ошибка инициализации PLL или частота/выход вне поддерживаемого диапазона.
        while (true) {
            delay(1000);
        }
    }
}

void loop() {
    gen2040.stop();
    delay(500);

    gen2040.start();
    delay(500);
}
